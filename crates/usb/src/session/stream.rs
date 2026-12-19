//! Bounded offline read-ahead. FNV has a serial dependency inside one block.
//! Check independently, then deliver in sequence to the original timeline.
use super::{Event, Index, Link, MAGIC, MAX, Report, timeline};
#[cfg(test)]
#[path = "gap_tests.rs"]
mod gap_tests;
use crate::Result;
use std::{
    io::{BufReader, Read},
    sync::mpsc::sync_channel,
    thread,
};

#[derive(Default)]
struct Packet {
    buf: Vec<u8>,
    hash: [u8; 8],
    valid: bool,
}
impl Packet {
    fn read(&mut self, input: &mut impl Read) -> Result<()> {
        self.buf.resize(22, 0);
        input.read_exact(&mut self.buf)?;
        let n = u32::from_le_bytes(self.buf[18..22].try_into()?) as usize;
        if !(1..=MAX).contains(&n) {
            return Err("invalid block metadata".into());
        }
        self.buf.resize(22 + n, 0);
        input.read_exact(&mut self.buf[22..])?;
        input.read_exact(&mut self.hash)?;
        if self.end() && input.read(&mut [0])? != 0 {
            return Err("trailing bytes".into());
        }
        Ok(())
    }
    fn end(&self) -> bool {
        self.buf[1] == 0
    }
    fn verify(&mut self) {
        self.valid = self.hash == crate::recording::checksum(&self.buf).to_le_bytes();
    }
}
fn header(input: &mut impl Read) -> Result<()> {
    let mut magic = [0; 8];
    input.read_exact(&mut magic)?;
    if &magic != MAGIC {
        return Err("expected DLFR0002".into());
    }
    Ok(())
}
fn consume(
    mut next: impl FnMut(&mut Packet) -> Result<()>,
    mut visit: impl FnMut(u64, Event<'_>) -> Result<()>,
    mut index: impl FnMut(Index) -> Result<()>,
) -> Result<Report> {
    let mut state = timeline::State::default();
    let mut last = 0;
    let mut source = None;
    let mut packet = Packet::default();
    for n in 0u64.. {
        next(&mut packet)?;
        if !packet.valid {
            return Err("block checksum".into());
        }
        let buf = &packet.buf;
        let link = match buf[0] {
            1 => Link::Usb,
            2 => Link::Wifi,
            3 => Link::Rapid,
            4 => Link::RapidShort,
            5 => Link::RapidFill,
            _ => return Err("invalid transport".into()),
        };
        let us = u64::from_le_bytes(buf[10..18].try_into()?);
        if buf[2..10] != n.to_le_bytes() || us < last || *source.get_or_insert(link) != link {
            return Err("invalid block metadata".into());
        }
        last = us;
        let data = &buf[22..];
        if packet.end() {
            return state.finish(link, u64::from_le_bytes(data.try_into()?), index);
        }
        state.feed(link, buf[1], data, us, &mut visit)?;
        state.drain_index(&mut index, false)?;
    }
    unreachable!()
}
pub fn indexed(
    mut input: impl Read,
    visit: impl FnMut(u64, Event<'_>) -> Result<()>,
    index: impl FnMut(Index) -> Result<()>,
) -> Result<Report> {
    header(&mut input)?;
    consume(
        |p| {
            p.read(&mut input)?;
            p.verify();
            Ok(())
        },
        visit,
        index,
    )
}
pub fn parallel(
    input: impl Read + Send,
    visit: impl FnMut(u64, Event<'_>) -> Result<()>,
    index: impl FnMut(Index) -> Result<()>,
) -> Result<Report> {
    let mut input = BufReader::with_capacity(2 << 20, input);
    header(&mut input)?;
    let workers = thread::available_parallelism().map_or(4, |n| (n.get() / 3).clamp(2, 8));
    thread::scope(|scope| {
        let (release, reuse) = sync_channel::<Packet>(workers * 8);
        let mut queues = vec![];
        let mut ready = vec![];
        for _ in 0..workers {
            let (tx, rx) = sync_channel::<Packet>(3);
            let (done, verified) = sync_channel(3);
            queues.push(tx);
            ready.push(verified);
            scope.spawn(move || {
                for mut p in rx {
                    p.verify();
                    if done.send(p).is_err() {
                        break;
                    }
                }
            });
        }
        let reader = scope.spawn(move || -> std::result::Result<(), String> {
            for tx in queues.iter().cycle() {
                let mut p = reuse.try_recv().unwrap_or_default();
                p.read(&mut input).map_err(|e| e.to_string())?;
                let end = p.end();
                if tx.send(p).is_err() || end {
                    break;
                }
            }
            Ok(())
        });
        let mut order = ready.iter().cycle();
        let result = consume(
            |p| {
                let _ = release.try_send(std::mem::take(p));
                *p = order
                    .next()
                    .unwrap()
                    .recv()
                    .map_err(|_| "incomplete block stream")?;
                Ok(())
            },
            visit,
            index,
        );
        // Dropping all result queues unwinds full producer queues on cancellation.
        drop(ready);
        reader.join().map_err(|_| "reader failed")??;
        result
    })
}
