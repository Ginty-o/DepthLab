//! Offline recovery never skips a bad block, fabricates an end marker or
//! treats an unfinished exposure as evidence of a successful stop.
use super::{Packet, Report, Result, consume, header};
use std::io::{BufReader, Read};

#[derive(Debug, Default, PartialEq, Eq, Copy, Clone)]
pub struct Prefix {
    pub blocks: u64,
    pub bytes: u64,
    pub fingerprint: u64,
    pub pairs: u64,
    pub missing: u64,
    pub end: u64,
}
impl Prefix {
    pub fn check(self) -> Result<()> {
        if self.blocks == 0
            || self.blocks > self.bytes / 31
            || self.end > self.pairs
            || self.end <= 35
            || self.pairs > self.blocks
        {
            return Err("No usable stereo mapping interval in this recording".into());
        }
        Ok(())
    }
    pub(super) fn append(&mut self, p: &Packet, r: &Report) -> Result<()> {
        if r.timing_outliers[..2] != [0, 0] {
            return Err("irregular stereo clock".into());
        }
        self.blocks += 1;
        self.bytes += (p.buf.len() + 8) as u64;
        // Lightweight identity over the ordered, individually verified blocks.
        self.fingerprint = self
            .fingerprint
            .rotate_left(7)
            .wrapping_add(u64::from_le_bytes(p.hash));
        self.pairs = r.frames[1];
        self.missing = r.missing[0];
        self.end = r.pause_pair.unwrap_or(self.pairs);
        Ok(())
    }
}

/// Find the longest sequential run of verified blocks. Valid pairs before
/// a burst, corrupt block or truncated transfer remain usable. No callbacks
/// observe a partially validated packet. A failed OS read is retryable.
pub fn inspect(input: impl Read) -> Result<(Prefix, String)> {
    let mut reader = BufReader::with_capacity(2 << 20, input);
    header(&mut reader)?;
    let mut saved = Prefix::default();
    let result = consume(
        false,
        None,
        Some(&mut saved),
        |p| {
            p.read(&mut reader)?;
            p.verify();
            Ok(())
        },
        |_, _| Ok(()),
        |_| Ok(()),
    );
    let why = match result {
        Ok(_) => "footer found in unpublished recording".to_owned(),
        Err(e) => match e.downcast_ref::<std::io::Error>() {
            Some(err) if err.kind() == std::io::ErrorKind::UnexpectedEof => {
                "recording ended without a footer".into()
            }
            Some(_) => return Err(e),
            None => e.to_string(),
        },
    };
    saved
        .check()
        .map_err(|e| format!("{e} ({why}). Original kept."))?;
    Ok((saved, why))
}
