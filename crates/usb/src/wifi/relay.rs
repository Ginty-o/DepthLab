//! Local playback over loopback only. No listener on external interfaces.
use super::images::{self, Summary};
use crate::Result;
use std::{
    io::{Read, Write},
    net::{TcpListener, TcpStream},
    time::Duration,
};

pub fn loopback(source: impl Read + Send) -> Result<Summary> {
    let listener = TcpListener::bind(("127.0.0.1", 0))?;
    let mut tx = TcpStream::connect(listener.local_addr()?)?;
    let (rx, peer) = listener.accept()?;
    drop(listener);
    if peer != tx.local_addr()? {
        return Err("Unexpected loopback peer".into());
    }
    tx.set_write_timeout(Some(Duration::from_secs(3)))?;
    rx.set_read_timeout(Some(Duration::from_secs(3)))?;
    std::thread::scope(|scope| {
        let writer = scope.spawn(move || -> std::io::Result<u64> {
            let mut src = source;
            let mut buf = [0; 16381];
            let mut bytes = 0;
            loop {
                let n = src.read(&mut buf)?;
                if n == 0 {
                    break;
                }
                tx.write_all(&buf[..n])?;
                bytes += n as u64;
            }
            Ok(bytes)
        });
        let report = images::replay(rx, |_| Ok(()));
        let sent = writer
            .join()
            .map_err(|_| "loopback write thread failed")??;
        let report = report?;
        if report.bytes != sent {
            return Err("Loopback byte count mismatch".into());
        }
        Ok(report)
    })
}
