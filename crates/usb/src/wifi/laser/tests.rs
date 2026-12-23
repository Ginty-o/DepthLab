//! Hardware-free. Simulate a rejected start, stale level and clean shutdown.
use super::*;
use std::net::{TcpListener, TcpStream};
fn simulate(fault: u8) -> (bool, Vec<(u8, Vec<u8>)>) {
    let l = TcpListener::bind(("127.0.0.1", 0)).unwrap();
    let stream = TcpStream::connect(l.local_addr().unwrap()).unwrap();
    stream.set_nodelay(true).unwrap();
    let server = std::thread::spawn(move || {
        let (mut peer, _) = l.accept().unwrap();
        peer.set_nodelay(true).unwrap();
        let mut writes = vec![];
        let mut level = ZERO;
        let mut mode = 0;
        let mut h = [0; 9];
        while peer.read_exact(&mut h).is_ok() {
            let n = usize::from(h[8]);
            let mut rest = vec![0; n - 9];
            peer.read_exact(&mut rest).unwrap();
            let payload = &rest[..rest.len() - 1];
            let mut err = 0;
            let id = h[3];
            let result = if h[2] == 16 {
                writes.push((id, payload.to_vec()));
                match id {
                    28 => {
                        if fault != 1 {
                            level.copy_from_slice(payload)
                        }
                    }
                    29 => {
                        mode = payload[0];
                        if fault == 2 && mode == 1 {
                            err = 1;
                        }
                    }
                    _ => panic!(),
                }
                vec![]
            } else {
                match id {
                    4 => vec![0; 25],
                    7 => vec![0; 3],
                    20 => vec![0],
                    80 | 81 => vec![100],
                    29 => vec![mode],
                    28 => level.to_vec(),
                    31 => vec![if fault == 3 { 1 } else { 6 }],
                    30 => vec![1, 0, 0],
                    17 => vec![8, 0, 0, 195, 80],
                    26 => vec![1, 0],
                    _ => panic!(),
                }
            };
            let mut reply = h[..8].to_vec();
            reply.extend([(11 + result.len()) as u8, err]);
            reply.extend(result);
            reply.push(reply.iter().copied().fold(0u8, u8::wrapping_add));
            peer.write_all(&reply).unwrap();
        }
        writes
    });
    let mut s = Session {
        ctrl: stream,
        data: None,
        seq: 0,
    };
    let monitor = Monitor::default();
    if fault != 4 {
        monitor.lock().unwrap().check(&dark_data()).unwrap();
    }
    let pass = pulse(&mut s, &monitor).is_ok();
    drop(s);
    (pass, server.join().unwrap())
}
#[test]
fn loopback_one_window_and_no_retry() {
    let shutdown = [(29, vec![0]), (28, ZERO.to_vec())];
    for fault in [0, 1, 2, 3, 4] {
        let (pass, writes) = simulate(fault);
        assert_eq!(pass, fault == 0);
        if fault >= 3 {
            assert!(writes.is_empty());
            continue;
        }
        assert!(writes.ends_with(&shutdown));
        assert_eq!(writes[0], (28, LOW.to_vec()));
        let active = writes.iter().filter(|x| **x == (29, vec![1])).count();
        assert_eq!(active, usize::from(fault != 1));
    }
}

pub(super) fn dark_data() -> Vec<u8> {
    let mut out = vec![];
    for frame in 0u32..4 {
        for (kind, sensor, size) in [(4, 0, 260u32), (4, 0, 0), (3, 0, 0), (4, 16, 0), (3, 16, 0)] {
            let mut h = [0; 64];
            h[..4].copy_from_slice(&[61, 64, kind, sensor]);
            h[4..8].copy_from_slice(&frame.to_be_bytes());
            h[8..12].copy_from_slice(&size.to_be_bytes());
            h[12..16].copy_from_slice(&(frame * 500).to_be_bytes());
            h[56..].copy_from_slice(&[254, 1, 254, 1, 254, 1, 254, 1]);
            out.extend(h);
        }
        out.extend([254, 1, 254, 1]);
    }
    out
}
#[test]
fn dark_evidence_must_be_recent_complete_and_single_use() {
    let mut state = DarkStream::default();
    let raw = dark_data();
    for n in 0..raw.len() {
        state.check(&raw[..n]).unwrap();
        assert!(state.arm().is_err());
    }
    state.check(&raw).unwrap();
    state.arm().unwrap();
    assert!(state.arm().is_err());
    let mut state = DarkStream::default();
    state.check(&raw).unwrap();
    state.previous.as_mut().unwrap().2 -= MS(500);
    assert!(state.arm().is_err());
    for offset in [3, 64 + 3, 324 + 15, 323] {
        let mut bad = raw.clone();
        bad[offset] ^= 4;
        assert!(DarkStream::default().check(&bad).is_err());
    }
}

#[test]
#[ignore = "requires a private emitter-off trace, strictly offline"]
fn replay_dark_stream() {
    let bytes = std::fs::read(std::env::var_os("DL_DARK_RECORDING").unwrap()).unwrap();
    let mut state = DarkStream::default();
    for n in (1..bytes.len()).step_by(1501) {
        state.check(&bytes[..n]).unwrap();
    }
    state.check(&bytes).unwrap();
    assert_eq!(state.consumed, bytes.len());
    state.arm().unwrap();
}
