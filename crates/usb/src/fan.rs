//! B1 supervised idle probe. Only the observed baseline and one increased request.
use super::StatusClient;
use crate::{Result, control};
use std::time::{Duration, Instant};
const BASE: u8 = 102;
const HIGH: u8 = 127;

fn report(value: u8) -> [u8; 7] {
    [48, 3, 16, 0x50, 6, value, 105u8.wrapping_add(value)]
}

fn sample(c: &mut StatusClient, start: Instant, expected: u8, log: &mut Vec<String>) -> Result<u8> {
    let (target, actual) = c.fan()?;
    let h = c.health()?;
    log.push(format!(
        "{},{target},{actual},{},{},{},{},{}",
        start.elapsed().as_millis(),
        h.fan_blocked,
        h.cpu_temp,
        h.girder_temp,
        h.mono_temp[0],
        h.mono_temp[1]
    ));
    if (target != expected && target != BASE)
        || actual == 0
        || h.fan_blocked != 0
        || h.mipi_error != 0
        || h.cpu_temp > 45
        || h.girder_temp > 40
        || h.mono_temp.iter().any(|v| *v > 45)
    {
        return Err("Unexpected fan or health sample".into());
    }
    Ok(target)
}

fn restore(c: &mut StatusClient) -> Result<()> {
    // Only restore while the target still matches our request.
    match c.fan()?.0 {
        BASE => Ok(()),
        HIGH => control::send(&c.hid, &report(BASE)),
        _ => Err("Unexpected target, no further writes".into()),
    }
}

pub fn pulse() -> Result<()> {
    let mut c = StatusClient::open()?;
    let state = c.connection()?.0;
    if state.channel != 0 || state.state != 0 {
        return Err("Require idle USB".into());
    }
    let start = Instant::now();
    let mut log = Vec::new();
    let epoch = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)?
        .as_millis();
    sample(&mut c, start, BASE, &mut log)?;
    std::thread::sleep(Duration::from_secs(3));
    sample(&mut c, start, BASE, &mut log)?;
    // Include an ambiguous write failure in the cleanup path. Buffer output until restored.
    let trial = (|| -> Result<()> {
        control::send(&c.hid, &report(HIGH))?;
        let raised = Instant::now();
        let mut observed = false;
        while raised.elapsed() < Duration::from_secs(6) {
            if sample(&mut c, start, HIGH, &mut log)? == BASE {
                break;
            }
            observed = true;
            std::thread::sleep(Duration::from_millis(100));
        }
        if !observed {
            return Err("Increased target never observed".into());
        }
        Ok(())
    })();
    let reset = restore(&mut c).or_else(|_| restore(&mut c));
    let check = sample(&mut c, start, BASE, &mut log);
    std::thread::sleep(Duration::from_secs(3));
    let later = sample(&mut c, start, BASE, &mut log);
    eprintln!("start_epoch_ms={epoch}");
    println!(
        "ms,target,actual,blocked,cpu,girder,mono0,mono1\n{}",
        log.join("\n")
    );
    reset?;
    check?;
    later?;
    trial
}
#[test]
fn fan_packets() {
    assert_eq!(report(BASE), [48, 3, 16, 80, 6, 102, 207]);
    assert_eq!(report(HIGH), [48, 3, 16, 80, 6, 127, 232]);
    assert!(control::ack(80, &[3, 16, 80, 6, 0, 105]));
}
