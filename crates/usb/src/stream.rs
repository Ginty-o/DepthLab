//! Incremental TX2 full-frame decoder. Retain one packet and one prior image per channel.
use crate::{Result, trace::Header};
#[path = "room_response.rs"]
mod room_response;
#[path = "room_watch.rs"]
pub(crate) mod watch;
pub(crate) fn window_complete(
    elapsed: std::time::Duration,
    seconds: u64,
    drain_until: Option<std::time::Duration>,
) -> bool {
    elapsed.as_secs() >= seconds || drain_until.is_some_and(|until| elapsed >= until)
}
#[test]
fn paused_capture_requires_completed_tail() {
    use std::time::Duration as D;
    let tail = Some(D::from_millis(9100));
    assert!(!window_complete(D::from_millis(9099), 32, tail));
    assert!(window_complete(D::from_millis(9100), 32, tail));
    assert!(!window_complete(D::from_secs(10), 32, None));
    assert!(window_complete(D::from_secs(32), 32, None));
}
const MAX: usize = 3_456_065;
// Accept only a single absent exposure with a matching device clock.
// A manual scan can re-arm after a full second of healthy stereo cadence.
// Timed RapidFill retains its one-gap contract. Other streams stay strict.
pub(crate) const MIN_GAP_SEPARATION: u64 = 41;
pub(crate) fn isolated_pair(previous: Option<u64>, ordinal: u64, delta: u32, ticks: u32) -> bool {
    delta == 2
        && ticks.abs_diff(500) <= 1
        && previous.is_none_or(|last| ordinal.saturating_sub(last) >= MIN_GAP_SEPARATION)
}
#[derive(Default, Clone, Copy, PartialEq, Eq)]
enum GapPolicy {
    #[default]
    Strict,
    Once,
    Continuous,
}
#[derive(Default)]
struct Channel {
    report_timing: bool,
    gap_policy: GapPolicy,
    last_gap: Option<u64>,
    rapid: bool,
    last: Option<(u32, u32)>,
    count: u64,
    previous: Vec<u8>,
    mean: f64,
}
impl Channel {
    fn accept(&mut self, id: u32, tick: u32, pixels: &[u8]) -> Result<()> {
        if let Some((prev, t)) = self.last {
            let dt = tick.wrapping_sub(t);
            let delta = id.wrapping_sub(prev);
            if self.gap_policy != GapPolicy::Strict
                && (self.gap_policy == GapPolicy::Continuous || self.last_gap.is_none())
                && isolated_pair(self.last_gap, self.count, delta, dt)
            {
                self.last_gap = Some(self.count);
            } else if delta != 1
                || (!self.report_timing && dt.abs_diff(if self.rapid { 250 } else { 500 }) > 1)
            {
                return Err(format!("Frame discontinuity {prev}->{id}, ticks {dt}").into());
            }
            if pixels.iter().all(|p| *p == pixels[0]) || self.previous == pixels {
                return Err(format!("Flat or repeated frame {id}").into());
            }
        }
        self.last = Some((id, tick));
        self.count += 1;
        self.mean = pixels.iter().map(|&p| u64::from(p)).sum::<u64>() as f64 / pixels.len() as f64;
        self.previous.clear();
        self.previous.extend_from_slice(pixels);
        Ok(())
    }
}
pub(crate) fn layout(b: &[u8]) -> Result<(Header, usize, usize, usize)> {
    let h = Header::parse(&b[..64]).ok_or("Missing TX2 header at packet boundary")?;
    let (i, stride, len) = match (h.kind, h.sensor, h.declared) {
        (0, 0, 1941441) => (0, 1941504, 1536 * 1263),
        (0, 16, 1941440) => (1, 1941505, 1536 * 1263),
        (7, 0, 1) => (2, MAX, 1920 * 1200),
        _ => return Err("Unknown full-frame packet".into()),
    };
    Ok((h, i, stride, len))
}
#[derive(Default)]
pub struct Stream {
    buf: Vec<u8>,
    channels: [Channel; 3],
    pending: Option<(u32, u32)>,
    rapid: Option<Vec<[f64; 2]>>,
    room: Option<Box<room_response::Room>>,
    folded: usize,
    bright: usize,
    pairs: u64,
    bytes: u64,
}
impl Stream {
    pub(crate) fn rapid() -> Self {
        let mut s = Self::recording();
        for ch in &mut s.channels[..2] {
            ch.rapid = true;
        }
        s.rapid = Some(Vec::with_capacity(250));
        s
    }
    pub(crate) fn rapid_fill() -> Self {
        let mut s = Self::rapid();
        for c in &mut s.channels[..2] {
            c.gap_policy = GapPolicy::Once;
        }
        s
    }
    pub(crate) fn continuous_fill() -> Self {
        let mut s = Self::rapid();
        for c in &mut s.channels[..2] {
            c.gap_policy = GapPolicy::Continuous;
        }
        s
    }
    pub(crate) fn enable_room_response(&mut self) {
        self.room = Some(Box::default());
    }
    pub(crate) fn mark_onset(&mut self) {
        if let Some(room) = &mut self.room {
            room.onset = Some(self.pairs);
        }
    }
    pub(crate) fn recording() -> Self {
        let mut s = Self::default();
        s.channels[2].report_timing = true;
        s
    }
    pub fn push(&mut self, b: &[u8]) -> Result<()> {
        if b.len() > 262144 {
            return Err("Oversized transfer".into());
        }
        if self.buf.capacity() == 0 {
            self.buf.reserve_exact(MAX + 64 + 262144)
        }
        self.bytes += b.len() as u64;
        self.buf.extend_from_slice(b);
        while self.buf.len() >= 64 {
            let (h, i, stride, len) = layout(&self.buf)?;
            if self.buf.len() < stride + 64 {
                break;
            }
            layout(&self.buf[stride..])?;
            let tick = u32::from_be_bytes(self.buf[12..16].try_into()?);
            let start = crate::planes::pixel_start(i == 2);
            self.channels[i]
                .accept(h.frame, tick, &self.buf[start..start + len])
                .map_err(|e| format!("Stream {i}: {e}"))?;
            if i == 0 {
                if self.pending.replace((h.frame, tick)).is_some() {
                    return Err("Unpaired left frame".into());
                }
            } else if i == 1 {
                if self.pending.take() != Some((h.frame, tick)) {
                    return Err("Stereo ID or tick mismatch".into());
                }
                self.pairs += 1;
            }
            if let Some(levels) = &mut self.rapid {
                if i == 1 {
                    levels.push([self.channels[0].mean, self.channels[1].mean]);
                    if let Some(room) = &mut self.room {
                        room.observe(
                            levels,
                            [&self.channels[0].previous, &self.channels[1].previous],
                        );
                    }
                    fold(
                        levels,
                        &mut self.folded,
                        &mut self.bright,
                        self.room.as_deref_mut(),
                    );
                }
            } else if self.pairs.abs_diff(self.channels[2].count) > 2 {
                return Err("Texture stream falling behind or ahead".into());
            }
            self.buf.drain(..stride);
        }
        Ok(())
    }
    pub(crate) fn light_response(&mut self, ambient: f64) -> bool {
        let Some(levels) = &self.rapid else {
            return false;
        };
        let (n, texture) = self.texture_stats();
        if levels.len() < 48 || n < 3 || ambient <= 0. || !ambient.is_finite() {
            return false;
        }
        let base = baseline(levels);
        let strong = (0..2).all(|k| {
            levels[levels.len() - 8..]
                .iter()
                .filter(|p| p[k] > 1.5 * base[k] + 1.)
                .count()
                >= 6
        });
        let threshold = ambient * 1.08 + 1.;
        let white = texture > threshold;
        let Some(r) = self.room.as_mut() else {
            return strong && white;
        };
        let structured = r.recent();
        (strong || structured)
            && r.color
                .verify(n, &self.channels[2].previous, threshold, white, structured)
    }
    pub(crate) fn response_details(&self, ambient: f64) -> String {
        let mut message = format!("{} texture baseline={ambient:.2}", self.summary());
        if let Some(levels) = &self.rapid
            && levels.len() >= 25
        {
            message.push_str(&format!(" stereo baseline={:.3?}", baseline(levels)));
        }
        if let Some(r) = &self.room {
            message.push(' ');
            message.push_str(&r.diagnostics());
            message.push(' ');
            message.push_str(&r.color.detail());
        }
        message
    }
    pub(crate) fn texture_stats(&self) -> (u64, f64) {
        (self.channels[2].count, self.channels[2].mean)
    }
    pub fn summary(&self) -> String {
        let [a, b, y] = &self.channels;
        format!(
            "bytes={} pairs={} texture={} mean={:.2},{:.2},{:.2} retained_capacity={}",
            self.bytes,
            self.pairs,
            y.count,
            a.mean,
            b.mean,
            y.mean,
            self.buf.capacity()
                + self
                    .channels
                    .iter()
                    .map(|c| c.previous.capacity())
                    .sum::<usize>()
        )
    }
    pub fn pairs(&self) -> u64 {
        self.pairs
    }
    pub fn finish_paused(&self, at: usize) -> Result<()> {
        verify_folded(
            self.rapid.as_ref().ok_or("expected IR")?,
            at.saturating_sub(8),
            self.folded,
            self.bright,
            self.room.as_deref(),
        )
    }
    pub fn finish(&self, seconds: u64) -> Result<()> {
        if let Some(levels) = &self.rapid {
            if !matches!(seconds, 6 | 14 | 32) || self.pairs.abs_diff(seconds * 40) > 4 {
                return Err(format!("Rapid pair count failed {}", self.summary()).into());
            }
            return verify_folded(
                levels,
                seconds as usize * 40 - 56,
                self.folded,
                self.bright,
                self.room.as_deref(),
            );
        }
        if self.pairs < 5
            || self.pairs.abs_diff(self.channels[2].count) > 1
            || self.channels[0].count.abs_diff(seconds * 20) > 2
        {
            return Err(format!("Stream count check failed {}", self.summary()).into());
        }
        Ok(())
    }
}
// Original short trial fixture.
#[cfg(test)]
fn verify_rapid(levels: &[[f64; 2]]) -> Result<()> {
    verify_lit(levels, 184)
}
#[cfg(test)]
fn verify_lit(levels: &[[f64; 2]], end: usize) -> Result<()> {
    verify_folded(levels, end, 0, 0, None)
}
fn baseline(levels: &[[f64; 2]]) -> [f64; 2] {
    [0, 1].map(|k| levels[10..25].iter().map(|p| p[k]).sum::<f64>() / 15.)
}
fn bright_count(levels: &[[f64; 2]], end: usize, room: Option<&room_response::Room>) -> usize {
    let base = baseline(levels);
    (48..end)
        .filter(|&i| {
            (0..2).all(|k| levels[i][k] > 1.5 * base[k] + 1.) || room.is_some_and(|r| r.evidence[i])
        })
        .count()
}
// Never fold the baseline or the rolling optical watchdog and shutdown window.
fn fold(
    levels: &mut Vec<[f64; 2]>,
    count: &mut usize,
    lit: &mut usize,
    room: Option<&mut room_response::Room>,
) {
    if levels.len() >= 256 {
        *lit += bright_count(levels, 160, room.as_deref());
        if let Some(room) = room {
            room.evidence.drain(48..160);
        }
        *count += 112;
        levels.drain(48..160);
    }
}
fn verify_folded(
    levels: &[[f64; 2]],
    end: usize,
    count: usize,
    prior: usize,
    room: Option<&room_response::Room>,
) -> Result<()> {
    if end < 56 || end.saturating_sub(count) < 48 {
        return Err("Insufficient illuminated frames before pause".into());
    }
    if levels.len().saturating_sub(end - count) < 36 {
        return Err("Incomplete rapid trial".into());
    }
    let avg =
        |rows: &[[f64; 2]], k: usize| rows.iter().map(|v| v[k]).sum::<f64>() / rows.len() as f64;
    let base = baseline(levels);
    let tail = [0, 1].map(|k| avg(&levels[levels.len() - 12..], k));
    let lit = prior + bright_count(levels, end - count, room);
    println!("rapid baseline={base:?} bright={lit} through {end} tail={tail:?}");
    if lit * 136 < 125 * (end - 48) && !room.is_some_and(|r| r.verified) {
        return Err(format!(
            "Sustained IR response unverified ({lit}/{} pairs)",
            end - 48
        )
        .into());
    }
    if room.is_some_and(room_response::Room::residual)
        || (0..2).any(|k| (base[k] - tail[k]).abs() > 1. + base[k] * 0.2)
    {
        return Err(format!("Return to ambient unverified. Check lights are off. Baseline {base:.3?}, final {tail:.3?}").into());
    }
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    fn packet(i: usize, id: u32) -> Vec<u8> {
        let (sensor, size, decl) = [
            (0, 1941504, 1941441u32),
            (16, 1941505, 1941440),
            (0, MAX, 1),
        ][i];
        let mut p = vec![0; size];
        p[..4].copy_from_slice(&[61, 64, if i == 2 { 7 } else { 0 }, sensor]);
        p[4..8].copy_from_slice(&id.to_be_bytes());
        p[8..12].copy_from_slice(&decl.to_be_bytes());
        p[12..16].copy_from_slice(&(id * 500).to_be_bytes());
        p[56..64].copy_from_slice(&[254, 1, 254, 1, 254, 1, 254, 1]);
        p[if i == 2 { 64 } else { 1536 }] = id as u8;
        p
    }
    fn feed(s: &mut Stream, p: &[u8]) -> Result<()> {
        for part in p.chunks(123457) {
            s.push(part)?
        }
        Ok(())
    }
    #[test]
    fn continuous_rearms_only_after_forty_healthy_transitions() {
        for (clean, ok) in [(0, false), (39, false), (40, true), (692, true)] {
            let mut s = Stream::continuous_fill();
            let c = &mut s.channels[0];
            let mut id = u32::MAX;
            let mut tick = u32::MAX - 300;
            c.accept(id, tick, &[1, 2]).unwrap();
            id = id.wrapping_add(2);
            tick = tick.wrapping_add(499);
            c.accept(id, tick, &[2, 3]).unwrap();
            for i in 0..clean {
                id += 1;
                tick += 250;
                c.accept(id, tick, &[i as u8, 2, 1]).unwrap();
            }
            assert_eq!(c.accept(id + 2, tick + 501, &[5, 6]).is_ok(), ok);
        }
    }
    #[test]
    fn continuous_never_joins_a_burst_bad_clock_or_one_eye() {
        for (delta, ticks) in [(0, 0), (1, 500), (2, 498), (2, 502), (3, 750)] {
            let mut s = Stream::continuous_fill();
            let c = &mut s.channels[0];
            c.accept(5, 0, &[1, 2]).unwrap();
            assert!(c.accept(5 + delta, ticks, &[3, 4]).is_err());
        }
        let mut s = Stream::continuous_fill();
        for (side, id) in [(0, 2), (1, 2), (0, 4), (1, 3)] {
            let mut b = packet(side, id);
            b[12..16].copy_from_slice(&(250 * id).to_be_bytes());
            feed(&mut s, &b).unwrap();
        }
        // The decoder looks ahead by one header before committing a packet.
        assert!(
            feed(&mut s, &packet(0, 5)[..64])
                .unwrap_err()
                .to_string()
                .contains("mismatch")
        );
        assert_eq!(s.pairs(), 1);
    }
    #[test]
    fn one_complete_gap_only() {
        let mut s = Stream::rapid_fill();
        for id in [1, 2, 4, 5, 6] {
            for side in 0..2 {
                let mut b = packet(side, id);
                b[12..16].copy_from_slice(&(250 * id).to_be_bytes());
                feed(&mut s, &b).unwrap();
            }
        }
        assert_eq!(s.pairs(), 4);
        for ch in &mut s.channels[..2] {
            let (id, t) = ch.last.unwrap();
            assert!(ch.accept(id + 2, t + 500, &[2, 3]).is_err());
        }
        for (id, t) in [(2, 500), (3, 250), (4, 750), (1, 0)] {
            let mut s = Stream::rapid_fill();
            let c = &mut s.channels[0];
            c.accept(1, 0, &[1, 2]).unwrap();
            assert!(c.accept(id, t, &[3, 4]).is_err());
        }
    }
    #[test]
    fn dual_feedback_requires_three_planes() {
        let mut s = Stream::rapid();
        let mut v = vec![[2., 2.]; 48];
        v[36..].fill([15., 15.]);
        s.rapid = Some(v);
        s.channels[2].count = 3;
        s.channels[2].mean = 58.;
        assert!(!s.light_response(58.));
        s.channels[2].mean = 90.;
        assert!(s.light_response(58.));
        s.rapid.as_mut().unwrap()[36..].fill([2., 15.]);
        assert!(!s.light_response(58.));
    }
    #[test]
    fn rapid_cadence_and_recovery() {
        let mut s = Stream::rapid();
        for id in 1..=5 {
            for i in 0..2 {
                let mut b = packet(i, id);
                b[12..16].copy_from_slice(&(250 * id).to_be_bytes());
                feed(&mut s, &b).unwrap();
            }
        }
        assert_eq!(s.pairs(), 4);
        assert!(s.finish(6).is_err());
        assert!(s.channels[0].accept(6, 1750, &[1, 2]).is_err());
        let mut levels = vec![[3., 4.]; 240];
        assert!(verify_rapid(&levels).is_err());
        levels[36..195].fill([36., 41.]);
        verify_rapid(&levels).unwrap();
        assert!(verify_lit(&levels, 55).is_err());
        let mut short = levels.clone();
        short[90..].fill([3., 4.]);
        verify_lit(&short, 82).unwrap();
        assert!(verify_rapid(&short).is_err());
        levels[225..].fill([36., 41.]);
        assert!(verify_rapid(&levels).is_err());
    }
    #[test]
    fn fragmented_bounded() {
        let mut s = Stream::default();
        let mut capacity = 0;
        for id in 1..=20 {
            for i in 0..3 {
                feed(&mut s, &packet(i, id)).unwrap()
            }
            if id == 2 {
                capacity = s.buf.capacity()
            }
            if id > 2 {
                assert_eq!(s.buf.capacity(), capacity)
            }
        }
        s.push(&packet(0, 21)[..64]).unwrap();
        s.finish(1).unwrap();
        assert_eq!(s.pairs(), 20);
        assert_eq!(s.channels[2].count, 20);
        assert!(s.finish(3).is_err());
    }
    #[test]
    fn bad_pair_and_boundary() {
        let mut s = Stream::default();
        feed(&mut s, &packet(0, 1)).unwrap();
        feed(&mut s, &packet(1, 2)).unwrap();
        assert!(s.push(&packet(2, 1)[..64]).is_err());
        assert!(Stream::default().push(&[0; 64]).is_err());
    }
    #[test]
    fn hour_of_counters_and_faults() {
        let mut c = Channel::default();
        let (mut id, mut t) = (u32::MAX - 1000, u32::MAX - 5000);
        for i in 0..72000 {
            c.accept(id, t, &[0, 1, (i % 251) as u8]).unwrap();
            id = id.wrapping_add(1);
            t = t.wrapping_add(500);
        }
        assert_eq!(c.count, 72000);
        assert!(c.accept(id, t.wrapping_add(2), &[1, 2]).is_err());
        assert!(c.accept(id, t.wrapping_sub(2), &[1, 2]).is_err());
        assert!(c.accept(id, t.wrapping_add(1), &[1, 2]).is_ok());
    }
    #[test]
    fn transport_faults() {
        let mut s = Stream::default();
        assert!(s.push(&vec![0; 262145]).is_err());
        let mut s = Stream::default();
        feed(&mut s, &packet(0, 1)).unwrap();
        let mut b = packet(1, 1);
        b[15] ^= 1;
        feed(&mut s, &b).unwrap();
        assert!(s.push(&packet(2, 1)[..64]).is_err());
        let mut s = Stream::default();
        for id in 1..=3 {
            feed(&mut s, &packet(0, id)).unwrap();
            feed(&mut s, &packet(1, id)).unwrap();
        }
        assert!(s.push(&packet(0, 4)[..64]).is_err());
    }
    #[test]
    fn recording_distinguishes_jitter_from_loss() {
        let mut s = Stream::recording();
        let c = &mut s.channels[2];
        c.accept(1, 0, &[0, 1]).unwrap();
        c.accept(2, 440, &[1, 2]).unwrap();
        assert!(c.accept(4, 1440, &[3, 4]).is_err());
        let c = &mut s.channels[0];
        c.accept(1, 0, &[0, 1]).unwrap();
        assert!(c.accept(2, 440, &[1, 2]).is_err());
    }
    #[test]
    fn extended_light_windows() {
        for seconds in [14, 32] {
            let mut s = Stream::rapid();
            s.pairs = seconds * 40 - 1;
            let n = s.pairs as usize;
            let levels = s.rapid.as_mut().unwrap();
            levels.resize(n, [3., 4.]);
            levels[36..n - 44].fill([36., 41.]);
            s.finish(seconds).unwrap();
            assert!(s.finish(6).is_err());
            let v = s.rapid.as_mut().unwrap();
            v[310..].fill([3., 4.]);
            v.truncate(354);
            s.finish_paused(310).unwrap();
            assert!(s.finish_paused(330).is_err());
            s.rapid.as_mut().unwrap()[342..].fill([36., 41.]);
            assert!(s.finish_paused(310).is_err());
        }
    }
    #[test]
    fn exposure_restore_requires_measured_dark_tail() {
        let mut data = vec![[1.069, 1.114]; 244];
        data[35..200].fill([25., 25.]);
        data[200..].fill([1.996, 2.468]);
        assert!(
            verify_lit(&data, 192)
                .unwrap_err()
                .to_string()
                .contains("Return to ambient")
        );
        // A command alone cannot make this pass. All final readings must
        // actually be dark at the restored shutter.
        data[232..].fill([1.09, 1.15]);
        verify_lit(&data, 192).unwrap();
        data[232..].fill([1., 25.]);
        assert!(verify_lit(&data, 192).is_err());
        data[232..].fill([1.09, 1.15]);
        data[60..150].fill([1., 1.]);
        assert!(
            verify_lit(&data, 192)
                .unwrap_err()
                .to_string()
                .contains("Sustained IR")
        );
    }
    #[test]
    fn rolling_brightness_retains_early_losses_and_final_dark_frames() {
        for (lost, stuck) in [(false, false), (true, false), (false, true)] {
            let mut s = Stream::rapid_fill();
            for i in 0..144080 {
                let lit = (36..144036).contains(&i) && (!lost || i > 15000);
                let row = if lit || (stuck && i >= 144036) {
                    [30., 31.]
                } else {
                    [3., 4.]
                };
                let v = s.rapid.as_mut().unwrap();
                v.push(row);
                fold(v, &mut s.folded, &mut s.bright, None);
                assert!(v.len() < 256);
            }
            assert_eq!(s.finish_paused(144036).is_ok(), !lost && !stuck);
        }
    }
    #[test]
    fn channel_integrity() {
        let mut c = Channel::default();
        c.accept(u32::MAX, u32::MAX, &[0, 0]).unwrap();
        c.accept(0, 499, &[1, 2]).unwrap();
        assert!(c.accept(2, 999, &[3, 4]).is_err());
        assert!(c.accept(1, 999, &[1, 2]).is_err());
        assert!(c.accept(1, 999, &[1, 1]).is_err());
        assert!(c.accept(1, 9999, &[2, 3]).is_err());
    }
}
