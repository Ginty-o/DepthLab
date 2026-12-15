use super::Link;
use crate::{Result, trace::Header};
#[derive(Debug)]
pub enum Event<'a> {
    Usb(crate::recording::Frame<'a>),
    Jpeg {
        stereo: bool,
        id: u32,
        ticks: u32,
        jpeg: &'a [u8],
    },
    Motion(crate::wifi::images::Motion),
    Cooling([u8; 10]),
}
#[derive(Debug)]
pub struct Index {
    pub channel: usize,
    pub id: u32,
    pub ticks: u32,
    pub host_us: u64,
    pub bracket: Option<(u32, u32)>,
}
#[derive(Debug, Default)]
pub struct Report {
    pub start_pair: Option<u64>,
    pub pause_pair: Option<u64>,
    pub link: Option<Link>,
    pub seconds: u64,
    pub frames: [u64; 3],
    pub missing: [u64; 3],
    pub skipped_pair: Option<u64>,
    pub timing_outliers: [u64; 3],
    pub samples: usize,
    pub motion_gaps: usize,
    pub uncovered: usize,
    pub cooling: usize,
    pub partial_bytes: usize,
    pub unpaired_left: bool,
}
impl Report {
    pub fn mapping_start(&self) -> u64 {
        self.start_pair.unwrap_or(35)
    }
    pub fn mapping_end(&self) -> u64 {
        self.pause_pair.unwrap_or_else(|| {
            let end = self.seconds.saturating_mul(40).saturating_sub(45);
            end.saturating_sub(u64::from(self.skipped_pair.is_some_and(|i| i < end)))
        })
    }
    pub fn verify(&self) -> Result<()> {
        if self.link.is_some_and(Link::rapid) {
            let fill = self.link == Some(Link::RapidFill);
            let count = self.frames[1];
            if !(self.seconds == 6 || fill && matches!(self.seconds, 14 | 32)) {
                return Err("invalid Rapid budget".into());
            }
            let max = self.seconds * 40;
            let gap_ok = match self.skipped_pair {
                None => self.missing == [0; 3],
                Some(i) => fill && self.missing == [1, 1, 0] && i > 0 && i < count,
            };
            let length_ok = match self.pause_pair {
                Some(at) if fill => {
                    (64..=max - 36).contains(&at)
                        && (at + 32..=at + 56).contains(&count)
                        && count <= max + 2
                }
                _ => {
                    count
                        .saturating_add(u64::from(self.skipped_pair.is_some()))
                        .abs_diff(max)
                        <= 2
                }
            };
            if self
                .start_pair
                .is_some_and(|i| !fill || i < 35 || i >= self.mapping_end())
            {
                return Err("invalid mapping interval".into());
            }
            if !length_ok
                || self.cooling < if fill { (count / 12) as usize } else { 3 }
                || self.samples < if fill { (count * 18) as usize } else { 4500 }
                || self.uncovered != 0
                || self.motion_gaps != 0
                || !gap_ok
                || self.frames[0] != self.frames[1] + u64::from(self.unpaired_left)
                || self.frames[2] < if fill { (count / 30).max(3) } else { 8 }
                || self.timing_outliers[..2] != [0, 0]
            {
                return Err(format!("incomplete rapid capture: {self:?}").into());
            }
            return Ok(());
        }
        if !(2..=30).contains(&self.seconds)
            || self.cooling < 3
            || self.samples < self.seconds as usize * 750
            || self.uncovered != 0
            || self.motion_gaps != 0
            || self.missing != [0; 3]
            || self.frames[1] + 2 < self.seconds * 20
            || self.frames[2].abs_diff(self.frames[1]) > 1
        {
            return Err(format!("incomplete sensor coverage: {self:?}").into());
        }
        Ok(())
    }
}
#[derive(Default)]
pub(super) struct State {
    buf: Vec<u8>,
    motion: Vec<u32>,
    images: Vec<Index>,
    prev: [Option<(u32, u32)>; 3],
    pending_wifi: bool,
    left: Option<(u32, u32)>,
    r: Report,
}
impl State {
    fn image(&mut self, k: usize, id: u32, t: u32, us: u64) -> Result<()> {
        if let Some((last, tick)) = self.prev[k] {
            let d = id.wrapping_sub(last);
            if d == 0 || d >= 1 << 31 {
                return Err("frame order".into());
            }
            self.r.missing[k] += u64::from(d - 1);
            let dt = t.wrapping_sub(tick);
            if d == 2 && k < 2 && self.r.link == Some(Link::RapidFill) {
                if dt.abs_diff(500) > 1 {
                    return Err("gap cadence mismatch".into());
                }
                if k == 0 {
                    self.r.skipped_pair = Some(self.r.frames[0])
                } else if self.r.skipped_pair != Some(self.r.frames[1]) {
                    return Err("unmatched skip".into());
                }
            }
            let good = if self.r.link.is_some_and(Link::rapid) {
                if k == 2 {
                    dt.abs_diff(6750) <= 1 || dt.abs_diff(7000) <= 1
                } else {
                    dt.abs_diff(250) <= 1
                }
            } else {
                dt.abs_diff(500) <= 1
            };
            self.r.timing_outliers[k] += u64::from(d == 1 && !good);
        }
        self.prev[k] = Some((id, t));
        self.r.frames[k] += 1;
        if self.images.len() >= 10000 {
            return Err("image index limit".into());
        }
        self.images.push(Index {
            channel: k,
            id,
            ticks: t,
            host_us: us,
            bracket: None,
        });
        Ok(())
    }
    fn imu(
        &mut self,
        b: &[u8],
        wifi: bool,
        mut emit: impl FnMut(Event<'_>) -> Result<()>,
    ) -> Result<()> {
        if b.len() != if wifi { 232 } else { 228 }
            || b[64..68] != [4, 61, 160, 0]
            || (wifi && b[228..] != [254, 1, 254, 1])
        {
            return Err("invalid motion envelope".into());
        }
        let h = Header::parse(&b[..64]).ok_or("motion header")?;
        if (h.kind, h.sensor, h.declared) != (6, 0, (b.len() - 64) as u32) {
            return Err("motion length".into());
        }
        for s in b[68..228].chunks_exact(16) {
            let ticks = u32::from_be_bytes([s[1], s[0], s[3], s[2]]);
            if let Some(&p) = self.motion.last() {
                let dt = ticks.wrapping_sub(p);
                if dt == 0 || ticks.wrapping_sub(self.motion[0]) <= p.wrapping_sub(self.motion[0]) {
                    return Err("motion order".into());
                }
                self.r.motion_gaps += usize::from(!matches!(dt, 12 | 13));
            }
            if self.motion.len() >= 100000 {
                return Err("motion index limit".into());
            }
            self.motion.push(ticks);
            emit(Event::Motion(crate::wifi::images::Motion {
                ticks,
                axes: std::array::from_fn(|i| i16::from_le_bytes([s[4 + 2 * i], s[5 + 2 * i]])),
            }))?;
        }
        Ok(())
    }
    pub(super) fn feed(
        &mut self,
        link: Link,
        kind: u8,
        b: &[u8],
        us: u64,
        visit: &mut impl FnMut(u64, Event<'_>) -> Result<()>,
    ) -> Result<()> {
        match kind {
            5 if link == Link::RapidFill
                && self.r.start_pair.is_none()
                && self.r.pause_pair.is_none() =>
            {
                let at = u64::from_le_bytes(b.try_into()?);
                if !matches!(self.r.frames[1].checked_sub(at), Some(0 | 1))
                    || !(35..=1244).contains(&at)
                {
                    return Err("invalid mapping start".into());
                }
                self.r.start_pair = Some(at);
                return Ok(());
            }
            4 if link.rapid() && self.r.pause_pair.is_none() => {
                let at = u64::from_le_bytes(b.try_into()?);
                if !matches!(self.r.frames[1].checked_sub(at), Some(0 | 1))
                    || !(64..=if link == Link::RapidFill { 1244 } else { 204 }).contains(&at)
                {
                    return Err("invalid pause marker".into());
                }
                self.r.pause_pair = Some(at);
                return Ok(());
            }
            3 => {
                self.r.cooling += 1;
                return visit(us, Event::Cooling(b.try_into()?));
            }
            2 if link != Link::Wifi => return self.imu(b, false, |e| visit(us, e)),
            1 => (),
            _ => return Err("unknown input".into()),
        }
        let mut buf = std::mem::take(&mut self.buf);
        buf.extend_from_slice(b);
        while buf.len() >= 64 {
            let h = Header::parse(&buf[..64]).ok_or("packet header")?;
            let n = if link != Link::Wifi {
                crate::stream::layout(&buf)?.2
            } else {
                64 + h.declared as usize
            };
            if !(72..=8388672).contains(&n) {
                return Err("packet size".into());
            }
            if buf.len() < n {
                break;
            }
            let p = &buf[..n];
            if link != Link::Wifi {
                let f = crate::recording::frame(p)?;
                let key = Some((f.id, f.ticks));
                match f.channel {
                    0 => {
                        if self.left.is_some() {
                            return Err("missing right".into());
                        }
                        self.left = key;
                    }
                    1 if self.left.take() != key => return Err("stereo mismatch".into()),
                    _ => (),
                }
                self.r.link = Some(link);
                self.image(f.channel, f.id, f.ticks, us)?;
                visit(us, Event::Usb(f))?;
            } else if h.kind == 6 {
                self.imu(p, true, |e| visit(us, e))?
            } else {
                let stereo = match (h.kind, h.sensor) {
                    (0, 16) => true,
                    (7, 0) => false,
                    _ => return Err("wireless sensor".into()),
                };
                if p[64..66] != [255, 216] || !p.ends_with(&[255, 217, 254, 1, 254, 1]) {
                    return Err("JPEG envelope".into());
                }
                let ticks = u32::from_be_bytes(p[12..16].try_into()?);
                if stereo == self.pending_wifi && self.r.frames != [0; 3] {
                    return Err("wireless image pair order".into());
                }
                self.pending_wifi = stereo;
                if stereo {
                    self.image(0, h.frame, ticks, us)?;
                }
                self.image(if stereo { 1 } else { 2 }, h.frame, ticks, us)?;
                visit(
                    us,
                    Event::Jpeg {
                        stereo,
                        id: h.frame,
                        ticks,
                        jpeg: &p[64..n - 4],
                    },
                )?;
            }
            buf.drain(..n);
        }
        self.buf = buf;
        Ok(())
    }
    pub(super) fn finish(
        mut self,
        link: Link,
        seconds: u64,
        mut index: impl FnMut(Index) -> Result<()>,
    ) -> Result<Report> {
        if link == Link::Wifi && (!self.buf.is_empty() || self.pending_wifi) {
            return Err("partial wireless packet".into());
        }
        self.r.partial_bytes = self.buf.len();
        self.r.unpaired_left = self.left.is_some();
        self.r.link = Some(link);
        self.r.seconds = seconds;
        self.r.samples = self.motion.len();
        for mut image in self.images {
            image.bracket = bracket(&self.motion, image.ticks);
            self.r.uncovered += usize::from(image.bracket.is_none());
            index(image)?;
        }
        Ok(self.r)
    }
}
pub(super) fn bracket(m: &[u32], t: u32) -> Option<(u32, u32)> {
    let start = *m.first()?;
    let i = m.partition_point(|x| x.wrapping_sub(start) < t.wrapping_sub(start));
    let hi = *m.get(i)?;
    if hi == t {
        return Some((t, t));
    }
    let lo = *m.get(i.checked_sub(1)?)?;
    matches!(hi.wrapping_sub(lo), 12 | 13).then_some((lo, hi))
}

#[cfg(test)]
mod pause_tests {
    use super::*;
    #[test]
    fn wrap_and_skip() {
        let mut s = State::default();
        s.r.link = Some(Link::RapidFill);
        for k in 0..2 {
            s.image(k, u32::MAX, u32::MAX - 100, 0).unwrap()
        }
        for k in 0..2 {
            s.image(k, 1, 399, 0).unwrap()
        }
        assert_eq!(s.r.skipped_pair, Some(1));
        assert_eq!(s.r.missing, [1, 1, 0]);
        assert!(s.image(0, 3, 700, 0).is_err());
    }
    #[test]
    #[ignore = "requires a complete local RapidFill capture"]
    fn omit_one_pair_from_recording() -> Result<()> {
        let mut s = State::default();
        s.r.link = Some(Link::RapidFill);
        let mut stream = crate::stream::Stream::rapid_fill();
        let mut left = 0;
        let mut r = crate::session::replay(
            std::fs::File::open(std::env::var("DEPTHLAB_GAP_FIXTURE")?)?,
            |us, event| {
                if let Event::Usb(f) = event {
                    if f.channel == 0 {
                        left += 1
                    }
                    if f.channel < 2 && left == 58 {
                        return Ok(());
                    }
                    for chunk in f.packet.chunks(123457) {
                        stream.push(chunk)?
                    }
                    s.image(f.channel, f.id, f.ticks, us)?;
                }
                Ok(())
            },
        )?;
        r.verify()?;
        assert_eq!(r.link, Some(Link::RapidFill));
        assert_eq!(r.missing, [0; 3]);
        assert_eq!(s.r.skipped_pair, Some(57));
        assert_eq!(s.r.missing, [1, 1, 0]);
        assert_eq!(s.r.frames[1] + 1, r.frames[1]);
        r.frames = s.r.frames;
        r.missing = s.r.missing;
        r.skipped_pair = s.r.skipped_pair;
        stream.finish(r.seconds)?;
        println!("after skip {r:?}");
        r.verify()
    }
    #[test]
    fn mapping_order() {
        let mut s = State::default();
        s.r.frames[1] = 95;
        let mut visit = |_: u64, _: Event<'_>| Ok(());
        let bytes = 94u64.to_le_bytes();
        assert!(s.feed(Link::Rapid, 5, &bytes, 0, &mut visit).is_err());
        s.feed(Link::RapidFill, 5, &bytes, 1, &mut visit).unwrap();
        assert_eq!(s.r.mapping_start(), 94);
        assert!(s.feed(Link::RapidFill, 5, &bytes, 2, &mut visit).is_err());
    }
    #[test]
    fn validated_pause() {
        let mut s = State::default();
        s.r.frames[1] = 101;
        let mut visit = |_: u64, _: Event<'_>| Ok(());
        assert!(
            s.feed(Link::Usb, 4, &100u64.to_le_bytes(), 2, &mut visit)
                .is_err()
        );
        s.feed(Link::Rapid, 4, &100u64.to_le_bytes(), 2, &mut visit)
            .unwrap();
        assert_eq!(s.r.pause_pair, Some(100));
        assert!(
            s.feed(Link::Rapid, 4, &100u64.to_le_bytes(), 3, &mut visit)
                .is_err()
        );
    }
}
