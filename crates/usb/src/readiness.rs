//! Health of a short full-frame ambient burst, independent of control ACKs.
use crate::{
    Result,
    planes::{Plane, planes},
};
pub fn verify(data: &[u8]) -> Result<String> {
    validate(&planes(data))
}

pub(crate) fn validate(frames: &[Plane<'_>]) -> Result<String> {
    validate_at(frames, 500)
}
pub(crate) fn validate_at(frames: &[Plane<'_>], ticks: u32) -> Result<String> {
    let streams = ["mono0", "mono16", "luma"].map(|name| {
        frames
            .iter()
            .filter(|f| f.channel == name)
            .collect::<Vec<_>>()
    });
    for (name, s) in ["mono0", "mono16", "luma"].into_iter().zip(&streams) {
        if s.len() < 5 {
            return Err(format!("{name}: need 5 complete frames, got {}", s.len()).into());
        }
        for pair in s.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            if b.id != a.id.wrapping_add(1) || b.counter.wrapping_sub(a.counter).abs_diff(ticks) > 1
            {
                return Err(format!(
                    "{name}: discontinuity at {} -> {}, ticks {}, first {}, count {}",
                    a.id,
                    b.id,
                    b.counter.wrapping_sub(a.counter),
                    s[0].id,
                    s.len()
                )
                .into());
            }
        }
        // Ignore startup. Require non-uniform pixels and changing data, even on a static target.
        let tail = &s[s.len() - 4..];
        if tail
            .iter()
            .any(|f| f.pixels.is_empty() || f.pixels.iter().all(|&p| p == f.pixels[0]))
        {
            return Err(format!("{name}: flat plane after warmup").into());
        }
        if tail.windows(2).any(|w| w[0].pixels == w[1].pixels) {
            return Err(format!("{name}: repeated identical payload").into());
        }
    }
    let [left, right, color] = streams;
    let pairs = left
        .iter()
        .filter(|a| right.iter().any(|b| a.id == b.id && a.counter == b.counter))
        .count();
    // An unmatched interior frame cannot be explained by burst boundaries.
    for (a, b) in [(&left, &right), (&right, &left)] {
        if a[1..a.len() - 1]
            .iter()
            .any(|f| !b.iter().any(|g| g.id == f.id && g.counter == f.counter))
        {
            return Err("Unpaired interior mono frame".into());
        }
    }
    if pairs < 4
        || left.len() - pairs > 1
        || right.len() - pairs > 1
        || pairs.abs_diff(color.len()) > 1
    {
        return Err(format!(
            "Stream mismatch: {pairs} pairs from {}/{} mono and {} texture",
            left.len(),
            right.len(),
            color.len()
        )
        .into());
    }
    Ok(format!(
        "pairs={pairs} mono_first={} texture_first={} texture_count={} first_texture_ticks={} first_black={}",
        left[0].id,
        color[0].id,
        color.len(),
        color[1].counter.wrapping_sub(color[0].counter),
        color[0].pixels.iter().all(|&v| v == 0)
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    fn fixture() -> Vec<Plane<'static>> {
        let mut f = vec![];
        for id in 0..6u32 {
            for channel in ["mono0", "mono16", "luma"] {
                f.push(Plane {
                    packet_offset: 0,
                    id,
                    channel,
                    counter: id * 500,
                    width: 2,
                    height: 1,
                    chroma: None,
                    pixels: if id == 0 {
                        &[0, 0]
                    } else if id % 2 == 0 {
                        &[1, 3]
                    } else {
                        &[2, 4]
                    },
                });
            }
        }
        f
    }
    #[test]
    fn warmup_and_boundaries() {
        let mut f = fixture();
        f.pop();
        assert!(validate(&f).is_ok());
        f.pop();
        f.pop();
        f.pop();
        assert!(validate(&f).is_err())
    }
    #[test]
    fn startup_phase_change_stays_visible() {
        let mut f = fixture();
        for plane in &mut f {
            if plane.channel == "luma" {
                plane.counter += if plane.id == 0 { 6 } else { 20 };
            }
        }
        assert!(validate(&f).unwrap_err().to_string().contains("ticks 514"));
    }
    #[test]
    fn faster_period_requires_matching_texture() {
        let mut f = fixture();
        for p in &mut f {
            p.counter = p.id * 250;
        }
        assert!(validate_at(&f, 250).is_ok());
        assert!(validate(&f).is_err());
        for p in &mut f {
            if p.channel == "luma" {
                p.counter = p.id * 6750;
            }
        }
        assert!(validate_at(&f, 250).is_err());
    }
    #[test]
    fn counter_alignment() {
        let mut f = fixture();
        f[7].counter += 1;
        assert!(validate(&f).is_err());
        let mut f = fixture();
        f[8].counter += 2;
        assert!(validate(&f).is_err());
        let mut f = fixture();
        for p in &mut f {
            p.id = p.id.wrapping_sub(3);
            p.counter = p.counter.wrapping_sub(1000);
        }
        assert!(validate(&f).is_ok());
    }
    #[test]
    fn bad_streams() {
        for pixels in [&[1, 1][..], &[1, 3][..]] {
            let mut f = fixture();
            f[15].pixels = pixels;
            assert!(validate(&f).is_err())
        }
        let mut f = fixture();
        f[10].id += 1;
        assert!(validate(&f).is_err());
        let mut f = fixture();
        for v in &mut f {
            if v.channel == "mono16" {
                v.counter += 1
            }
        }
        assert!(validate(&f).is_err())
    }
}
