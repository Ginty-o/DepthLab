//! Finite fallbacks for the optional layer. No retries after explicit cancellation.
//! Stop before publishing anything until a complete in-memory surface is available.
use depthlab_usb::Result;
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Source {
    Color,
    Cached,
    Native,
}
impl Source {
    pub fn volume(self) -> &'static str {
        match self {
            Self::Color => "depth.vol",
            Self::Cached => "checked.vol",
            Self::Native => "stereo.vol",
        }
    }
}
fn storage_full(e: &(dyn std::error::Error + 'static)) -> bool {
    e.downcast_ref::<std::io::Error>()
        .is_some_and(|e| e.kind() == std::io::ErrorKind::StorageFull)
}
pub(super) fn finish<T>(
    primary: Result<bool>,
    adaptive: bool,
    cached: bool,
    check: impl Fn() -> Result<()>,
    mut try_layer: impl FnMut(Source) -> Result<T>,
    mut record: impl FnMut(&str),
) -> Result<T> {
    check()?;
    let color = match primary {
        Ok(ready) => ready,
        Err(e) if adaptive && !storage_full(&*e) => {
            record(&format!("Optional color correction unavailable. {e}"));
            false
        }
        Err(e) => return Err(e),
    };
    for src in [Source::Color, Source::Cached, Source::Native] {
        if !match src {
            Source::Color => color,
            Source::Cached => adaptive && cached,
            Source::Native => adaptive,
        } {
            continue;
        }
        check()?;
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| try_layer(src)))
            .unwrap_or_else(|p| {
                Err(format!("Worker stopped. {}", crate::rebuild::panic_reason(&*p)).into())
            });
        check()?;
        match result {
            Ok(value) => return Ok(value),
            Err(e) => {
                record(&format!("{src:?} reconstruction failed. {e}"));
                if !adaptive || src == Source::Native || storage_full(&*e) {
                    return Err(e);
                }
            }
        }
    }
    Err("No available detail source".into())
}

#[cfg(test)]
mod tests {
    use super::{Source::*, *};
    #[test]
    fn surface_reader_survives_two_bad_inputs_and_keeps_measured_plane() -> Result<()> {
        use std::{fs, io::Write};
        let dir = std::env::temp_dir().join(format!(
            "depthlab-surface-{}-{}",
            std::process::id(),
            crate::layers::stamp()
        ));
        fs::create_dir(&dir)?;
        fs::write(dir.join(Color.volume()), b"bad magic and stale data")?;
        fs::write(dir.join(Cached.volume()), b"DLVOL040")?;
        let mut raw = std::io::BufWriter::new(fs::File::create_new(dir.join(Native.volume()))?);
        raw.write_all(b"DLVOL040")?;
        raw.write_all(&6u32.to_le_bytes())?;
        raw.write_all(&1u32.to_le_bytes())?;
        let mut depth = vec![0u8; 768 * 632 * 4];
        for y in 280..352 {
            for x in 335..433 {
                let k = 4 * (y * 768 + x);
                depth[k..k + 4].copy_from_slice(&300.15f32.to_le_bytes());
            }
        }
        for _ in 0..6 {
            for v in [1f32, 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 300.] {
                raw.write_all(&v.to_le_bytes())?;
            }
            raw.write_all(&depth)?;
        }
        raw.flush()?;
        drop(raw);
        let mut errors = vec![];
        let (m, _, spacing) = finish(
            Ok(true),
            true,
            true,
            || Ok(()),
            |src| {
                super::super::extract(
                    &dir,
                    &dir.join(src.volume()),
                    0.48,
                    None,
                    Default::default(),
                    || Ok(()),
                )
            },
            |s| errors.push(s.to_owned()),
        )?;
        assert_eq!(errors.len(), 2);
        assert!(errors[0].contains("bad detail volume"));
        assert_eq!(spacing, 0.48);
        assert!(m.faces.len() > 200 && m.vertices.iter().all(|v| (v.z - 0.15).abs() < 0.001));
        for file in [
            Color.volume(),
            Cached.volume(),
            Native.volume(),
            "stage.txt",
        ] {
            fs::remove_file(dir.join(file))?
        }
        fs::remove_dir(dir)?;
        Ok(())
    }
    #[test]
    fn broken_color_volume_and_truncated_cache_regenerate_once() {
        let mut order = vec![];
        let mut log = vec![];
        let result = finish(
            Ok(true),
            true,
            true,
            || Ok(()),
            |src| {
                order.push(src);
                match src {
                    Color => Err("trailing depth data".into()),
                    Cached => Err(std::io::Error::from(std::io::ErrorKind::UnexpectedEof).into()),
                    Native => Ok(42),
                }
            },
            |s| log.push(s.to_owned()),
        )
        .unwrap();
        assert_eq!(result, 42);
        assert_eq!(order, [Color, Cached, Native]);
        assert_eq!(log.len(), 2);
    }
    #[test]
    fn fixed_quality_and_full_disk_never_fall_through() {
        for adaptive in [false, true] {
            let mut count = 0;
            let result: Result<()> = finish(
                Ok(true),
                adaptive,
                true,
                || Ok(()),
                |src| {
                    count += 1;
                    assert_eq!(src, Color);
                    if adaptive {
                        Err(std::io::Error::from(std::io::ErrorKind::StorageFull).into())
                    } else {
                        Err("no supported surface".into())
                    }
                },
                |_| {},
            );
            assert!(result.is_err());
            assert_eq!(count, 1);
        }
    }
    #[test]
    fn cancelled_or_unrecoverable_never_returns_success() {
        let cancelled = std::cell::Cell::new(false);
        let mut order = vec![];
        let err = finish(
            Ok(true),
            true,
            true,
            || {
                if cancelled.get() {
                    Err("cancel".into())
                } else {
                    Ok(())
                }
            },
            |src| {
                order.push(src);
                cancelled.set(true);
                Ok(2)
            },
            |_| {},
        )
        .unwrap_err();
        assert_eq!(err.to_string(), "cancel");
        assert_eq!(order, [Color]);
        let result: Result<()> = finish(
            Ok(false),
            true,
            false,
            || Ok(()),
            |src| {
                order.push(src);
                Err("bad prefix".into())
            },
            |_| {},
        );
        assert_eq!(result.unwrap_err().to_string(), "bad prefix");
        assert_eq!(order, [Color, Native]);
    }
    #[test]
    fn cache_worker_panic_isolated_from_raw_reader() {
        let result = finish(
            Err("color".into()),
            true,
            true,
            || Ok(()),
            |src| {
                if src == Cached {
                    panic!("cache worker")
                }
                Ok(src)
            },
            |_| {},
        )
        .unwrap();
        assert_eq!(result, Native);
    }
}
