//! Advisory only. The optical watchdog and the physical exposure steps remain separate.
pub fn advise(eyes: [&[u8]; 2], cropped: bool) -> Option<&'static str> {
    let mut dim = false;
    for im in eyes {
        if im.len() != 1536 * 1263 {
            return None;
        }
        let (x, y, w, h) = if cropped {
            (128, 119, 1280, 1024)
        } else {
            (0, 0, 1536, 1263)
        };
        let (mut n, mut light, mut saturated) = (0, 0, 0);
        for row in (y + 4..y + h - 4).step_by(13) {
            for &v in im[row * 1536 + x + 4..row * 1536 + x + w - 4]
                .iter()
                .step_by(13)
            {
                n += 1;
                light += i32::from(v >= 18);
                saturated += i32::from(v >= 250);
            }
        }
        if saturated * 20 > n {
            return Some("IR clipping. Try less exposure or change angle.");
        }
        dim |= light * 10 < n;
    }
    dim.then_some("Low IR signal. Move closer or try more exposure.")
}
#[test]
fn advice_uses_both_eyes_and_ignores_padding() {
    let mut v = vec![255; 1536 * 1263];
    for row in 119..1143 {
        v[row * 1536 + 128..row * 1536 + 1408].fill(48);
    }
    let low = vec![3; 1536 * 1263];
    assert!(advise([&v, &v], true).is_none());
    assert!(advise([&v, &low], true).unwrap().contains("Low"));
    assert!(advise([&low, &v], false).unwrap().contains("clipping"));
    assert!(advise([&[], &v], false).is_none());
}
