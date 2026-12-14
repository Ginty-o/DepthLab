//! E17. Do not assign UI actions to physical inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Gesture {
    Idle,
    Tap,
    DoubleTap,
    Hold,
    Unknown(u8),
}
impl From<u8> for Gesture {
    fn from(v: u8) -> Self {
        match v {
            0 => Self::Idle,
            1 => Self::Tap,
            2 => Self::DoubleTap,
            3 => Self::Hold,
            v => Self::Unknown(v),
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Keys {
    pub scan: Gesture,
    pub plus: Gesture,
    pub minus: Gesture,
}
impl From<[u8; 3]> for Keys {
    fn from(raw: [u8; 3]) -> Self {
        let [scan, plus, minus] = raw.map(Gesture::from);
        Self { scan, plus, minus }
    }
}
#[test]
fn gestures() {
    use Gesture::*;
    assert_eq!(
        Keys::from([1, 3, 2]),
        Keys {
            scan: Tap,
            plus: Hold,
            minus: DoubleTap
        }
    );
    assert_eq!(Keys::from([0, 0, 99]).minus, Unknown(99));
}
