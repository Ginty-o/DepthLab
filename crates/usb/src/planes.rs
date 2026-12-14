//! Accept only observed strides. Skip the unconfirmed final packet.
//! Mono headers occupy the start of the first row. Skip that incomplete row.
use crate::trace::Header;
pub(crate) fn pixel_start(texture: bool) -> usize {
    if texture { 64 } else { 1536 }
}
pub struct Plane<'a> {
    pub packet_offset: usize,
    pub chroma: Option<&'a [u8]>,
    pub id: u32,
    pub channel: &'static str,
    pub pixels: &'a [u8],
    pub width: u32,
    pub height: u32,
    pub counter: u32,
}
pub fn planes(data: &[u8]) -> Vec<Plane<'_>> {
    let mut result = vec![];
    let mut prev = None;
    for (i, h) in data
        .windows(64)
        .enumerate()
        .filter_map(|(i, b)| Some((i, Header::parse(b)?)))
    {
        if let Some((p, header)) = prev.replace((i, h)) {
            let layout = match (header.kind, header.sensor, header.declared, i - p) {
                (0, 0, 1941441, 1941504) => Some(("mono0", 1536, 1263)),
                (0, 16, 1941440, 1941505) => Some(("mono16", 1536, 1263)),
                (7, 0, 1, 3456065) => Some(("luma", 1920, 1200)),
                _ => None,
            };
            if let Some((channel, width, height)) = layout {
                let start = p + pixel_start(channel == "luma");
                result.push(Plane {
                    packet_offset: p,
                    chroma: (channel == "luma").then(|| &data[p + 64 + 2304000..i - 1]),
                    id: header.frame,
                    channel,
                    pixels: &data[start..start + (width * height) as usize],
                    width,
                    height,
                    counter: u32::from_be_bytes(data[p + 12..p + 16].try_into().unwrap()),
                });
            }
        }
    }
    result
}
#[test]
fn exact_stride() {
    let mut b = vec![0; 1941504 + 64];
    for p in [0, 1941504] {
        b[p..p + 12].copy_from_slice(&[61, 64, 0, 0, 0, 0, 0, 9, 0, 29, 159, 193]);
        b[p + 56..p + 64].copy_from_slice(&[254, 1, 254, 1, 254, 1, 254, 1]);
    }
    b[64] = 99;
    b[1536] = 42;
    b[1941503] = 123;
    assert_eq!(planes(&b)[0].pixels[0], 42);
    assert_eq!(planes(&b)[0].pixels.last(), Some(&123));
    assert_eq!(planes(&b)[0].pixels.len(), 1536 * 1263);
    b.remove(70);
    assert!(planes(&b).is_empty());
}
