//! Read-only review. Surface subsets and plane patches never enter the project geometry.
use super::{
    finish::metadata::Data,
    planes::{Plane, Survey, V},
};
use crate::{MINT, mesh_gpu::Buffers, viewport::Scene, workbench::Geometry};
use eframe::egui::*;
use std::{collections::BTreeMap, path::Path, sync::Arc};

#[derive(Default, PartialEq, Eq, Clone, Copy)]
enum Layer {
    #[default]
    Measured,
    Confirmed,
    Structure,
    Station,
}
#[derive(Clone)]
pub struct Surface {
    pub g: Arc<Geometry>,
    pub buf: Arc<Buffers>,
    pub inferred: bool,
}
impl Surface {
    fn confirmed(g: &Arc<Geometry>, s: &[u8]) -> Self {
        let ordinary = g
            .faces
            .iter()
            .filter(|f| f.iter().all(|&i| s[i as usize] >= 2))
            .copied()
            .collect();
        Self {
            g: g.clone(),
            buf: Arc::new(Buffers {
                ordinary,
                selected: vec![],
            }),
            inferred: false,
        }
    }
    fn structure(g: &Geometry, d: &Data, up: V) -> Self {
        let near: Vec<_> = d
            .support
            .iter()
            .enumerate()
            .filter(|&(_, n)| *n >= 2)
            .map(|(i, _)| g.at(i as u32))
            .collect();
        let survey = Survey::measured(&near, &d.recovered, up);
        let mut vertices = vec![];
        let mut faces = vec![];
        for plane in &survey.planes {
            patch(
                plane,
                up,
                near.iter().chain(&d.recovered).copied(),
                &mut vertices,
                &mut faces,
            );
        }
        let buf = Arc::new(Buffers {
            ordinary: faces.clone(),
            selected: vec![],
        });
        Self {
            g: Arc::new(Geometry { vertices, faces }),
            buf,
            inferred: true,
        }
    }
}
// Rasterize only occupied 12 cm cells on finite planes. Do not span openings,
// extend to a virtual corner or use the distant context to invent a wall.
fn patch(
    p: &Plane,
    up: V,
    points: impl Iterator<Item = V>,
    vertices: &mut Vec<[f32; 7]>,
    faces: &mut Vec<[u32; 3]>,
) {
    let x = if p.horizontal {
        p.n.cross(&V::x())
            .try_normalize(0.3)
            .unwrap_or_else(|| p.n.cross(&V::z()).normalize())
    } else {
        p.n.cross(&up).normalize()
    };
    let y = p.n.cross(&x);
    let mut bins = BTreeMap::<(i32, i32), usize>::new();
    for v in points {
        if p.signed(v).abs() > 20. {
            continue;
        }
        let q = v - p.center;
        if q.dot(&x).abs() > p.extent[0] * 0.65 + 120.
            || q.dot(&y).abs() > p.extent[1] * 0.65 + 120.
        {
            continue;
        }
        *bins
            .entry((
                (q.dot(&x) / 120.).floor() as i32,
                (q.dot(&y) / 120.).floor() as i32,
            ))
            .or_default() += 1;
    }
    for (&(i, j), &n) in &bins {
        let adjacent = [(i - 1, j), (i + 1, j), (i, j - 1), (i, j + 1)]
            .into_iter()
            .filter(|k| bins.get(k).is_some_and(|&n| n >= 3))
            .count();
        if n < 3 || adjacent < 2 || vertices.len() >= 1_200_000 {
            continue;
        }
        let k = vertices.len() as u32;
        for (u, v) in [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)] {
            let q = p.center - p.signed(p.center) * p.n + (x * u as f32 + y * v as f32) * 120.;
            vertices.push([q.x, q.y, q.z, p.n.x, p.n.y, p.n.z, 1.]);
        }
        faces.extend([[k, k + 1, k + 2], [k, k + 2, k + 3]]);
    }
}
#[derive(Default)]
pub struct Layers {
    layer: Layer,
    far: bool,
    point_view: Option<Box<Scene>>,
    confirmed: Option<Surface>,
    inferred: Option<Surface>,
}
impl Layers {
    pub fn show(
        &mut self,
        ui: &mut Ui,
        path: &Path,
        g: &Arc<Geometry>,
        d: &Data,
        level: bool,
    ) -> Option<Surface> {
        if d.recovered.is_empty() && d.far.is_empty() && self.layer == Layer::Measured {
            self.layer = Layer::Confirmed;
        }
        let old = (self.layer, self.far);
        ui.horizontal_wrapped(|ui| {
            for (kind, label, enabled, hint) in [
                (
                    Layer::Measured,
                    "Measured points",
                    !d.recovered.is_empty() || !d.far.is_empty(),
                    "Repeated stereo returns, including areas without triangles",
                ),
                (
                    Layer::Confirmed,
                    "Confirmed surface",
                    true,
                    "All three corners have support from at least two sampled frames",
                ),
                (
                    Layer::Structure,
                    "Inferred planes",
                    d.up.is_some(),
                    "Gravity-aligned planar approximation for layout only",
                ),
                (
                    Layer::Station,
                    "Stationary view",
                    d.station.as_ref().is_some_and(|p| !p.is_empty()),
                    "One stationary sample in its original camera coordinates",
                ),
            ] {
                if ui
                    .add_enabled(enabled, Button::selectable(self.layer == kind, label))
                    .on_hover_text(hint)
                    .clicked()
                {
                    self.layer = kind;
                }
            }
            if self.layer == Layer::Measured {
                if d.recovered.is_empty() {
                    self.far = true
                }
                ui.label(format!("{} near", d.recovered.len()));
                if !d.far.is_empty() {
                    ui.add_enabled(
                        !d.recovered.is_empty(),
                        Checkbox::new(&mut self.far, format!("Include {} distant", d.far.len())),
                    );
                }
            }
        });
        if old != (self.layer, self.far) {
            self.point_view = None;
        }
        match self.layer {
            Layer::Confirmed | Layer::Structure => {
                let surface = if self.layer == Layer::Structure {
                    ui.colored_label(Color32::from_rgb(255,187,91),"Layout estimate only. Gaps lack support. Inferred faces are excluded from measurement and export.");
                    let up = d.up?;
                    self.inferred
                        .get_or_insert_with(|| Surface::structure(g, d, up))
                } else {
                    ui.colored_label(MINT,"Repeated depth support on every vertex. Use RGB to compare with the camera.");
                    self.confirmed
                        .get_or_insert_with(|| Surface::confirmed(g, &d.support))
                };
                if surface.buf.ordinary.is_empty() {
                    ui.label("Insufficient repeated coverage for this layer.");
                    return None;
                }
                Some(surface.clone())
            }
            kind => {
                if self.point_view.is_none() {
                    let scene = if kind == Layer::Station {
                        Scene::station(d.station.clone()?)
                    } else {
                        let pts = d
                            .recovered
                            .iter()
                            .chain(d.far.iter().filter(|_| self.far))
                            .map(|p| depthlab_stereo::Point {
                                xyz: (*p).into(),
                                confidence: 0.,
                                intensity: 0,
                            })
                            .collect::<Vec<_>>();
                        if pts.is_empty() {
                            return None;
                        }
                        Scene::registered(pts)
                    };
                    self.point_view = Some(Box::new(scene));
                }
                if let Some(view) = self.point_view.as_mut() {
                    view.set_up(
                        d.up.filter(|_| kind == Layer::Measured && level)
                            .map(Into::into),
                    );
                    view.ui(ui, path);
                }
                None
            }
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    #[ignore = "Private saved Room mesh with support file"]
    fn room_layer_replay() {
        let path = std::path::PathBuf::from(std::env::var_os("DEPTHLAB_ROOM_OUTPUT").unwrap());
        let m = crate::fair::read_viewer(&path).unwrap();
        let g = Arc::new(Geometry {
            vertices: m
                .vertices
                .iter()
                .map(|p| [p.x, p.y, p.z, 0., 0., 1., 1.])
                .collect(),
            faces: m.faces.iter().map(|f| f.map(|i| i as u32)).collect(),
        });
        let meta = Data::read(&path, g.vertices.len()).unwrap();
        let checked = Surface::confirmed(&g, &meta.support);
        let layout = Surface::structure(&g, &meta, meta.up.unwrap());
        println!(
            "{} confirmed, {} layout triangles",
            checked.buf.ordinary.len(),
            layout.buf.ordinary.len()
        );
        assert!(
            checked
                .buf
                .ordinary
                .iter()
                .all(|f| f.iter().all(|&i| meta.support[i as usize] >= 2))
        );
        assert!(
            layout
                .buf
                .ordinary
                .iter()
                .flatten()
                .all(|&i| (i as usize) < layout.g.vertices.len())
        );
    }
    #[test]
    fn filtered_surface_keeps_original_rgb_indices_and_does_not_mutate() {
        let g = Arc::new(Geometry::fixture());
        let mut s = vec![3; 6];
        s[g.faces[0][0] as usize] = 1;
        let view = Surface::confirmed(&g, &s);
        assert_eq!(g.faces.len(), 2);
        assert_eq!(view.buf.ordinary, g.faces[1..]);
        assert!(Arc::ptr_eq(&g, &view.g));
    }
    #[test]
    fn inferred_patches_leave_openings() {
        let p = Plane {
            n: V::z(),
            d: 0.,
            horizontal: false,
            center: V::zeros(),
            spread: 0.,
            extent: [2000.; 2],
            occupied: 2e6,
        };
        let mut pts = vec![];
        for i in -8..8 {
            for j in -6..6 {
                if !(-2..2).contains(&i) {
                    for k in 1..=4 {
                        pts.push(V::new(
                            (120 * i + 12 * k) as f32,
                            (120 * j + 15 * k) as f32,
                            2.,
                        ));
                    }
                }
            }
        }
        let (mut vertices, mut faces) = (vec![], vec![]);
        patch(&p, V::y(), pts.into_iter(), &mut vertices, &mut faces);
        assert!(!faces.is_empty());
        assert!(vertices.iter().all(|v| v[0].abs() >= 240. && v[2] == 0.));
    }
}
