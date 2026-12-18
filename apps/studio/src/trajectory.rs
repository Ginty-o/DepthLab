//! Finish stores pre-correction ICP and the causal decisions separately.
use depthlab_stereo::{
    hybrid::{Estimate, navigate::Navigator},
    tracking::Fix,
};
use depthlab_usb::Result;
use std::{collections::HashMap, fs::File, io::Write, path::Path};
#[derive(Default)]
pub struct Journal {
    pub nav: Navigator,
    rows: HashMap<u32, String>,
    trace: Vec<String>,
}
pub fn row(f: &Fix) -> String {
    let t = f.pose.translation.vector;
    let q = f.pose.rotation.quaternion();
    format!(
        "ok,{},{},{},{},{},{},{},{},{}",
        f.support, f.rms, t.x, t.y, t.z, q.i, q.j, q.k, q.w
    )
}
impl Journal {
    pub fn record(&mut self, t: u32, n: usize, geo: bool, e: Estimate, f: Option<Fix>) {
        self.trace.push(format!(
            "{t},{n},{},{},{geo},{},{},{},{},{},{},{}",
            e.count,
            e.rms,
            e.used_gyro,
            e.prediction.is_some(),
            e.recovered,
            e.conflict,
            e.blocked,
            self.nav.assist.map().len(),
            e.visual
        ));
        self.rows
            .insert(t, f.as_ref().map_or_else(|| "lost,0,,,,,,,,".into(), row));
    }
    pub fn save_markers(&self, out: &Path) -> Result<()> {
        let mut landmarks = File::create_new(out.with_extension("landmarks.csv"))?;
        writeln!(landmarks, "id,x,y,z")?;
        for (i, p) in self.nav.assist.map().iter().enumerate() {
            writeln!(landmarks, "{i},{},{},{}", p.x, p.y, p.z)?;
        }
        Ok(())
    }
    pub fn save(&self, raw: &Path, out: &Path) -> Result<()> {
        self.save_markers(out)?;
        let mut trace = File::create_new(out.with_extension("tracking.csv"))?;
        writeln!(
            trace,
            "tick,dots,inliers,rms,geometry,gyro,prediction_only,recovered,conflict,blocked,map_size,visual"
        )?;
        for l in &self.trace {
            writeln!(trace, "{l}")?
        }
        let mut csv = File::create_new(out)?;
        for line in std::fs::read_to_string(raw)?.lines() {
            let c: Vec<_> = line.split(',').collect();
            if c[3] != "control"
                && let Ok(t) = c[1].parse::<u32>()
                && let Some(r) = self.rows.get(&t)
            {
                writeln!(csv, "{},{},{}", c[..3].join(","), r, c[13..].join(","))?;
            } else {
                writeln!(csv, "{line}")?
            }
        }
        Ok(())
    }
}
