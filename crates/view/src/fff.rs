//! Layer preview for an extruder (FFF) program: extruding moves grouped by layer and coloured by
//! printed feature, for the GUI's layer slider.
//!
//! Layers come from the program's layer events. Moves before the first layer event are not
//! shown. Travel moves are kept separately so the caller can show or hide them.

use campanion_ir::{ClBlock, ClMotion, Event, PrintFeature, Program};
use campanion_mesh::Vec3;

use crate::view3d::{BuildVolume, Polyline3, Scene3};

/// One continuous extruded run of a single feature.
#[derive(Clone, Debug, PartialEq)]
pub struct FffRun {
    /// Feature of the run, when the program declared one.
    pub feature: Option<PrintFeature>,
    /// Points, millimetres.
    pub points: Vec<Vec3>,
}

/// One printed layer.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct FffLayerView {
    /// Zero-based layer index from the program.
    pub index: u32,
    /// Layer top Z, millimetres.
    pub z: f64,
    /// Extruded runs in print order.
    pub runs: Vec<FffRun>,
    /// Travel segments (non-extruding moves) in print order.
    pub travels: Vec<[Vec3; 2]>,
    /// Extruded path length, millimetres.
    pub path_mm: f64,
}

/// Colour of a feature in the preview.
pub fn feature_color(feature: Option<PrintFeature>) -> [u8; 4] {
    match feature {
        Some(PrintFeature::ExternalPerimeter) => [255, 150, 40, 255],
        Some(PrintFeature::Perimeter) => [245, 215, 90, 255],
        Some(PrintFeature::Infill) => [200, 80, 70, 255],
        Some(PrintFeature::Solid) => [175, 105, 215, 255],
        Some(PrintFeature::Top) => [235, 70, 95, 255],
        Some(PrintFeature::Bottom) => [90, 150, 240, 255],
        Some(PrintFeature::Skirt) => [90, 205, 125, 255],
        Some(PrintFeature::Brim) => [60, 185, 180, 255],
        Some(PrintFeature::Bridge) => [120, 200, 255, 255],
        Some(PrintFeature::InternalBridge) => [150, 130, 255, 255],
        Some(PrintFeature::Support) => [120, 230, 120, 255],
        Some(PrintFeature::SupportInterface) => [40, 160, 90, 255],
        Some(PrintFeature::GapFill) => [250, 250, 250, 255],
        Some(PrintFeature::WaveOverhang) => [255, 150, 30, 255],
        None => [200, 200, 200, 255],
    }
}

/// Display label of a feature.
pub fn feature_label(feature: PrintFeature) -> &'static str {
    match feature {
        PrintFeature::ExternalPerimeter => "External perimeter",
        PrintFeature::Perimeter => "Perimeter",
        PrintFeature::Infill => "Sparse infill",
        PrintFeature::Solid => "Solid infill",
        PrintFeature::Top => "Top skin",
        PrintFeature::Bottom => "Bottom skin",
        PrintFeature::Skirt => "Skirt",
        PrintFeature::Brim => "Brim",
        PrintFeature::Bridge => "Bridge",
        PrintFeature::InternalBridge => "Internal bridge",
        PrintFeature::Support => "Support",
        PrintFeature::SupportInterface => "Support interface",
        PrintFeature::GapFill => "Gap fill",
        PrintFeature::WaveOverhang => "Wave overhang",
    }
}

/// Group an extruder program's moves by layer. Returns an empty list for a program without
/// layer events.
pub fn fff_layers(program: &Program) -> Vec<FffLayerView> {
    let mut layers: Vec<FffLayerView> = Vec::new();
    let mut pos: Option<Vec3> = None;
    let mut feature: Option<PrintFeature> = None;
    let mut run: Option<FffRun> = None;
    let flush = |layers: &mut Vec<FffLayerView>, run: &mut Option<FffRun>| {
        if let (Some(r), Some(layer)) = (run.take(), layers.last_mut())
            && r.points.len() >= 2
        {
            layer.runs.push(r);
        }
    };
    for block in program.toolpaths().iter().flat_map(|p| p.blocks()) {
        match block {
            ClBlock::Event(Event::Layer { index, z }) => {
                flush(&mut layers, &mut run);
                layers.push(FffLayerView { index: *index, z: *z, ..FffLayerView::default() });
            }
            ClBlock::Event(Event::Feature { feature: f }) => {
                flush(&mut layers, &mut run);
                feature = Some(*f);
            }
            ClBlock::Motion(motion) => {
                let (to, extruding) = match motion {
                    ClMotion::Rapid { to, .. } => (to.tip(), false),
                    ClMotion::Linear { to, extrude_mm, .. } => (to.tip(), extrude_mm.is_some_and(|e| e > 0.0)),
                    ClMotion::Arc { to, .. } | ClMotion::Helix { to, .. } | ClMotion::Thread { to, .. } => (to.tip(), false),
                };
                let p = Vec3::new(to.x(), to.y(), to.z());
                let moved = pos.is_some_and(|q| q != p);
                if extruding && moved {
                    if let Some(q) = pos {
                        let r = run.get_or_insert_with(|| FffRun { feature, points: vec![q] });
                        r.points.push(p);
                        if let Some(layer) = layers.last_mut() {
                            layer.path_mm += ((p.x - q.x).powi(2) + (p.y - q.y).powi(2) + (p.z - q.z).powi(2)).sqrt();
                        }
                    }
                } else if moved {
                    flush(&mut layers, &mut run);
                    if let (Some(q), Some(layer)) = (pos, layers.last_mut()) {
                        layer.travels.push([q, p]);
                    }
                }
                pos = Some(p);
            }
            ClBlock::Event(_) => {}
        }
    }
    flush(&mut layers, &mut run);
    layers
}

/// How the layer preview is drawn.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FffSceneOptions {
    /// Index into the layer list of the top layer shown.
    pub upto: usize,
    /// Show only that layer instead of every layer up to it.
    pub single: bool,
    /// Draw travel moves of the top layer.
    pub travels: bool,
}

fn dim(color: [u8; 4]) -> [u8; 4] {
    [color[0] / 3 + 20, color[1] / 3 + 20, color[2] / 3 + 24, 255]
}

/// Scene with the chosen layers. Layers below the top one are dimmed.
pub fn fff_scene(layers: &[FffLayerView], options: FffSceneOptions, volume: Option<BuildVolume>) -> Scene3 {
    let mut polylines = Vec::new();
    let top = options.upto.min(layers.len().saturating_sub(1));
    let first = if options.single { top } else { 0 };
    for (i, layer) in layers.iter().enumerate().take(top + 1).skip(first) {
        let current = i == top;
        for run in &layer.runs {
            let base = feature_color(run.feature);
            polylines.push(Polyline3 { points: run.points.clone(), color: if current { base } else { dim(base) } });
        }
        if current && options.travels {
            for [a, b] in &layer.travels {
                polylines.push(Polyline3 { points: vec![*a, *b], color: [120, 130, 150, 255] });
            }
        }
    }
    Scene3 { meshes: Vec::new(), polylines, volume, markers: Vec::new() }
}

#[cfg(test)]
mod tests {
    use super::*;
    use campanion_ir::{ClPath, CompensationMode, Feeds, MoveRole, Pose, Vec3 as IrVec3};

    fn pose(x: f64, y: f64, z: f64) -> Option<Pose> {
        Pose::new(IrVec3::new(x, y, z).ok()?, IrVec3::new(0.0, 0.0, 1.0).ok()?).ok()
    }

    #[test]
    fn layers_and_features_are_grouped() -> Result<(), String> {
        let p = |x, y, z| pose(x, y, z).ok_or("pose");
        let line = |x, y, z, e| -> Result<ClBlock, String> {
            Ok(ClBlock::Motion(ClMotion::Linear { to: p(x, y, z)?, feed: 600.0, role: MoveRole::Cut, power: None, extrude_mm: Some(e) }))
        };
        let blocks = vec![
            ClBlock::Event(Event::Layer { index: 0, z: 0.2 }),
            ClBlock::Motion(ClMotion::Rapid { to: p(0.0, 0.0, 0.2)?, feed: None }),
            ClBlock::Event(Event::Feature { feature: PrintFeature::ExternalPerimeter }),
            line(10.0, 0.0, 0.2, 0.3)?,
            line(10.0, 10.0, 0.2, 0.3)?,
            ClBlock::Event(Event::Feature { feature: PrintFeature::Infill }),
            ClBlock::Motion(ClMotion::Rapid { to: p(1.0, 1.0, 0.2)?, feed: None }),
            line(9.0, 9.0, 0.2, 0.3)?,
            ClBlock::Event(Event::Layer { index: 1, z: 0.4 }),
            ClBlock::Motion(ClMotion::Rapid { to: p(1.0, 1.0, 0.4)?, feed: None }),
            line(9.0, 1.0, 0.4, 0.3)?,
        ];
        let feeds = Feeds::try_new(600.0, None, None, None, None).map_err(|e| e.to_string())?;
        let path = ClPath::try_new(None, None, CompensationMode::Off, feeds, None, Vec::new(), blocks).map_err(|e| e.to_string())?;
        let program = Program::try_new(None, Vec::new(), None, vec![path], Vec::new(), Vec::new(), None).map_err(|e| e.to_string())?;
        let layers = fff_layers(&program);
        assert_eq!(layers.len(), 2);
        assert_eq!(layers[0].runs.len(), 2);
        assert_eq!(layers[0].runs[0].feature, Some(PrintFeature::ExternalPerimeter));
        assert_eq!(layers[0].runs[0].points.len(), 3);
        assert!((layers[0].path_mm - (20.0 + 8.0 * 2f64.sqrt())).abs() < 1e-9);
        assert_eq!(layers[1].runs.len(), 1);
        let all = fff_scene(&layers, FffSceneOptions { upto: 1, single: false, travels: true }, None);
        assert_eq!(all.polylines.len(), 3 + layers[1].travels.len());
        let one = fff_scene(&layers, FffSceneOptions { upto: 0, single: true, travels: false }, None);
        assert_eq!(one.polylines.len(), 2);
        assert_eq!(one.polylines[0].color, feature_color(Some(PrintFeature::ExternalPerimeter)));
        Ok(())
    }
}
