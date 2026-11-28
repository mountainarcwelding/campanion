//! FDM workspace: open a `campanion-fff/1` job, slice it with the same code as `campanion fff`,
//! and review it layer by layer with feature colours. Export writes the same G-code the CLI
//! writes. NOT yet printed on a real printer.

use std::path::{Path, PathBuf};

use campanion_cli::ProfileStore;
use campanion_ir::PrintFeature;
use campanion_mesh::Vec3;
use campanion_view::{BuildVolume, FffLayerView, FffSceneOptions, Scene3, feature_color, feature_label, fff_layers, fff_scene};
use eframe::egui::{self, RichText};

use crate::theme;

/// The FDM job in the workspace and its last slice.
#[derive(Default)]
pub struct FdmSession {
    /// Job file.
    pub job_path: Option<PathBuf>,
    /// Layers of the last slice, for the preview.
    pub layers: Vec<FffLayerView>,
    /// G-code of the last slice.
    pub gcode: String,
    /// Report lines of the last slice.
    pub report: String,
    /// Warnings of the last slice.
    pub warnings: Vec<String>,
    /// Error of the last open or slice.
    pub error: Option<String>,
    /// Shown layer, index into `layers`.
    pub layer: usize,
    /// Show only the chosen layer.
    pub single: bool,
    /// Show travel moves on the chosen layer.
    pub travels: bool,
    /// Bed rectangle and build height from the machine profile, for the preview frame.
    pub volume: Option<BuildVolume>,
}

impl FdmSession {
    /// Whether a slice is loaded.
    pub fn sliced(&self) -> bool {
        !self.layers.is_empty()
    }

    /// Open a job (no slice yet).
    pub fn open(&mut self, path: &Path) {
        *self = FdmSession { job_path: Some(path.to_path_buf()), ..FdmSession::default() };
    }

    /// Slice the open job with `campanion fff`'s code. Errors are kept in `error`.
    pub fn slice(&mut self, store: &ProfileStore) {
        let Some(path) = self.job_path.clone() else {
            self.error = Some("open a campanion-fff/1 job first (File → Open job…)".to_string());
            return;
        };
        let result = (|| -> Result<_, String> {
            let text = std::fs::read_to_string(&path).map_err(|err| format!("{}: {err}", path.display()))?;
            let base = path.parent().map(Path::to_path_buf).unwrap_or_default();
            let job = campanion_cli::fff::parse_job(&text, &base).map_err(|err| err.to_string())?;
            let volume = campanion_cli::load_job_ref(&job.machine, store).ok().and_then(|m| volume_from_area(m.work_area));
            let output = campanion_cli::fff::run_job(&job, &base, store).map_err(|err| err.to_string())?;
            Ok((output, volume))
        })();
        match result {
            Ok((output, volume)) => {
                self.layers = fff_layers(output.document.program());
                self.gcode = output.gcode;
                self.report = output.report;
                self.warnings = output.warnings;
                self.error = None;
                self.layer = self.layers.len().saturating_sub(1);
                self.volume = volume;
            }
            Err(err) => {
                self.layers.clear();
                self.gcode.clear();
                self.report.clear();
                self.warnings.clear();
                self.error = Some(err);
            }
        }
    }

    /// Scene for the current view options.
    pub fn scene(&self) -> Scene3 {
        fff_scene(&self.layers, FffSceneOptions { upto: self.layer, single: self.single, travels: self.travels }, self.volume)
    }

    /// Move the shown layer by `delta`.
    pub fn step(&mut self, delta: isize) {
        if self.layers.is_empty() {
            return;
        }
        let last = self.layers.len() - 1;
        self.layer = self.layer.saturating_add_signed(delta).min(last);
    }
}

/// Bed rectangle and build height as a preview frame, when the profile has the work area.
pub fn volume_from_area(area: Option<campanion_cli::WorkArea>) -> Option<BuildVolume> {
    let a = area?;
    let (x0, x1, y0, y1, z1) = (a.x_min?, a.x_max?, a.y_min?, a.y_max?, a.z_max?);
    (x1 > x0 && y1 > y0 && z1 > 0.0).then(|| BuildVolume { min: Vec3::new(x0, y0, a.z_min.unwrap_or(0.0)), max: Vec3::new(x1, y1, z1) })
}

/// Legend of feature colours.
pub fn legend(ui: &mut egui::Ui) {
    for feature in PrintFeature::ALL {
        let c = feature_color(Some(feature));
        ui.horizontal(|ui| {
            let (rect, _) = ui.allocate_exact_size(egui::vec2(14.0, 10.0), egui::Sense::hover());
            ui.painter().rect_filled(rect, 2.0, egui::Color32::from_rgb(c[0], c[1], c[2]));
            ui.label(RichText::new(feature_label(feature)).size(11.0));
        });
    }
}

/// Layer controls: buttons, slider, single-layer and travel toggles.
pub fn layer_controls(ui: &mut egui::Ui, session: &mut FdmSession) {
    let count = session.layers.len();
    if ui.button("▲").on_hover_text("Up one layer").clicked() {
        session.step(1);
    }
    let caption = match session.layers.get(session.layer) {
        Some(layer) => format!("Layer {} / {count}\nZ {:.2} mm\n{:.0} mm of path", session.layer + 1, layer.z, layer.path_mm),
        None => "Layer — / —".to_string(),
    };
    ui.label(RichText::new(caption).size(12.0));
    if count > 0 {
        let mut shown = session.layer + 1;
        if ui.add(egui::Slider::new(&mut shown, 1..=count).vertical().show_value(false)).changed() {
            session.layer = shown.saturating_sub(1);
        }
    }
    if ui.button("▼").on_hover_text("Down one layer").clicked() {
        session.step(-1);
    }
    ui.checkbox(&mut session.single, "This layer only");
    ui.checkbox(&mut session.travels, "Travel moves");
    ui.label(RichText::new("Arrow keys: up / down one layer").color(theme::MUTED).size(10.0));
}

/// Report, warnings and the not-yet-printed notice.
pub fn report(ui: &mut egui::Ui, session: &FdmSession) {
    ui.label(RichText::new("NOT yet printed on a real printer: check the G-code before printing.").color(theme::OVERRIDE).size(12.0));
    if let Some(err) = &session.error {
        ui.label(RichText::new(err).color(theme::OFF_BED).size(12.0));
    }
    if !session.report.is_empty() {
        ui.label(RichText::new(&session.report).monospace().size(11.0));
    }
    for warning in &session.warnings {
        ui.label(RichText::new(format!("⚠ {warning}")).color(theme::OFF_SHEET).size(11.0));
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::expect_used)]

    use super::*;

    fn example_job() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/fff/example.fff.json")
    }

    fn store() -> ProfileStore {
        let dir = std::env::temp_dir().join("campanion-gui-fdm-test-config");
        ProfileStore::from_dir(dir)
    }

    #[test]
    fn slicing_the_example_job_fills_the_preview_and_gcode() {
        let mut session = FdmSession::default();
        session.open(&example_job());
        assert!(!session.sliced());
        session.slice(&store());
        assert_eq!(session.error, None);
        assert_eq!(session.layers.len(), 50);
        assert_eq!(session.layer, 49);
        assert!(session.gcode.contains(";LAYER 0 Z 0.2"));
        assert!(session.report.contains("checks: passed"));
        let volume = session.volume.expect("example printer has a work area");
        assert_eq!((volume.max.x, volume.max.y, volume.max.z), (220.0, 220.0, 200.0));
        assert!(!session.scene().polylines.is_empty());
    }

    #[test]
    fn layer_stepping_stays_in_range() {
        let mut session = FdmSession::default();
        session.step(3);
        assert_eq!(session.layer, 0);
        session.open(&example_job());
        session.slice(&store());
        session.step(5);
        assert_eq!(session.layer, 49);
        session.step(-100);
        assert_eq!(session.layer, 0);
        session.step(2);
        assert_eq!(session.layer, 2);
    }

    #[test]
    fn slicing_without_a_job_or_with_a_bad_job_reports_an_error() {
        let mut session = FdmSession::default();
        session.slice(&store());
        assert!(session.error.as_deref().is_some_and(|e| e.contains("open a campanion-fff/1 job")));
        let bad = std::env::temp_dir().join("campanion-gui-fdm-bad.fff.json");
        std::fs::write(&bad, r#"{"format":"campanion-fff/1"}"#).expect("write");
        session.open(&bad);
        session.slice(&store());
        assert!(session.error.is_some());
        assert!(!session.sliced() && session.gcode.is_empty());
    }

    #[test]
    fn a_work_area_without_z_max_gives_no_frame() {
        let mut area =
            campanion_cli::WorkArea { x_min: Some(0.0), x_max: Some(10.0), y_min: Some(0.0), y_max: Some(10.0), z_min: None, z_max: Some(5.0) };
        assert!(volume_from_area(Some(area)).is_some());
        area.z_max = None;
        assert!(volume_from_area(Some(area)).is_none());
        assert!(volume_from_area(None).is_none());
    }
}
