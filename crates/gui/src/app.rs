//! The egui window: menus, toolbars, viewports and job session panels.
//!
//! CAMpanion is primarily command-line driven. This GUI is still in development. The Run tab can
//! stream to a Grbl-class controller; that path is not hardware-tested.

use std::path::{Path, PathBuf};
use std::sync::{Arc, mpsc};
use std::time::Duration;

use campanion_ir::{Document, PrintFeature};
use campanion_view::{BuildVolume, Playback, Projection, Scene, StrokeKind, find_system_font, projected_bounds};
use eframe::egui::{self, Align, Color32, CornerRadius, FontId, Layout, RichText, Stroke, Vec2};

use crate::edit::{self, SessionClipboard, SessionSnapshot};
use crate::fields::{self, ProcessFields};
use crate::files::{self, DialogKind, DialogResult, current_dir_display, export_stem, resolve_user_path};
use crate::machines::{self, MachinesUi};
use crate::operations::{self, RegenState};
use crate::resin_ui::{self, ResinGenerateJob, ResinSession, ResinSnapshot, SupportEditTool, SupportView};
use crate::run_stream::{self, RunConnection, STREAM_HARDWARE_NOTICE};
use crate::sample_path::{self, SamplePath, ScrubState};
use crate::session::{
    GUI_PREVIEW_NOTICE, GUI_PREVIEW_NOTICE_SHORT, JobSession, MessageKind, ToolDraft, ToolKind, TreeSelection, add_imported_part, all_part_ids,
    all_part_layers, export_destination, format_number, generate_toolpaths, import_part_file, layer_parts_label, list_posts, list_posts_for_process,
    open_job_file, operation_match_warning, parse_placement_mm, placed_scene_parts, post_session, scene_from_drawing, suggested_post_for_process,
    write_gcode, write_job,
};
use crate::setup::{self, AlignMode, ArraySpec};
use crate::simulate::{PlayIndex, blocks_export, estimate_time, play_index, session_checks};
use crate::stage_shell::{DEFAULT_STAGE_SET, StageShell};
use crate::theme;
use crate::tool_table::{self, MachineLibrary};
use crate::view3d::{self, View3d};
use crate::viewport::{self, Viewport, ViewportGuides};
use crate::{
    DEFAULT_ARC_TOL_MM, GuiState, JOG_STEPS_MM, ModeTab, OpenedDocument, ROTATE_STEPS_DEG, RunPhase, SubProcess, UserField, Workspace,
    gcode_line_count, open_path,
};
use campanion_stream::mock::MOCK_PORT_NAME;
use campanion_stream::{Bounds as FrameBounds, JobKind, frame_program};

const WINDOW_SIZE: [f32; 2] = [1600.0, 900.0];
const MAX_RECENT: usize = 8;
const MACHINE_CARD_WIDTH: f32 = 210.0;
const RIBBON_TAB_ROW: f32 = 30.0;
const RIBBON_GROUP_ROW: f32 = 58.0;
const RIBBON_HEIGHT: f32 = RIBBON_TAB_ROW + RIBBON_GROUP_ROW + 10.0;

/// Arguments accepted by the window after the binary has parsed its flags.
pub struct Launch {
    /// Optional file to open on startup.
    pub open: Option<PathBuf>,
    /// When set, capture the main views into this directory and exit.
    pub screenshot_dir: Option<PathBuf>,
    /// Optional screenshot set, for example `resin`. When omitted, a directory named `gui-shots-g4` still uses the resin set.
    pub screenshot_set: Option<String>,
}

/// Native window entry used by the `campanion-gui` binary.
///
/// The Run tab may open a user-selected serial port. Streaming is not hardware-tested.
pub fn run(launch: Launch) -> Result<(), String> {
    let title = "CAMpanion";
    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size(WINDOW_SIZE).with_min_inner_size([1100.0, 700.0]).with_title(title),
        ..Default::default()
    };
    eframe::run_native(
        "campanion-gui",
        native_options,
        Box::new(move |cc| {
            let has_font = install_font(&cc.egui_ctx);
            theme::apply(&cc.egui_ctx, true);
            let mut app = App::new(has_font);
            if let Some(path) = launch.open {
                app.open_file(&path);
                if launch.screenshot_dir.is_some() {
                    app.prepare_opened_file_for_screenshot();
                }
            }
            if let Some(dir) = launch.screenshot_dir {
                app.begin_screenshots(dir, launch.screenshot_set.as_deref());
            }
            Ok(Box::new(app))
        }),
    )
    .map_err(|err| err.to_string())
}

fn install_font(ctx: &egui::Context) -> bool {
    let Some(path) = find_system_font() else {
        eprintln!("campanion-gui: no font found; set CAMPANION_VIEW_FONT to a .ttf file");
        return false;
    };
    let bytes = match std::fs::read(&path) {
        Ok(bytes) if !bytes.is_empty() => bytes,
        Ok(_) => {
            eprintln!("campanion-gui: font {} is empty", path.display());
            return false;
        }
        Err(err) => {
            eprintln!("campanion-gui: could not read font {}: {err}", path.display());
            return false;
        }
    };
    let mut fonts = egui::FontDefinitions::empty();
    fonts.font_data.insert("sys".into(), std::sync::Arc::new(egui::FontData::from_owned(bytes)));
    fonts.families.insert(egui::FontFamily::Proportional, vec!["sys".into()]);
    fonts.families.insert(egui::FontFamily::Monospace, vec!["sys".into()]);
    ctx.set_fonts(fonts);
    true
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum SetupField {
    Footprint,
    BuildArea,
    Post,
    Firmware,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum FileDialogKind {
    Open,
    Import,
    SaveJob,
    ExportGcode,
    ParamsFrom,
    ExportPm7m,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum LayoutTool {
    Array,
    Arrange,
    Rotate,
}

struct App {
    state: GuiState,
    session: JobSession,
    document: Option<Document>,
    scene: Option<Scene>,
    viewport: Option<Viewport>,
    _has_font: bool,
    file_dialog: Option<FileDialogKind>,
    path_text: String,
    about: bool,
    preferences: bool,
    machines: Option<MachinesUi>,
    screenshot: Option<ScreenshotJob>,
    profile_store: campanion_cli::ProfileStore,
    clipboard: Option<SessionClipboard>,
    undo: Vec<SessionSnapshot>,
    layout_tool: Option<LayoutTool>,
    job_section_open: bool,
    parts_tree_open: bool,
    g1_demo_built: bool,
    machine_menu_open: bool,
    regen: RegenState,
    material_save_name: String,
    reveal_sheet_fields: bool,
    reveal_material_fields: bool,
    operations_tree_open: bool,
    play_index: Option<PlayIndex>,
    preview_speed_mult: f32,
    run_conn: Option<RunConnection>,
    resin: ResinSession,
    resin_undo: Vec<ResinSnapshot>,
    resin_view3d: View3d,
    fdm: crate::fdm_ui::FdmSession,
    prusalink: crate::prusalink_ui::PrusaLinkPanel,
    fdm_view3d: View3d,
    resin_generate: ResinGenerateJob,
    orient_drag: Option<OrientDrag>,
    /// True between the start and end of a paint drag, so one stroke is one undo step.
    resin_paint_stroke: bool,
    /// Placeholder stage shell. Independent of the existing workspace tabs.
    stages: StageShell,
    /// Per-machine tool tables and setup. Not written to disk.
    library: MachineLibrary,
    /// Sample-path scrub. Stage changes do not write this.
    scrub: ScrubState,
    /// Display-only path for the history rail.
    sample_path: SamplePath,
    /// Left-menu fraction of the central split. `0.5` is an even split.
    split_fraction: f32,
    /// Short notice from a placeholder action.
    scaffold_notice: String,
    /// Machine setup dialog.
    machine_setup_open: bool,
    /// Reset confirmation for the current machine's tool table.
    tool_reset_confirm: bool,
    /// Tool editor is open for this tool number.
    editing_tool: Option<u32>,
    /// Type change waiting for confirmation.
    pending_kind: Option<crate::tool_editor::ToolKind>,
    /// Saved-preset browser.
    preset_browser: bool,
    /// Renumber confirmation.
    renumber_confirm: bool,
    /// Import text and whether a name clash is waiting.
    import_text: String,
    import_open: bool,
    import_clash: bool,
    /// Job, Setup, Operations, and Simulate, plus the old tab row. Off by default. Export and Run
    /// on the stage row still call those tabs' command groups and panels. The drawing code stays
    /// so the hidden row can come back later.
    show_legacy_stage_tabs: bool,
    /// Ops list, blocks, and plan hand-off. Not written into G-code here.
    ops_job: crate::ops_model::OpsJob,
    /// Gap for Nest. Blank refuses the nest.
    nest_gap: String,
}

#[derive(Clone, Copy)]
struct OrientDrag {
    start_x: f64,
    start_y: f64,
    origin_x: f64,
    origin_y: f64,
}

/// Saved tip presets, next to the machine profiles.
const RESIN_PRESETS_FILE: &str = "resin-tip-presets.json";

struct ScreenshotJob {
    dir: PathBuf,
    plan: Vec<(Workspace, ModeTab, String)>,
    index: usize,
    frames_waited: u32,
    awaiting: bool,
    receiver: mpsc::Receiver<Arc<egui::ColorImage>>,
    sender: mpsc::Sender<Arc<egui::ColorImage>>,
    written: Vec<PathBuf>,
    error: Option<String>,
    finished: bool,
}

impl App {
    fn new(has_font: bool) -> Self {
        let mut app = Self {
            state: GuiState::new(),
            session: JobSession::new(),
            document: None,
            scene: None,
            viewport: None,
            _has_font: has_font,
            file_dialog: None,
            path_text: String::new(),
            about: false,
            preferences: false,
            machines: None,
            screenshot: None,
            clipboard: None,
            undo: Vec::new(),
            profile_store: campanion_cli::ProfileStore::from_env().unwrap_or_else(|_| campanion_cli::ProfileStore::from_dir(PathBuf::from("."))),
            layout_tool: None,
            job_section_open: false,
            parts_tree_open: true,
            g1_demo_built: false,
            machine_menu_open: false,
            regen: RegenState::default(),
            material_save_name: String::new(),
            reveal_sheet_fields: false,
            reveal_material_fields: false,
            operations_tree_open: true,
            play_index: None,
            preview_speed_mult: 1.0,
            run_conn: None,
            resin: ResinSession::default(),
            resin_undo: Vec::new(),
            resin_view3d: View3d::default(),
            fdm: crate::fdm_ui::FdmSession::default(),
            prusalink: crate::prusalink_ui::PrusaLinkPanel::default(),
            fdm_view3d: View3d::default(),
            resin_generate: ResinGenerateJob::default(),
            orient_drag: None,
            resin_paint_stroke: false,
            stages: StageShell::from_set(&DEFAULT_STAGE_SET),
            library: MachineLibrary::new(),
            scrub: ScrubState::default(),
            sample_path: SamplePath::demo_twenty(),
            split_fraction: 0.5,
            scaffold_notice: String::new(),
            machine_setup_open: false,
            tool_reset_confirm: false,
            editing_tool: None,
            pending_kind: None,
            preset_browser: false,
            renumber_confirm: false,
            import_text: String::new(),
            import_open: false,
            import_clash: false,
            show_legacy_stage_tabs: false,
            ops_job: crate::ops_model::OpsJob::default(),
            nest_gap: String::new(),
        };
        app.prusalink.refresh(&app.profile_store);
        let presets_path = app.profile_store.root().join(RESIN_PRESETS_FILE);
        app.resin.load_presets(presets_path);
        app
    }

    fn open_file(&mut self, path: &Path) {
        let ext = path.extension().and_then(|ext| ext.to_str()).unwrap_or("");
        if is_part_ext(ext) {
            self.import_part(path);
            return;
        }
        if ext.eq_ignore_ascii_case("json") && std::fs::read_to_string(path).is_ok_and(|text| campanion_cli::fff::is_fff_job(&text)) {
            self.open_fff_job(path);
            return;
        }
        if path_looks_like_job(path) {
            self.open_job(path);
            return;
        }
        match open_path(path) {
            Ok(OpenedDocument::Ir { path, scene, gcode }) => {
                self.session = JobSession::new();
                self.document = None;
                self.state.gcode = gcode.unwrap_or_default();
                self.state.has_scene = true;
                self.state.pending_job = None;
                self.state.run_lines = gcode_line_count(&self.state.gcode);
                if self.state.export_name.is_empty()
                    && let Some(stem) = path.file_stem().and_then(|stem| stem.to_str())
                {
                    self.state.export_name = stem.to_string();
                }
                self.viewport = Some(Viewport::new(&scene));
                self.scene = Some(*scene);
                self.state.remember_open(path.clone());
                self.state.status = format!("Opened {}", path.display());
                if matches!(self.state.workspace, Workspace::Resin | Workspace::Fdm) {
                    self.state.set_workspace(Workspace::ThermalJet);
                }
                if self.state.workspace.has_tab(ModeTab::Operations) {
                    let _ = self.state.set_tab(ModeTab::Operations);
                }
            }
            Ok(OpenedDocument::Job { path, .. }) => {
                self.open_job(&path);
            }
            Ok(OpenedDocument::Gcode { path, text }) => {
                self.state.gcode = text;
                self.state.run_lines = gcode_line_count(&self.state.gcode);
                self.state.pending_job = None;
                self.state.remember_open(path.clone());
                self.state.status = format!("Opened G-code {}", path.display());
                if self.state.workspace.has_tab(ModeTab::Export) {
                    self.focus_export_stage();
                }
            }
            Err(err) => {
                self.state.status = err.to_string();
            }
        }
        self.file_dialog = None;
    }

    fn open_job(&mut self, path: &Path) {
        match open_job_file(path) {
            Ok((session, imported)) => {
                self.apply_session(
                    session,
                    imported.as_ref().and_then(|part| part.drawing.as_ref()).map(|drawing| scene_from_drawing(drawing, DEFAULT_ARC_TOL_MM)),
                );
                if let Some(stem) = export_stem(path)
                    && self.state.export_name.is_empty()
                {
                    self.state.export_name = stem.to_string();
                }
                self.state.pending_job = Some(path.display().to_string());
                self.state.remember_open(path.to_path_buf());
                self.state.status = format!("Opened job {}", path.display());
                if matches!(self.state.workspace, Workspace::Resin | Workspace::Fdm) {
                    self.state.set_workspace(Workspace::ThermalJet);
                }
                if self.state.workspace.has_tab(ModeTab::Operations) {
                    let _ = self.state.set_tab(ModeTab::Operations);
                }
            }
            Err(err) => {
                self.state.status = err;
            }
        }
        self.file_dialog = None;
    }

    fn import_part(&mut self, path: &Path) {
        if self.state.workspace == Workspace::Resin {
            self.load_resin_part(path);
            self.file_dialog = None;
            return;
        }
        match import_part_file(path) {
            Ok(part) => {
                self.push_undo();
                add_imported_part(&mut self.session, &part);
                let display = path.display().to_string();
                self.document = None;
                self.state.gcode.clear();
                self.refresh_placed_scene();
                self.state.remember_open(path.to_path_buf());
                if self.state.export_name.is_empty()
                    && let Some(stem) = export_stem(path)
                {
                    self.state.export_name = stem.to_string();
                }
                self.state.status = format!("Imported {display}");
                if matches!(self.state.workspace, Workspace::Resin | Workspace::Fdm) {
                    self.state.set_workspace(Workspace::ThermalJet);
                }
                if self.state.workspace.has_tab(ModeTab::Setup) {
                    let _ = self.state.set_tab(ModeTab::Setup);
                }
                self.merge_session_messages();
            }
            Err(err) => {
                self.state.status = err;
            }
        }
        self.file_dialog = None;
    }

    fn apply_session(&mut self, session: JobSession, geometry: Option<Scene>) {
        self.session = session;
        self.document = None;
        self.state.gcode.clear();
        self.state.run_lines = 0;
        self.viewport = None;
        self.scene = geometry;
        self.state.has_scene = self.scene.is_some();
        self.refresh_placed_scene();
        if self.scene.is_none() {
            self.viewport = None;
            self.state.has_scene = false;
        }
        self.merge_session_messages();
        if !self.session.machine_profile.is_empty() || !self.session.machine_path.is_empty() {
            self.apply_machine_selection();
        }
    }

    fn merge_session_messages(&mut self) {
        if let Some(message) = self.session.messages.first() {
            self.state.status = message.text.clone();
        }
    }

    fn push_undo(&mut self) {
        const LIMIT: usize = 32;
        self.undo.push(SessionSnapshot { session: self.session.clone() });
        if self.undo.len() > LIMIT {
            self.undo.remove(0);
        }
    }

    fn undo_last(&mut self) {
        let Some(snapshot) = self.undo.pop() else {
            self.state.status = "Nothing to undo".to_string();
            return;
        };
        self.session = snapshot.session;
        self.refresh_placed_scene();
        self.state.status = "Undo".to_string();
    }

    fn show_planned_scene(&mut self, mut scene: Scene) {
        scene.bounds = expand_bounds(scene.bounds, self.bed_bounds());
        if let Ok(Some(sheet)) = setup::sheet_bounds(&self.session) {
            scene.bounds = expand_bounds(scene.bounds, Some(sheet));
        }
        self.viewport = Some(Viewport::new(&scene));
        self.scene = Some(scene);
        self.state.has_scene = true;
    }

    fn refresh_placed_scene(&mut self) {
        match placed_scene_parts(&self.session, DEFAULT_ARC_TOL_MM) {
            Ok(Some(mut scene)) => {
                scene.bounds = expand_bounds(scene.bounds, self.bed_bounds());
                if let Ok(Some(sheet)) = setup::sheet_bounds(&self.session) {
                    scene.bounds = expand_bounds(scene.bounds, Some(sheet));
                }
                self.assign_scene(scene);
                self.note_off_bed_parts();
            }
            Ok(None) => self.show_bed_scene(),
            Err(err) => {
                self.state.status = err;
                self.show_bed_scene();
            }
        }
    }

    fn show_bed_scene(&mut self) {
        let Some(bed) = self.bed_bounds() else {
            return;
        };
        let mut scene = empty_scene_with_bounds(bed);
        if let Ok(Some(sheet)) = setup::sheet_bounds(&self.session) {
            scene.bounds = expand_bounds(scene.bounds, Some(sheet));
        }
        self.assign_scene(scene);
        self.note_off_bed_parts();
    }

    fn assign_scene(&mut self, scene: Scene) {
        if let Some(viewport) = self.viewport.as_mut() {
            viewport.fitted = false;
            viewport.user_adjusted = false;
            viewport.last_size = None;
            viewport.playback = Playback::new(scene.total_length);
        } else {
            self.viewport = Some(Viewport::new(&scene));
        }
        self.scene = Some(scene);
        self.state.has_scene = true;
    }

    fn bed_bounds(&self) -> Option<[f64; 4]> {
        match machines::session_profile(&self.profile_store, &self.session) {
            Ok(Some((profile, _))) => {
                if let Some(bed) = profile.bed {
                    return Some([0.0, 0.0, bed.x, bed.y]);
                }
                if let Some(area) = profile.work_area {
                    let x0 = area.x_min.unwrap_or(0.0);
                    let y0 = area.y_min.unwrap_or(0.0);
                    let x1 = area.x_max?;
                    let y1 = area.y_max?;
                    return Some([x0, y0, x1, y1]);
                }
                None
            }
            _ => None,
        }
    }

    fn viewport_guides(&self) -> ViewportGuides {
        ViewportGuides { bed: self.bed_bounds(), sheet: setup::sheet_bounds(&self.session).ok().flatten(), stale: self.regen.stale }
    }

    fn note_off_bed_parts(&mut self) {
        self.session.messages.retain(|message| !message.text.contains("is off the bed") && !message.text.contains("is off the sheet"));
        let bed = self.bed_bounds();
        let sheet = setup::sheet_bounds(&self.session).ok().flatten();
        for part in &self.session.parts {
            let Some(drawing) = part.drawing.as_ref() else { continue };
            for instance in &part.instances {
                let Ok(Some(bounds)) = setup::placed_bounds(drawing, instance) else { continue };
                if let Some(bed) = bed
                    && !setup::inside_limits(bounds, [Some(bed[0]), Some(bed[1]), Some(bed[2]), Some(bed[3])])
                {
                    self.session.messages.push(crate::session::warning(format!("part `{}` instance `{}` is off the bed", part.id, instance.id)));
                } else if let Some(sheet) = sheet
                    && !setup::inside_limits(bounds, [Some(sheet[0]), Some(sheet[1]), Some(sheet[2]), Some(sheet[3])])
                {
                    self.session.messages.push(crate::session::warning(format!("part `{}` instance `{}` is off the sheet", part.id, instance.id)));
                }
            }
        }
    }

    fn apply_part_delta(&mut self, delta: [f64; 2]) {
        match parse_placement_mm(&self.session) {
            Ok((x, y, rotate)) => {
                self.session.placement_x = format_number(x + delta[0]);
                self.session.placement_y = format_number(y + delta[1]);
                let _ = rotate;
                self.session.commit_placement();
                self.session.dirty = true;
                self.document = None;
                self.state.gcode.clear();
                self.refresh_placed_scene();
            }
            Err(err) => self.state.status = err,
        }
    }

    fn process_fields(&self) -> ProcessFields {
        fields::fields_for(self.state.process, self.state.workspace)
    }

    fn request_open(&mut self) {
        self.launch_dialog(DialogKind::Open, None);
    }

    fn request_import(&mut self) {
        self.launch_dialog(DialogKind::Import, None);
    }

    fn request_save_as(&mut self) {
        let name = self.session.job_path.as_ref().and_then(|path| path.file_name().and_then(|name| name.to_str())).unwrap_or("job.json").to_string();
        self.launch_dialog(DialogKind::SaveJob, Some(&name));
    }

    fn request_export(&mut self) {
        self.focus_export_stage();
        if self.state.workspace == Workspace::Resin {
            self.request_resin_export();
            return;
        }
        let suggested = if self.state.export_name.is_empty() { "output.ngc".to_string() } else { self.state.export_name.clone() };
        self.launch_dialog(DialogKind::ExportGcode, Some(&suggested));
    }

    fn launch_dialog(&mut self, kind: DialogKind, suggested: Option<&str>) {
        let start = self.dialog_start_dir();
        match files::pick_path(kind, start.as_deref(), suggested) {
            DialogResult::Picked(path) => self.apply_dialog_path(kind, &path),
            DialogResult::Cancelled => {}
            DialogResult::Unavailable => {
                self.file_dialog = Some(match kind {
                    DialogKind::Open => FileDialogKind::Open,
                    DialogKind::Import => FileDialogKind::Import,
                    DialogKind::SaveJob => FileDialogKind::SaveJob,
                    DialogKind::ExportGcode => FileDialogKind::ExportGcode,
                    DialogKind::ParamsFrom => FileDialogKind::ParamsFrom,
                    DialogKind::ExportPm7m => FileDialogKind::ExportPm7m,
                });
                self.path_text = suggested.unwrap_or("").to_string();
                self.state.status = "No system file chooser was available; type a path.".to_string();
            }
        }
    }

    fn dialog_start_dir(&self) -> Option<PathBuf> {
        if let Some(path) = self.session.job_path.as_ref().and_then(|path| path.parent()) {
            return Some(path.to_path_buf());
        }
        std::env::current_dir().ok()
    }

    fn apply_dialog_path(&mut self, kind: DialogKind, path: &Path) {
        match kind {
            DialogKind::Open => self.open_file(path),
            DialogKind::Import => self.import_part(path),
            DialogKind::SaveJob => self.save_job_to(path),
            DialogKind::ExportGcode => self.export_gcode_to(path),
            DialogKind::ParamsFrom => self.load_resin_params(path),
            DialogKind::ExportPm7m => self.export_resin_pm7m_to(path),
        }
    }

    fn confirm_typed_path(&mut self, kind: FileDialogKind) {
        let cwd = std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."));
        let home = std::env::var_os("HOME").map(PathBuf::from);
        match resolve_user_path(&self.path_text, &cwd, home.as_deref()) {
            Ok(path) => {
                let mapped = match kind {
                    FileDialogKind::Open => DialogKind::Open,
                    FileDialogKind::Import => DialogKind::Import,
                    FileDialogKind::SaveJob => DialogKind::SaveJob,
                    FileDialogKind::ExportGcode => DialogKind::ExportGcode,
                    FileDialogKind::ParamsFrom => DialogKind::ParamsFrom,
                    FileDialogKind::ExportPm7m => DialogKind::ExportPm7m,
                };
                self.file_dialog = None;
                self.apply_dialog_path(mapped, &path);
            }
            Err(err) => self.state.status = err,
        }
    }

    fn prepare_opened_file_for_screenshot(&mut self) {
        if self.session.operations.is_empty() && self.session.source_drawing.is_none() {
            return;
        }
        if self.session.post_id.is_empty() {
            if let Some(process) = self.state.process
                && let Some(id) = suggested_post_for_process(process.label())
            {
                self.session.post_id = id.to_string();
            } else if self.session.tools.iter().any(|tool| tool.kind == ToolKind::Kerf) {
                self.session.post_id = "grbl_laser".to_string();
                self.state.set_workspace(Workspace::ThermalJet);
                let _ = self.state.set_process(SubProcess::Laser);
            }
        }
        self.generate_and_post();
    }

    fn show_viewport(&mut self, ui: &mut egui::Ui, caption: &str) {
        ui.label(RichText::new(caption).color(theme::MUTED).size(11.0));
        self.show_viewport_area(ui);
    }

    fn show_viewport_area(&mut self, ui: &mut egui::Ui) {
        let allow_drag =
            (self.session.source_drawing.is_some() || self.session.parts.iter().any(|part| part.drawing.is_some())) && self.document.is_none();
        let guides = self.viewport_guides();
        let run_tab = self.state.tab == ModeTab::Run;
        let live_head = if run_tab && self.state.connected { Some(self.state.work_pos) } else { None };
        let reset_idle_playhead = run_tab && self.state.run == RunPhase::Idle && self.state.run_line == 0;
        if let Some(viewport) = self.viewport.as_mut() {
            let want_content =
                self.document.is_some() && matches!(self.state.tab, ModeTab::Operations | ModeTab::Simulate | ModeTab::Export | ModeTab::Run);
            if viewport.fit_content != want_content {
                viewport.fit_content = want_content;
                if !viewport.user_adjusted {
                    viewport.fitted = false;
                }
            }
            viewport.show_planned_path = run_tab;
            viewport.live_head = live_head;
            if reset_idle_playhead {
                viewport.playback.playing = false;
                viewport.playback.position = 0.0;
            }
            let output = viewport::show_with(ui, viewport, self.scene.as_ref(), allow_drag, Some(&guides));
            if let Some(delta) = output.part_delta {
                self.apply_part_delta(delta);
            }
        } else {
            sample_path::paint_viewport(ui, &self.sample_path, self.scrub.position_mm, GUI_PREVIEW_NOTICE_SHORT);
        }
    }

    fn copy_selection(&mut self) {
        match edit::copy_selection(&self.session) {
            Ok(clip) => {
                self.clipboard = Some(clip);
                self.state.status = "Copied".to_string();
            }
            Err(err) => self.state.status = err,
        }
    }

    fn paste_selection(&mut self) {
        let Some(clip) = self.clipboard.clone() else {
            self.state.status = "The clipboard is empty".to_string();
            return;
        };
        self.push_undo();
        match edit::paste_clipboard(&mut self.session, &clip) {
            Ok(status) => self.state.status = status,
            Err(err) => {
                self.undo.pop();
                self.state.status = err;
            }
        }
    }

    fn duplicate_selection(&mut self) {
        self.push_undo();
        match edit::duplicate_selection(&mut self.session) {
            Ok(status) => self.state.status = status,
            Err(err) => {
                self.undo.pop();
                self.state.status = err;
            }
        }
    }

    fn delete_selection(&mut self) {
        self.push_undo();
        match edit::delete_selection(&mut self.session) {
            Ok(status) => {
                self.state.status = status;
                self.document = None;
                self.state.gcode.clear();
                if self.session.source_drawing.is_none() {
                    self.viewport = None;
                    self.scene = None;
                    self.state.has_scene = false;
                }
            }
            Err(err) => {
                self.undo.pop();
                self.state.status = err;
            }
        }
    }

    fn show_messages(&self, ui: &mut egui::Ui) {
        if self.session.messages.is_empty() {
            return;
        }
        ui.separator();
        ui.label(RichText::new("Messages").strong().size(13.0));
        for message in &self.session.messages {
            let (color, prefix) = match message.kind {
                MessageKind::Error => (theme::STOP, "Error"),
                MessageKind::Warning => (theme::OVERRIDE, "Warning"),
                MessageKind::Note => (theme::MUTED, "Note"),
            };
            ui.label(RichText::new(format!("{prefix}: {}", message.text)).color(color).size(12.0));
        }
    }

    fn tick_regen(&mut self, ctx: &egui::Context) {
        if self.screenshot.is_some() {
            return;
        }
        if let Some((result, _current)) = self.regen.tick(&self.session, &self.profile_store) {
            match result {
                Ok(planned) => {
                    self.session.messages = planned.messages;
                    self.document = Some(planned.document);
                    self.show_planned_scene(planned.scene);
                    let n = self.scene.as_ref().map(|scene| scene.names.len()).unwrap_or(0);
                    self.state.pending_job = self.session.job_path.as_ref().map(|path| path.display().to_string());
                    if self.session.messages.is_empty() {
                        self.state.status = format!("Generated {n} toolpath(s)");
                    } else {
                        self.merge_session_messages();
                    }
                    self.refresh_gcode_preview();
                }
                Err(err) if err.contains("cancelled") => {}
                Err(err) => {
                    self.state.status = err;
                }
            }
        }
        if self.regen.needs_repaint() {
            ctx.request_repaint_after(Duration::from_millis(50));
        }
    }

    fn generate_paths(&mut self) -> bool {
        match campanion_cli::with_store(&self.profile_store, || generate_toolpaths(&self.session)) {
            Ok(planned) => {
                self.regen.stale = false;
                self.session.messages = planned.messages;
                self.document = Some(planned.document);
                self.show_planned_scene(planned.scene);
                let n = self.scene.as_ref().map(|scene| scene.names.len()).unwrap_or(0);
                self.state.pending_job = self.session.job_path.as_ref().map(|path| path.display().to_string());
                if self.session.messages.is_empty() {
                    self.state.status = format!("Generated {n} toolpath(s)");
                } else {
                    self.merge_session_messages();
                }
                self.refresh_gcode_preview();
                true
            }
            Err(err) => {
                self.session.messages = vec![crate::session::SessionMessage { kind: MessageKind::Error, text: err.clone() }];
                self.state.gcode.clear();
                self.play_index = None;
                self.state.status = err;
                false
            }
        }
    }

    fn generate_and_post(&mut self) {
        if self.generate_paths() {
            self.preview_gcode();
        }
    }

    fn preview_gcode(&mut self) {
        if self.session.post_id.trim().is_empty()
            && let Some(process) = self.state.process
            && let Some(id) = suggested_post_for_process(process.label())
        {
            self.session.post_id = id.to_string();
        }
        let Some(document) = self.document.as_ref() else {
            self.state.status = "Generate toolpaths before previewing G-code".to_string();
            return;
        };
        match campanion_cli::with_store(&self.profile_store, || post_session(&self.session, document)) {
            Ok((text, messages)) => {
                self.state.gcode = text;
                self.state.run_lines = gcode_line_count(&self.state.gcode);
                self.session.messages.extend(messages);
                if let Some(message) = self.session.messages.last() {
                    if self.session.messages.iter().any(|item| item.kind != MessageKind::Note) {
                        self.state.status = message.text.clone();
                    } else {
                        self.state.status = "G-code preview updated".to_string();
                    }
                } else {
                    self.state.status = "G-code preview updated".to_string();
                }
                self.rebuild_play_index();
            }
            Err(err) => {
                self.play_index = None;
                self.state.status = err;
            }
        }
    }

    fn save_job_to(&mut self, path: &Path) {
        match write_job(path, &self.session) {
            Ok(()) => {
                self.session.job_path = Some(path.to_path_buf());
                self.session.dirty = false;
                self.state.remember_open(path.to_path_buf());
                if self.document.is_some() {
                    self.generate_and_post();
                }
                self.state.status = format!("Saved {}", path.display());
            }
            Err(err) => {
                self.state.status = err;
            }
        }
        self.file_dialog = None;
    }

    fn save_job(&mut self) {
        if let Some(path) = self.session.job_path.clone() {
            self.save_job_to(&path);
        } else {
            self.file_dialog = Some(FileDialogKind::SaveJob);
            self.path_text.clear();
        }
    }

    fn export_gcode_to(&mut self, path: &Path) {
        let checks = session_checks(&self.session, self.document.as_ref(), Some(&self.profile_store), self.current_process_id());
        if blocks_export(&checks) {
            if let Some(item) = checks.iter().find(|item| item.blocks_export()) {
                self.state.status = format!("Export blocked: {}", item.message);
            }
            self.file_dialog = None;
            return;
        }
        if self.state.gcode.is_empty() {
            self.preview_gcode();
        }
        if self.state.gcode.is_empty() {
            return;
        }
        match write_gcode(path, &self.state.gcode) {
            Ok(()) => {
                self.state.status = format!("Wrote {}", path.display());
            }
            Err(err) => {
                self.state.status = err;
            }
        }
        self.file_dialog = None;
    }

    fn export_gcode(&mut self) {
        match export_destination(&self.state.export_path, &self.state.export_name, &self.state.export_format) {
            Ok(path) => self.export_gcode_to(&path),
            Err(err) => {
                self.path_text = self.state.export_path.clone();
                self.state.status = err;
                self.file_dialog = Some(FileDialogKind::ExportGcode);
            }
        }
    }

    fn apply_document_new(&mut self) {
        self.session = JobSession::new();
        self.document = None;
        self.scene = None;
        self.viewport = None;
        self.play_index = None;
        self.state.new_job();
    }

    fn mark_dirty(&mut self) {
        self.session.dirty = true;
        self.schedule_regen();
    }

    fn schedule_regen(&mut self) {
        self.regen.note_edit(self.document.is_some());
    }

    #[allow(dead_code)]
    fn open_sample_for_screenshot(&mut self) {
        for candidate in screenshot_job_candidates() {
            if candidate.is_file() {
                self.open_job(&candidate);
                if self.session.post_id.is_empty() {
                    self.session.post_id = "grbl_laser".to_string();
                }
                self.state.set_workspace(Workspace::ThermalJet);
                let _ = self.state.set_process(SubProcess::Laser);
                self.generate_and_post();
                return;
            }
        }
        for candidate in screenshot_ir_candidates() {
            if candidate.is_file() {
                self.open_file(&candidate);
                return;
            }
        }
    }

    fn begin_screenshots(&mut self, dir: PathBuf, set: Option<&str>) {
        let (sender, receiver) = mpsc::channel();
        let dir_name = dir.file_name().and_then(|name| name.to_str());
        let resin_set = set == Some("resin") || dir_name == Some("gui-shots-g4") || dir_name == Some("gui-shots-g4b");
        let three_d_set = set == Some("3d") || dir_name == Some("gui-shots-3d");
        let fix281_set = set == Some("fix281") || dir_name == Some("gui-shots-fix281");
        let fix282_set = set == Some("fix282") || dir_name == Some("gui-shots-fix282");
        let p1_set = set == Some("p1") || dir_name == Some("gui-shots-p1");
        let heads_set = set == Some("heads") || dir_name == Some("gui-shots-heads");
        let l2_set = set == Some("l2") || dir_name == Some("gui-shots-l2");
        let fdm_set = set == Some("fdm") || dir_name == Some("gui-shots-fdm");
        let fdm_wave_set = set == Some("fdm-wave") || dir_name == Some("gui-shots-fdm-wave");
        // examples/fff/example_wave.fff.json: a ledge with a straight edge, the post's corner,
        // a notch and a hole in the overhang, filled with wave fronts.
        let wave_shots = || {
            vec![
                (Workspace::Fdm, ModeTab::Slice, "fdm-wave-layer-top.png".to_string()),
                (Workspace::Fdm, ModeTab::Slice, "fdm-wave-layer-travels-top.png".to_string()),
                (Workspace::Fdm, ModeTab::Slice, "fdm-wave-layer-hole-zoom.png".to_string()),
                (Workspace::Fdm, ModeTab::Slice, "fdm-wave-layer-corner-zoom.png".to_string()),
                (Workspace::Fdm, ModeTab::Slice, "fdm-wave-layer-iso.png".to_string()),
                (Workspace::Fdm, ModeTab::Slice, "fdm-wave-layer-above-top.png".to_string()),
                (Workspace::Fdm, ModeTab::Slice, "fdm-wave-all-layers.png".to_string()),
            ]
        };
        let plan = if fdm_wave_set {
            wave_shots()
        } else if fdm_set {
            // The example FFF job (example values for tests only), sliced with `campanion fff`'s code.
            vec![
                (Workspace::Fdm, ModeTab::Slice, "fdm-slice-all-layers.png".to_string()),
                (Workspace::Fdm, ModeTab::Slice, "fdm-slice-layer-25-infill.png".to_string()),
                (Workspace::Fdm, ModeTab::Slice, "fdm-slice-first-layer-top.png".to_string()),
                (Workspace::Fdm, ModeTab::Slice, "fdm-slice-top-skin.png".to_string()),
                (Workspace::Fdm, ModeTab::Export, "fdm-export-gcode.png".to_string()),
                (Workspace::Fdm, ModeTab::Export, "fdm-export-prusalink-settings.png".to_string()),
                // examples/fff/example_gyroid.fff.json: gyroid infill, monotonic tops, nearest seam.
                (Workspace::Fdm, ModeTab::Slice, "fdm-slice-gyroid-layer-25-infill.png".to_string()),
                (Workspace::Fdm, ModeTab::Slice, "fdm-slice-gyroid-monotonic-top-skin.png".to_string()),
                // examples/fff/example.fff.json, one mid layer from the top with travels: routed inside.
                (Workspace::Fdm, ModeTab::Slice, "fdm-slice-travel-routing-layer-25.png".to_string()),
                // examples/fff/example_bridge.fff.json: two pillars under a deck, wipe and bridges.
                (Workspace::Fdm, ModeTab::Slice, "fdm-slice-bridge-all-layers.png".to_string()),
                (Workspace::Fdm, ModeTab::Slice, "fdm-slice-bridge-layer.png".to_string()),
                (Workspace::Fdm, ModeTab::Slice, "fdm-slice-internal-bridge-layer.png".to_string()),
                // examples/fff/example_support.fff.json: a post under an overhanging slab, with
                // supports and interface, a thin fin with gap fill, infill anchors.
                (Workspace::Fdm, ModeTab::Slice, "fdm-slice-support-all-layers.png".to_string()),
                (Workspace::Fdm, ModeTab::Slice, "fdm-slice-support-interface-iso.png".to_string()),
                (Workspace::Fdm, ModeTab::Slice, "fdm-slice-support-gap-fill-anchors-layer.png".to_string()),
            ]
            .into_iter()
            .chain(wave_shots())
            .collect()
        } else if l2_set {
            // The opened FILE as posted: Export (generic-output warning on a job without a
            // machine profile) and Simulate (head-change marks on the timeline).
            vec![
                (Workspace::ThermalJet, ModeTab::Export, "l2-export.png".to_string()),
                (Workspace::ThermalJet, ModeTab::Simulate, "l2-simulate.png".to_string()),
            ]
        } else if heads_set {
            vec![
                (Workspace::ThermalJet, ModeTab::Setup, "heads-plasma-laser-plasma.png".to_string()),
                (Workspace::ThermalJet, ModeTab::Setup, "heads-plasma-laser-laser.png".to_string()),
                (Workspace::ThermalJet, ModeTab::Setup, "heads-refused-crib-on-plasma.png".to_string()),
            ]
        } else if p1_set {
            vec![
                (Workspace::Resin, ModeTab::Supports, "resin-p1-paint.png".to_string()),
                (Workspace::Resin, ModeTab::Supports, "resin-p1-bracing.png".to_string()),
                (Workspace::Resin, ModeTab::Supports, "resin-p1-presets.png".to_string()),
                (Workspace::Resin, ModeTab::Slice, "resin-p1-slice-islands.png".to_string()),
            ]
        } else if fix282_set {
            vec![
                (Workspace::Resin, ModeTab::Supports, "resin-fix282-progress.png".to_string()),
                (Workspace::Resin, ModeTab::Supports, "resin-fix282-supports.png".to_string()),
            ]
        } else if fix281_set {
            vec![
                (Workspace::Resin, ModeTab::Orient, "resin-fix281-offcenter.png".to_string()),
                (Workspace::Resin, ModeTab::Orient, "resin-fix281-centered.png".to_string()),
                (Workspace::Resin, ModeTab::Supports, "resin-fix281-generate.png".to_string()),
            ]
        } else if three_d_set {
            vec![
                (Workspace::Resin, ModeTab::Supports, "resin-3d-orbit.png".to_string()),
                (Workspace::Resin, ModeTab::Supports, "resin-3d-edit.png".to_string()),
                (Workspace::Resin, ModeTab::Supports, "resin-3d-bed.png".to_string()),
            ]
        } else if resin_set {
            vec![
                (Workspace::Resin, ModeTab::Orient, "resin-flow-orient.png".to_string()),
                (Workspace::Resin, ModeTab::Supports, "resin-supports-islands.png".to_string()),
                (Workspace::Resin, ModeTab::Supports, "resin-supports-side.png".to_string()),
                (Workspace::Resin, ModeTab::Supports, "resin-supports-edit.png".to_string()),
                (Workspace::Resin, ModeTab::Supports, "resin-supports-calibration-missing.png".to_string()),
                (Workspace::Resin, ModeTab::Slice, "resin-flow-slice.png".to_string()),
                (Workspace::Resin, ModeTab::Export, "resin-flow-export.png".to_string()),
            ]
        } else {
            vec![
                (Workspace::ThermalJet, ModeTab::Run, "g5-run-connected.png".to_string()),
                (Workspace::ThermalJet, ModeTab::Run, "g5-run-streaming.png".to_string()),
                (Workspace::ThermalJet, ModeTab::Run, "g5-run-paused.png".to_string()),
                (Workspace::ThermalJet, ModeTab::Run, "g5-run-alarm.png".to_string()),
            ]
        };
        self.screenshot = Some(ScreenshotJob {
            dir,
            plan,
            index: 0,
            frames_waited: 0,
            awaiting: false,
            receiver,
            sender,
            written: Vec::new(),
            error: None,
            finished: false,
        });
        if let Some(job) = &self.screenshot {
            let (workspace, tab, name) = &job.plan[0];
            let workspace = *workspace;
            let tab = *tab;
            let name = name.clone();
            self.state.set_workspace(workspace);
            let _ = self.state.set_tab(tab);
            self.prepare_screenshot_frame(Some(name.as_str()));
        }
    }

    fn prepare_screenshot_frame(&mut self, name: Option<&str>) {
        self.reveal_sheet_fields = name == Some("g1-setup-origin.png");
        self.reveal_material_fields = name == Some("g2-material-override.png");
        self.operations_tree_open = true;
        if name.is_some_and(|name| name.starts_with("g5-")) {
            self.prepare_g5_screenshot(name);
            return;
        }
        if name.is_some_and(|name| name.starts_with("g3-")) {
            self.prepare_g3_screenshot(name);
            return;
        }
        if name.is_some_and(|name| name.starts_with("heads-")) {
            self.prepare_heads_screenshot(name.unwrap_or(""));
            return;
        }
        if name.is_some_and(|name| name.starts_with("l2-")) {
            return;
        }
        if let Some(name) = name.filter(|name| name.starts_with("fdm-")) {
            self.prepare_fdm_screenshot(name);
            return;
        }
        if name.is_some_and(|name| name.starts_with("resin-p1-")) {
            self.prepare_p1_screenshot(name.unwrap_or(""));
            return;
        }
        if name.is_some_and(|name| name.starts_with("resin-")) {
            self.prepare_resin_screenshot(name);
            return;
        }
        let g1 = name.is_some_and(|name| name.starts_with("g1-"));
        let Some(job) = self.screenshot.as_ref() else {
            return;
        };
        let store = campanion_cli::ProfileStore::from_dir(job.dir.join("config"));
        let example = machines::screenshot_example("Example shop laser (example values)");
        let resin_example = machines::screenshot_example_resin("Example resin printer (example values)");
        let resin = name.is_some_and(|name| name.starts_with("resin-"));
        let _ = store.save("example-shop-laser", &example);
        let _ = store.save("example-shop-resin", &resin_example);
        self.profile_store = store.clone();
        self.machine_menu_open = name == Some("job-machine-picker.png");
        if resin {
            self.session.machine_profile = "example-shop-resin".to_string();
            self.session.machine_head.clear();
            self.apply_machine_selection();
        } else {
            self.session.machine_profile = "example-shop-laser".to_string();
            self.session.machine_head = "laser".to_string();
            self.apply_machine_selection();
        }
        if name == Some("machines-manager.png") {
            let mut manager = MachinesUi::open(store);
            manager.select_profile("example-shop-laser");
            self.machines = Some(manager);
        } else {
            self.machines = None;
        }
        if g1 {
            self.prepare_g1_screenshot(name);
        }
        if name.is_some_and(|name| name.starts_with("g2-")) {
            self.prepare_g2_screenshot(name);
        }
    }

    /// Machines manager on a plasma + laser machine with the heads as peers. The profile has no
    /// numbers in it; the refused shot adds an untyped changer to the plasma head as an unsaved draft.
    fn prepare_heads_screenshot(&mut self, name: &str) {
        let Some(job) = self.screenshot.as_ref() else {
            return;
        };
        let store = campanion_cli::ProfileStore::from_dir(job.dir.join("config"));
        let example = machines::screenshot_example_plasma_laser("Plasma and laser (example)");
        let _ = store.save("example-plasma-laser", &example);
        self.profile_store = store.clone();
        let mut manager = MachinesUi::open(store);
        if name == "heads-refused-crib-on-plasma.png" {
            let mut refused = example.clone();
            if let Some(head) = refused.heads.first_mut() {
                head.changer = Some(campanion_cli::HeadChanger {
                    crib: None,
                    tools: vec![campanion_cli::ChangerTool {
                        id: "consumable-1".to_string(),
                        name: String::new(),
                        offset: None,
                        sequence: None,
                        t: None,
                        attrs: None,
                    }],
                });
            }
            manager.open_unsaved("example-plasma-laser", &refused, 0);
        } else {
            manager.select_profile("example-plasma-laser");
            manager.select_head(if name == "heads-plasma-laser-laser.png" { 1 } else { 0 });
        }
        self.machines = Some(manager);
    }

    fn prepare_resin_screenshot(&mut self, name: Option<&str>) {
        // Values typed here are screenshot stand-ins only. They are not shipped defaults.
        self.resin_generate.abandon();
        self.state.set_workspace(Workspace::Resin);
        if let Some(job) = self.screenshot.as_ref() {
            let store = campanion_cli::ProfileStore::from_dir(job.dir.join("config"));
            let mut resin_example = machines::screenshot_example_resin("Example resin printer (example values)");
            // Screenshot stand-ins only, taken from the sample M7 Max machine already used by the
            // `.pm7m` writer. They are not shipped defaults and are not written into user profiles.
            let three_d = name.unwrap_or("").contains("3d")
                || name.unwrap_or("").contains("fix281")
                || name.unwrap_or("").contains("fix282")
                || job.dir.file_name().is_some_and(|n| n == "gui-shots-3d" || n == "gui-shots-fix281" || n == "gui-shots-fix282");
            if three_d {
                let spec = &campanion_resin::M7_MAX;
                resin_example.bed = Some(campanion_cli::BedSize { x: spec.bed_x_mm, y: spec.bed_y_mm, z: Some(spec.bed_z_mm) });
                resin_example.screen = Some(campanion_cli::BedSize { x: spec.bed_x_mm, y: spec.bed_y_mm, z: None });
            }
            let _ = store.save("example-shop-resin", &resin_example);
            self.profile_store = store;
            self.session.machine_profile = "example-shop-resin".to_string();
            self.session.machine_head.clear();
            self.apply_machine_selection();
        }
        let name = name.unwrap_or("");
        let is_fix281 = name.contains("fix281");
        let is_fix282 = name.contains("fix282");
        let mesh = if is_fix282 && name.contains("progress") {
            screenshot_dense_resin_part()
        } else if is_fix281 {
            screenshot_offcenter_resin_part()
        } else {
            screenshot_resin_part()
        };
        self.resin = ResinSession::default();
        self.resin.mesh = Some(mesh);
        self.resin.mesh_path = Some(PathBuf::from("screenshot-part.stl"));
        fill_screenshot_support_fields(&mut self.state);
        let is_3d = name.contains("3d") || is_fix281 || is_fix282;
        if name.contains("calibration-missing") {
            self.resin.calibration = Some(resin_ui::load_calibration_text(
                PathBuf::from("partial-calibration.json"),
                r#"{"schema":"campanion-resin-calibration/1","name":"partial-screenshot"}"#,
            ));
            let _ = resin_ui::apply_generate(&mut self.resin, &self.state.support, &self.state.lift_mm, false, None, None);
        } else if is_fix282 && name.contains("progress") {
            // Start generate here so the mid-run hold can be captured on the first frames.
            self.state.support.layer_height_mm.value = "0.05".to_string();
            self.state.support.detect_cell_mm.value = "0.50".to_string();
            self.generate_resin_supports(false);
        } else if name.contains("supports")
            || name.contains("slice")
            || name.contains("export")
            || (is_3d && !name.contains("offcenter") && !name.contains("centered") && !name.contains("progress"))
        {
            if is_fix281 && (name.contains("centered") || name.contains("generate")) {
                let _ = resin_ui::center_session_on_plate(&mut self.resin, &mut self.state.position_mm, &mut self.state.rotation_deg);
            }
            let _ = resin_ui::apply_generate(&mut self.resin, &self.state.support, &self.state.lift_mm, false, None, None);
        }
        if name.contains("side") || is_3d {
            self.resin.view = SupportView::ThreeQuarter;
        } else {
            self.resin.view = SupportView::Top;
        }
        self.refresh_resin_view();
        self.resin_view3d = View3d::default();
        self.resin_view3d.set_standard(self.resin.view.standard());
        self.resin_view3d.user_adjusted = false;
        if is_3d && name.contains("orbit") {
            self.resin_view3d.pending_orbit = Some((48.0, -14.0));
        }
        if is_3d && name.contains("bed") {
            self.resin_view3d.pending_fit_all = true;
        }
        if is_fix281 && name.contains("offcenter") {
            // Fit the machine volume so the off-centre import is visible against the plate.
            self.resin_view3d.pending_fit_all = true;
        }
        if is_fix281 && name.contains("centered") {
            let _ = resin_ui::center_session_on_plate(&mut self.resin, &mut self.state.position_mm, &mut self.state.rotation_deg);
            self.resin.invalidate_solids();
        }
        if name.contains("edit") && !self.resin.points.is_empty() {
            self.resin.selected_point = Some(0);
            self.resin.tool = SupportEditTool::Direct;
        }
        if name.contains("islands")
            && let Some(features) = &self.resin.features
        {
            self.resin.selected_island = features.islands.last().map(|island| island.id);
        }
        if name.contains("slice") || name.contains("export") {
            if let Some(dir) = self.screenshot.as_ref().map(|job| job.dir.clone()) {
                self.prepare_screenshot_print_settings(&dir);
            }
            if name.contains("slice") {
                self.resin.view = SupportView::ThreeQuarter;
                self.refresh_resin_view();
            }
            match resin_ui::apply_slice(&mut self.resin, &self.state.support, &self.state.lift_mm, true) {
                Ok(report) => {
                    self.state.layer_count = u32::try_from(report.layers).unwrap_or(1).max(1);
                    // A layer through the raft, the largest XY footprint, so the LCD preview is visible on the bed.
                    let layer = self.state.layer_count.clamp(1, 2);
                    self.state.set_layer(layer);
                }
                Err(err) => self.state.status = err,
            }
        }
        if self.state.status.is_empty() || self.state.status.starts_with("Machine:") {
            self.state.status = "Screenshot values are examples typed for this preview, not program defaults.".to_string();
        }
    }

    /// Screenshots for painted zones, cross-bracing, tip presets and slice islands.
    ///
    /// Every value typed here is a screenshot stand-in, not a shipped default. Set
    /// `CAMPANION_SCREENSHOT_PART` to an STL to photograph a real part; otherwise a built-in
    /// stand-in is used. The part is never copied into the repository.
    fn prepare_p1_screenshot(&mut self, name: &str) {
        self.resin_generate.abandon();
        self.state.set_workspace(Workspace::Resin);
        let Some(dir) = self.screenshot.as_ref().map(|job| job.dir.clone()) else {
            return;
        };
        let store = campanion_cli::ProfileStore::from_dir(dir.join("config"));
        let mut resin_example = machines::screenshot_example_resin("Example resin printer (example values)");
        let spec = &campanion_resin::M7_MAX;
        resin_example.bed = Some(campanion_cli::BedSize { x: spec.bed_x_mm, y: spec.bed_y_mm, z: Some(spec.bed_z_mm) });
        resin_example.screen = Some(campanion_cli::BedSize { x: spec.bed_x_mm, y: spec.bed_y_mm, z: None });
        let _ = store.save("example-shop-resin", &resin_example);
        self.profile_store = store;
        self.session.machine_profile = "example-shop-resin".to_string();
        self.session.machine_head.clear();
        self.apply_machine_selection();

        let slice = name.contains("slice");
        let real = if slice {
            None
        } else {
            std::env::var_os("CAMPANION_SCREENSHOT_PART")
                .and_then(|path| std::fs::read(path).ok())
                .and_then(|bytes| campanion_mesh::parse_stl(&bytes).ok())
        };
        let is_real = real.is_some();
        self.resin = ResinSession::default();
        self.resin.mesh = Some(real.unwrap_or_else(if slice { screenshot_island_part } else { screenshot_resin_part }));
        self.resin.mesh_path = Some(PathBuf::from("screenshot-part.stl"));
        fill_screenshot_support_fields(&mut self.state);
        let set = |field: &mut UserField, value: &str| field.value = value.to_string();
        set(&mut self.state.support.tip_penetration_mm, "0.20");
        set(&mut self.state.support.zone_spacing_mm, "2.00");
        set(&mut self.state.support.brush_radius_mm, "4.00");
        set(&mut self.state.support.support_spacing_mm, if is_real { "3.00" } else { "4.00" });
        self.state.support.bracing_on = !slice;
        set(&mut self.state.support.brace_diameter_mm, "0.50");
        set(&mut self.state.support.brace_span_mm, "8.00");
        set(&mut self.state.support.brace_pitch_mm, "3.00");
        if is_real {
            let _ = resin_ui::center_session_on_plate(&mut self.resin, &mut self.state.position_mm, &mut self.state.rotation_deg);
        }

        // Saved presets live in the screenshot config folder, never in the user's.
        let presets_path = dir.join("config").join(RESIN_PRESETS_FILE);
        let _ = std::fs::remove_file(&presets_path);
        self.resin.load_presets(presets_path);
        if !slice {
            let fine = campanion_resin::TipPreset {
                name: "fine".to_string(),
                tip_diameter_mm: 0.40,
                tip_length_mm: 1.00,
                pillar_diameter_mm: 0.80,
                foot_diameter_mm: 2.50,
                foot_height_mm: 0.60,
                tip_penetration_mm: None,
            };
            let heavy = campanion_resin::TipPreset {
                name: "heavy".to_string(),
                tip_diameter_mm: 0.80,
                tip_length_mm: 1.40,
                pillar_diameter_mm: 1.60,
                foot_diameter_mm: 3.50,
                foot_height_mm: 0.80,
                tip_penetration_mm: Some(0.30),
            };
            let _ = self.resin.store_preset(fine);
            let _ = self.resin.store_preset(heavy);
            self.resin.mix.set(campanion_resin::SupportRole::Overhang, Some("fine".to_string()));
            self.resin.mix.set(campanion_resin::SupportRole::Island, Some("heavy".to_string()));
            self.resin.mix.set(campanion_resin::SupportRole::LowestBand, Some("heavy".to_string()));
            self.resin.mix.set(campanion_resin::SupportRole::Painted, Some("fine".to_string()));
        }

        // Paint on the posed part before generating.
        let bounds = self.resin.posed_part().ok().and_then(|mesh| mesh.bounds().ok());
        if let Some(bounds) = bounds {
            let up = campanion_mesh::Vec3::new(0.0, 0.0, 1.0);
            let cx = (bounds.min().x + bounds.max().x) * 0.5;
            let cy = (bounds.min().y + bounds.max().y) * 0.5;
            if slice || !is_real {
                // Block the floating block's underside so it slices as an unsupported island.
                let island = campanion_mesh::Vec3::new(19.0, 19.0, 12.0);
                let _ = self.resin.paint_at(island, 5.0, campanion_resin::ZoneMark::Block, Some(up));
                if !slice {
                    let base = campanion_mesh::Vec3::new(-4.0, -4.0, 0.0);
                    let _ = self.resin.paint_at(base, 5.0, campanion_resin::ZoneMark::Support, Some(up));
                }
            } else {
                let z = bounds.min().z;
                let green = campanion_mesh::Vec3::new(cx + (bounds.max().x - cx) * 0.55, cy, z);
                let red = campanion_mesh::Vec3::new(bounds.min().x + 2.0, cy, z);
                let _ = self.resin.paint_at(green, 5.0, campanion_resin::ZoneMark::Support, Some(up));
                let _ = self.resin.paint_at(red, 5.0, campanion_resin::ZoneMark::Block, Some(up));
            }
        }
        if let Err(err) = resin_ui::apply_generate(&mut self.resin, &self.state.support, &self.state.lift_mm, false, None, None) {
            self.state.status = err;
        }
        self.resin.view = SupportView::ThreeQuarter;
        self.refresh_resin_view();
        self.resin_view3d = View3d::default();
        self.resin_view3d.set_standard(self.resin.view.standard());
        self.resin_view3d.user_adjusted = false;
        if name.contains("paint") {
            self.resin.tool = SupportEditTool::PaintSupport;
            self.resin.scroll_to = Some("zones");
            self.resin_view3d.pending_orbit = Some((30.0, 40.0));
        }
        if name.contains("bracing") {
            self.resin.scroll_to = Some("bracing");
            self.resin_view3d.pending_orbit = Some((-20.0, 10.0));
            self.resin_view3d.pending_zoom = Some((2.6, 0.5, 0.82));
        }
        if name.contains("presets") {
            self.resin.scroll_to = Some("presets");
            self.resin.tool = SupportEditTool::Direct;
            self.resin.selected_point = if self.resin.points.is_empty() { None } else { Some(0) };
        }
        if slice {
            self.prepare_screenshot_print_settings(&dir);
            match resin_ui::apply_slice(&mut self.resin, &self.state.support, &self.state.lift_mm, true) {
                Ok(report) => {
                    self.state.layer_count = u32::try_from(report.layers).unwrap_or(1).max(1);
                    let first = self.resin.slice_islands.islands.first().map(|island| island.layer).unwrap_or(0);
                    self.state.set_layer(u32::try_from(first + 1).unwrap_or(1));
                }
                Err(err) => self.state.status = err,
            }
        }
        if self.state.status.is_empty() || self.state.status.starts_with("Machine:") {
            self.state.status = "Screenshot values are examples typed for this preview, not program defaults.".to_string();
        }
    }

    fn prepare_screenshot_print_settings(&mut self, dir: &Path) {
        // Screenshot-only sample, written so the GUI can load it like a user-chosen --params-from file.
        let settings = campanion_resin::ResinSettings {
            layer_height_mm: 0.5,
            bottom_layers: 2,
            bottom: campanion_resin::LayerParams { exposure_s: 20.0, lift_height_mm: 4.0, lift_speed: 2.0 },
            normal: campanion_resin::LayerParams { exposure_s: 2.5, lift_height_mm: 8.0, lift_speed: 6.0 },
            resin_name: "screenshot-example".to_string(),
        };
        let tiny = screenshot_resin_params_mesh();
        match campanion_resin::build_pm7m(&tiny, &campanion_resin::M7_MAX, &settings, campanion_resin::Placement::Center) {
            Ok((bytes, _)) => {
                let path = dir.join("screenshot-params.pm7m");
                if std::fs::write(&path, bytes).is_ok() {
                    let _ = resin_ui::load_params_file(&mut self.resin, path);
                }
            }
            Err(err) => self.state.status = format!("screenshot params: {err}"),
        }
    }

    fn prepare_g5_screenshot(&mut self, name: Option<&str>) {
        let Some(job) = self.screenshot.as_ref() else {
            return;
        };
        let store = campanion_cli::ProfileStore::from_dir(job.dir.join("config"));
        let mut profile = machines::first_user_laser_profile();
        // A size the screenshot user typed; not a shipped default.
        profile.rx_buffer = Some(128);
        let _ = store.save("my-laser", &profile);
        self.profile_store = store.clone();
        self.machines = None;
        self.machine_menu_open = false;
        self.state.set_workspace(Workspace::ThermalJet);
        let _ = self.state.set_process(SubProcess::Laser);
        self.session.machine_profile = "my-laser".to_string();
        self.session.machine_head = "laser".to_string();
        self.apply_machine_selection();
        if self.session.parts.is_empty()
            && let Some(path) = screenshot_part_path("laser_rect.svg")
        {
            match import_part_file(&path) {
                Ok(part) => add_imported_part(&mut self.session, &part),
                Err(err) => self.state.status = err,
            }
        }
        if let Some(instance) = self.session.parts.first_mut().and_then(|part| part.instances.first_mut()) {
            instance.x = "20".to_string();
            instance.y = "20".to_string();
        }
        if self.session.operations.is_empty() {
            if self.session.tools.is_empty() {
                self.session.tools = vec![ToolDraft { id: 1, name: String::new(), kind: ToolKind::Kerf, size: String::new() }];
            }
            self.add_session_operation("profile");
            if let Some(op) = self.session.operations.last_mut() {
                op.name = "outline".to_string();
                op.side = "outside".to_string();
            }
            self.session.selected = Some(TreeSelection::Operation(0));
            if let Some(entry) = profile.heads.first().and_then(|head| head.materials.first()) {
                let _ = machines::apply_material(&mut self.session, entry);
            }
        }
        self.generate_and_post();
        self.state.port = MOCK_PORT_NAME.to_string();
        self.state.baud = "115200".to_string();
        self.state.safe_mode = false;
        self.state.frame_feed = "1500".to_string();
        self.state.jog_feed = "300".to_string();
        self.state.dro_work = true;
        if self.run_conn.is_some() {
            self.stream_disconnect();
        }
        self.stream_connect();
        if let Some(conn) = self.run_conn.as_mut()
            && let Some(mock) = conn.mock_mut()
        {
            mock.set_position([25.0, 15.0, 0.0], [0.0, 0.0, 0.0]);
        }
        let _ = self.tick_stream_once(true);

        if name == Some("g5-run-connected.png") {
            self.state.status = "Connected to mock-grbl (in-process simulator)".to_string();
            return;
        }

        if let Some(conn) = self.run_conn.as_mut()
            && let Some(mock) = conn.mock_mut()
        {
            mock.defer_ok(true);
        }
        self.stream_start();
        if let Some(conn) = self.run_conn.as_mut()
            && let Some(mock) = conn.mock_mut()
        {
            mock.release_ok(10);
        }
        let _ = self.tick_stream_once(true);
        if let Some(line) = self.run_conn.as_ref().and_then(|conn| conn.last_acked_program_line()) {
            self.seek_gcode_line(line);
        }

        if name == Some("g5-run-streaming.png") {
            self.state.status = "Streaming; playhead follows acknowledged lines".to_string();
            return;
        }

        self.stream_pause();
        let _ = self.tick_stream_once(true);
        if name == Some("g5-run-paused.png") {
            self.state.status = "Feed hold — jog is locked; Resume and STOP stay available".to_string();
            return;
        }

        if let Some(conn) = self.run_conn.as_mut()
            && let Some(mock) = conn.mock_mut()
        {
            mock.set_in_motion(true);
        }
        self.stream_stop();
        let _ = self.tick_stream_once(true);
        self.state.status = "ALARM:3 after STOP mid-motion — $X requires confirm".to_string();
    }

    fn prepare_g3_screenshot(&mut self, name: Option<&str>) {
        let Some(job) = self.screenshot.as_ref() else {
            return;
        };
        let store = campanion_cli::ProfileStore::from_dir(job.dir.join("config"));
        self.profile_store = store.clone();
        self.machine_menu_open = false;
        self.layout_tool = None;
        self.job_section_open = false;
        self.parts_tree_open = true;
        self.operations_tree_open = true;
        self.state.set_workspace(Workspace::ThermalJet);
        let _ = self.state.set_process(SubProcess::Laser);

        if name == Some("g3-machines-empty.png") {
            self.machines = Some(MachinesUi::open(store));
            return;
        }

        let profile = machines::first_user_laser_profile();
        let _ = store.save("my-laser", &profile);
        self.profile_store = store.clone();

        if name == Some("g3-machines-new.png") {
            let mut manager = MachinesUi::open(store);
            manager.select_profile("my-laser");
            self.machines = Some(manager);
            return;
        }
        self.machines = None;

        self.session.machine_profile = "my-laser".to_string();
        self.session.machine_head = "laser".to_string();
        self.apply_machine_selection();

        if name == Some("g3-job-new.png") {
            self.machine_menu_open = true;
            self.refresh_placed_scene();
            return;
        }

        if self.session.parts.is_empty()
            && let Some(path) = screenshot_part_path("laser_rect.svg")
        {
            match import_part_file(&path) {
                Ok(part) => add_imported_part(&mut self.session, &part),
                Err(err) => self.state.status = err,
            }
        }
        if let Some(instance) = self.session.parts.first_mut().and_then(|part| part.instances.first_mut()) {
            instance.x = "20".to_string();
            instance.y = "20".to_string();
        }

        if name == Some("g3-setup-import.png") {
            self.refresh_placed_scene();
            return;
        }

        if self.session.operations.is_empty() {
            if self.session.tools.is_empty() {
                self.session.tools = vec![ToolDraft { id: 1, name: String::new(), kind: ToolKind::Kerf, size: String::new() }];
            }
            self.add_session_operation("profile");
            if let Some(op) = self.session.operations.last_mut() {
                op.name = "outline".to_string();
                op.side = "outside".to_string();
            }
            self.session.selected = Some(TreeSelection::Operation(0));
            if let Some(entry) = profile.heads.first().and_then(|head| head.materials.first()) {
                let _ = machines::apply_material(&mut self.session, entry);
            }
        }

        if name == Some("g3-export-blocked.png") {
            if let Some(instance) = self.session.parts.first_mut().and_then(|part| part.instances.first_mut()) {
                instance.x = "700".to_string();
                instance.y = "20".to_string();
            }
            self.session.placement_x = "700".to_string();
            self.session.placement_y = "20".to_string();
            self.generate_and_post();
            // Planning may refuse a toolpath outside the entered work area; show the part
            // against the bed so the off-bed pre-flight error is visible.
            self.refresh_placed_scene();
            return;
        }

        self.generate_and_post();
        if name == Some("g3-simulate.png") {
            self.seek_playhead_fraction(0.4);
        }
        if name == Some("g3-simulate-scrub.png") {
            self.seek_playhead_fraction(0.72);
        }
    }

    fn prepare_g2_screenshot(&mut self, name: Option<&str>) {
        self.ensure_g1_demo();
        // Restore on-bed placements so a previous off-bed frame does not linger.
        self.restore_g1_demo_placements();
        self.layout_tool = None;
        self.job_section_open = false;
        // Collapse the long Parts list so Operations and the cut-order list are on screen.
        self.parts_tree_open = false;
        self.operations_tree_open = true;
        self.seed_g2_operations();
        if name == Some("g2-cut-order.png") {
            self.session.cut_order_explicit = true;
        }
        if name == Some("g2-material-override.png")
            && let Some(op) = self.session.operations.first_mut()
        {
            op.material_name = "Example: 3 mm acrylic (example values)".to_string();
            op.override_fields = vec!["cut_feed".to_string(), "power".to_string()];
            op.cut_feed = "220".to_string();
            op.power = "0.6".to_string();
            self.session.selected = Some(TreeSelection::Operation(0));
        }
        if name == Some("g2-operations.png") {
            self.session.selected = Some(TreeSelection::Operation(0));
            if let Some(op) = self.session.operations.first_mut() {
                op.tabs_count = "4".to_string();
                op.tabs_width = "2".to_string();
                op.lead_in = "line".to_string();
                op.lead_in_size = "2".to_string();
            }
        }
        self.generate_paths();
        // Do not refresh_placed_scene after planning: that would replace toolpaths with part outlines.
        if name == Some("g2-stale-toolpaths.png") {
            self.regen.stale = true;
            self.state.status = "Toolpaths are stale until regenerate finishes".to_string();
        }
    }

    fn seed_g2_operations(&mut self) {
        if self.session.tools.is_empty() || self.session.tools.iter().all(|tool| tool.size.trim().is_empty()) {
            self.session.tools =
                vec![crate::session::ToolDraft { id: 1, name: String::new(), kind: crate::session::ToolKind::Kerf, size: "0.1".to_string() }];
        }
        self.session.operations.clear();
        self.add_session_operation("profile");
        if let Some(op) = self.session.operations.last_mut() {
            op.name = "outline".to_string();
            op.side = "outside".to_string();
            op.depth = "3".to_string();
            op.step_down = "3".to_string();
            op.cut_feed = "300".to_string();
            op.power = "0.8".to_string();
        }
        self.add_session_operation("engrave");
        if let Some(op) = self.session.operations.last_mut() {
            op.name = "engrave".to_string();
            op.depth = "0.26".to_string();
            op.step_down = "0.26".to_string();
            op.cut_feed = "400".to_string();
            op.power = "0.2".to_string();
        }
        self.session.order_rules_set = true;
        self.session.order_inner_first = true;
        self.session.order_cuts_last = true;
        self.session.cut_order_explicit = false;
    }

    fn prepare_g1_screenshot(&mut self, name: Option<&str>) {
        self.ensure_g1_demo();
        self.layout_tool = None;
        self.job_section_open = false;
        self.parts_tree_open = true;
        self.restore_g1_demo_placements();
        if name == Some("g1-setup-array.png") {
            self.state.array_x.value = "3".to_string();
            self.state.array_y.value = "2".to_string();
            self.state.array_spacing_mm.value = "110".to_string();
            self.state.array_spacing_y_mm.value = "70".to_string();
            self.layout_tool = Some(LayoutTool::Array);
        }
        if name == Some("g1-setup-arrange.png") {
            self.state.arrange_gap_mm.value = "8".to_string();
            let width = self.viewport_guides().sheet.or(self.viewport_guides().bed).map(|bounds| bounds[2] - bounds[0]);
            let _ = setup::arrange(&mut self.session, "8", width);
            self.layout_tool = Some(LayoutTool::Arrange);
        }
        if name == Some("g1-setup-origin.png") {
            self.session.z_zero = "bed".to_string();
            self.session.stock_thickness = "6".to_string();
            self.session.datum_anchor = "center".to_string();
            self.job_section_open = true;
        }
        if name == Some("g1-setup-off-bed.png") {
            self.move_g1_part_off_bed();
        }
        self.document = None;
        self.state.gcode.clear();
        self.refresh_placed_scene();
        self.parts_tree_open = true;
    }

    fn ensure_g1_demo(&mut self) {
        if self.g1_demo_built {
            return;
        }
        self.session.sheet_width = "500".to_string();
        self.session.sheet_height = "320".to_string();
        self.session.z_zero = "stock_top".to_string();
        self.session.datum_anchor = "min_min".to_string();
        self.session.start_from = "absolute".to_string();
        self.session.parts.clear();
        self.session.messages.clear();
        self.document = None;
        self.state.gcode.clear();
        for name in ["sample.svg", "curves.svg", "nest.dxf"] {
            if let Some(path) = screenshot_part_path(name) {
                match import_part_file(&path) {
                    Ok(part) => add_imported_part(&mut self.session, &part),
                    Err(err) => self.state.status = err,
                }
            }
        }
        self.apply_g1_demo_layout();
        self.g1_demo_built = true;
        self.parts_tree_open = true;
    }

    fn apply_g1_demo_layout(&mut self) {
        // Place three different imported parts, then array the first 3×2 and add a linked copy of the last.
        if let Some(instance) = self.session.parts.first_mut().and_then(|part| part.instances.first_mut()) {
            instance.x = "10".to_string();
            instance.y = "10".to_string();
        }
        if !self.session.parts.is_empty() {
            self.session.select_instance(0, 0);
            if let Ok(spec) = ArraySpec::parse("3", "2", "110", "70") {
                let _ = setup::array_copies(&mut self.session, spec);
            }
        }
        if let Some(instance) = self.session.parts.get_mut(1).and_then(|part| part.instances.first_mut()) {
            instance.x = "360".to_string();
            instance.y = "20".to_string();
        }
        if let Some(instance) = self.session.parts.get_mut(2).and_then(|part| part.instances.first_mut()) {
            instance.x = "360".to_string();
            instance.y = "220".to_string();
        }
        if self.session.parts.len() >= 3 {
            self.session.select_instance(2, 0);
            let _ = setup::linked_copy(&mut self.session);
        }
        if !self.session.parts.is_empty() {
            self.session.select_instance(0, 0);
        }
    }

    fn restore_g1_demo_placements(&mut self) {
        if !self.g1_demo_built {
            return;
        }
        // Rebuild the known demo placements so later frames are not left in an arrange or off-bed state.
        let first_id = self.session.parts.first().map(|part| part.id.clone());
        let second_id = self.session.parts.get(1).map(|part| part.id.clone());
        let third_id = self.session.parts.get(2).map(|part| part.id.clone());
        self.session
            .parts
            .retain(|part| Some(&part.id) == first_id.as_ref() || Some(&part.id) == second_id.as_ref() || Some(&part.id) == third_id.as_ref());
        for part in self.session.parts.iter_mut().take(3) {
            part.instances.truncate(1);
        }
        self.apply_g1_demo_layout();
        self.session.z_zero = "stock_top".to_string();
        self.session.stock_thickness.clear();
        self.session.datum_anchor = "min_min".to_string();
        self.session.sheet_width = "500".to_string();
        self.session.sheet_height = "320".to_string();
    }

    fn move_g1_part_off_bed(&mut self) {
        // Move the unique nest part so it crosses the 600 mm example bed edge and stays in view.
        let part_index = if self.session.parts.len() >= 3 { 2 } else { self.session.parts.len().saturating_sub(1) };
        if let Some(part) = self.session.parts.get_mut(part_index)
            && let Some(instance) = part.instances.first_mut()
        {
            instance.x = "590".to_string();
            instance.y = "40".to_string();
            self.session.select_instance(part_index, 0);
        }
    }

    fn apply_setup_result(&mut self, result: Result<String, String>) {
        match result {
            Ok(status) => {
                self.session.dirty = true;
                self.document = None;
                self.state.gcode.clear();
                self.refresh_placed_scene();
                self.state.status = status;
            }
            Err(err) => self.state.status = err,
        }
    }

    fn toggle_layout_tool(&mut self, tool: LayoutTool) {
        self.layout_tool = if self.layout_tool == Some(tool) { None } else { Some(tool) };
    }

    fn layout_tool_windows(&mut self, ctx: &egui::Context) {
        let Some(tool) = self.layout_tool else {
            return;
        };
        let mut open = true;
        let title = match tool {
            LayoutTool::Array => "Array",
            LayoutTool::Arrange => "Arrange",
            LayoutTool::Rotate => "Rotate",
        };
        egui::Window::new(title)
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::RIGHT_TOP, [-16.0, 120.0])
            .default_pos(egui::pos2(1180.0, 130.0))
            .show(ctx, |ui| match tool {
                LayoutTool::Array => {
                    ui.label(RichText::new("Linked copies of the selected instance. Fields start empty.").color(theme::MUTED).size(11.0));
                    field_row(ui, "Columns", &mut self.state.array_x, self.state.dark_theme);
                    field_row(ui, "Rows", &mut self.state.array_y, self.state.dark_theme);
                    field_row(ui, "Spacing X (mm)", &mut self.state.array_spacing_mm, self.state.dark_theme);
                    field_row(ui, "Spacing Y (mm)", &mut self.state.array_spacing_y_mm, self.state.dark_theme);
                    ui.add_space(6.0);
                    if ui.button("Apply array").clicked() {
                        self.run_array();
                    }
                }
                LayoutTool::Arrange => {
                    ui.label(
                        RichText::new("Packs selected instances, or every instance when fewer than two are selected. An empty gap is 0 mm.")
                            .color(theme::MUTED)
                            .size(11.0),
                    );
                    field_row(ui, "Gap (mm)", &mut self.state.arrange_gap_mm, self.state.dark_theme);
                    ui.add_space(6.0);
                    if ui.button("Apply arrange").clicked() {
                        self.run_arrange();
                    }
                }
                LayoutTool::Rotate => {
                    ui.label("Rotate by (deg, CCW)");
                    ui.add(egui::TextEdit::singleline(&mut self.session.rotate_by).desired_width(180.0).hint_text("enter an angle"));
                    ui.add_space(6.0);
                    if ui.button("Apply rotate").clicked() {
                        self.run_rotate();
                    }
                }
            });
        if !open {
            self.layout_tool = None;
        }
    }

    fn run_array(&mut self) {
        match ArraySpec::parse(
            &self.state.array_x.value,
            &self.state.array_y.value,
            &self.state.array_spacing_mm.value,
            if self.state.array_spacing_y_mm.value.trim().is_empty() {
                &self.state.array_spacing_mm.value
            } else {
                &self.state.array_spacing_y_mm.value
            },
        ) {
            Ok(spec) => {
                let result = setup::array_copies(&mut self.session, spec);
                self.apply_setup_result(result);
            }
            Err(err) => self.state.status = err,
        }
    }

    fn run_arrange(&mut self) {
        let guides = self.viewport_guides();
        let width = guides.sheet.or(guides.bed).map(|b| b[2] - b[0]);
        let gap = self.state.arrange_gap_mm.value.clone();
        let result = setup::arrange(&mut self.session, &gap, width);
        self.apply_setup_result(result);
    }

    fn run_align(&mut self, mode: AlignMode) {
        let guides = self.viewport_guides();
        let frame = guides.sheet.or(guides.bed);
        let result = setup::align(&mut self.session, mode, frame);
        self.apply_setup_result(result);
    }

    fn run_rotate(&mut self) {
        let degrees = self.session.rotate_by.clone();
        let result = setup::rotate_targets(&mut self.session, &degrees);
        self.apply_setup_result(result);
    }

    fn handle_keys(&mut self, ctx: &egui::Context) {
        let typing = ctx.egui_wants_keyboard_input();
        let mut quit = false;
        let mut new_job = false;
        let mut open = false;
        let mut save = false;
        let mut export = false;
        let mut next = false;
        let mut prev = false;
        let mut arrange = false;
        let mut layer_up = false;
        let mut layer_down = false;
        let mut copy = false;
        let mut paste = false;
        let mut duplicate = false;
        let mut delete = false;
        let mut undo = false;
        ctx.input(|input| {
            let cmd = input.modifiers.command;
            if cmd && input.key_pressed(egui::Key::Q) {
                quit = true;
            }
            if cmd && input.key_pressed(egui::Key::N) {
                new_job = true;
            }
            if cmd && input.key_pressed(egui::Key::O) {
                open = true;
            }
            if cmd && input.key_pressed(egui::Key::S) {
                save = true;
            }
            if cmd && input.key_pressed(egui::Key::E) {
                export = true;
            }
            if cmd && input.key_pressed(egui::Key::C) && !typing {
                copy = true;
            }
            if cmd && input.key_pressed(egui::Key::V) && !typing {
                paste = true;
            }
            if cmd && input.key_pressed(egui::Key::D) && !typing {
                duplicate = true;
            }
            if cmd && input.key_pressed(egui::Key::Z) && !typing {
                undo = true;
            }
            if cmd && input.key_pressed(egui::Key::Tab) {
                if input.modifiers.shift {
                    prev = true;
                } else {
                    next = true;
                }
            }
            if !typing {
                if input.key_pressed(egui::Key::A) {
                    arrange = true;
                }
                if input.key_pressed(egui::Key::Delete) || input.key_pressed(egui::Key::Backspace) {
                    delete = true;
                }
                if input.key_pressed(egui::Key::ArrowUp) || input.key_pressed(egui::Key::ArrowRight) {
                    layer_up = true;
                }
                if input.key_pressed(egui::Key::ArrowDown) || input.key_pressed(egui::Key::ArrowLeft) {
                    layer_down = true;
                }
            }
        });
        if quit {
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
        if new_job {
            self.apply_document_new();
        }
        if open {
            self.request_open();
        }
        if save {
            self.save_job();
        }
        if export {
            self.request_export();
        }
        if copy {
            self.copy_selection();
        }
        if paste {
            self.paste_selection();
        }
        if duplicate {
            self.duplicate_selection();
        }
        if delete {
            if self.state.workspace == Workspace::Resin && self.state.tab == ModeTab::Supports {
                self.delete_resin_point();
            } else {
                self.delete_selection();
            }
        }
        if undo {
            if self.state.workspace == Workspace::Resin && !self.resin_undo.is_empty() {
                self.undo_resin();
            } else {
                self.undo_last();
            }
        }
        if next {
            self.step_visible_tab(1);
        }
        if prev {
            self.step_visible_tab(-1);
        }
        if arrange {
            if self.state.tab == ModeTab::Setup {
                self.run_arrange();
            } else if self.state.workspace == Workspace::Resin && self.state.tab == ModeTab::Orient {
                self.state.status = "Arrange is a placeholder in this preview".to_string();
            }
        }
        if self.state.tab == ModeTab::Slice {
            if layer_up {
                let _ = self.state.step_layer(1);
            }
            if layer_down {
                let _ = self.state.step_layer(-1);
            }
        }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        theme::apply(&ctx, self.state.dark_theme);
        self.handle_keys(&ctx);
        if let Some(scene) = &self.scene
            && let Some(viewport) = &mut self.viewport
        {
            viewport.playback.step(f64::from(ctx.input(|input| input.stable_dt)), scene.total_length);
        }
        if self.state.run == RunPhase::Running && self.run_conn.is_none() {
            let dt = ctx.input(|input| input.stable_dt);
            if dt.is_finite() && dt > 0.0 {
                let total = self.state.run_lines.max(1);
                let advance = ((dt * 12.0).ceil() as u32).max(1);
                self.state.run_line = self.state.run_line.saturating_add(advance).min(total);
                if self.state.run_lines > 0 && self.state.run_line >= self.state.run_lines {
                    self.state.finish_run();
                }
            }
            ctx.request_repaint_after(Duration::from_millis(50));
        }

        self.menu_bar(ui);
        self.toolbar(ui);
        if self.show_legacy_stage_tabs {
            self.stage_shell_bar(ui);
        }
        self.preview_banner(ui);
        self.status_bar(ui);
        if self.state.workspace != Workspace::Resin
            && self.state.tab != ModeTab::Slice
            && self.state.tab != ModeTab::Export
            && self.state.show_timeline
        {
            self.timeline(ui);
        }
        self.body(ui);
        self.layout_tool_windows(&ctx);
        self.dialogs(&ctx);
        self.tick_regen(&ctx);
        self.tick_resin_generate(&ctx);
        self.tick_stream(&ctx);
        self.tick_screenshots(&ctx);
    }
}

impl App {
    fn menu_bar(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        egui::Panel::top("menu").frame(bar_frame()).show(ui, |ui| {
            ui.set_height(28.0);
            egui::MenuBar::new().ui(ui, |ui| {
                ui.add_space(4.0);
                draw_wordmark(ui);
                ui.add_space(10.0);
                ui.menu_button("File", |ui| {
                    if ui.button("New").clicked() {
                        self.apply_document_new();
                        ui.close();
                    }
                    if ui.button("Open…").clicked() {
                        self.request_open();
                        ui.close();
                    }
                    if ui.button("Save").clicked() {
                        self.save_job();
                        ui.close();
                    }
                    if ui.button("Save As…").clicked() {
                        self.request_save_as();
                        ui.close();
                    }
                    ui.separator();
                    if ui.button("Import part…").clicked() {
                        self.request_import();
                        ui.close();
                    }
                    if ui.button("Export G-code…").clicked() {
                        self.request_export();
                        ui.close();
                    }
                    if ui.button("Enter path…").clicked() {
                        self.file_dialog = Some(FileDialogKind::Open);
                        self.path_text.clear();
                        ui.close();
                    }
                    ui.separator();
                    ui.menu_button("Recent", |ui| {
                        if self.state.recent.is_empty() {
                            ui.add_enabled(false, egui::Button::new("None"));
                        } else {
                            let recent: Vec<PathBuf> = self.state.recent.iter().take(MAX_RECENT).cloned().collect();
                            for path in recent {
                                if ui.button(path.display().to_string()).clicked() {
                                    self.open_file(&path);
                                    ui.close();
                                }
                            }
                        }
                    });
                    ui.separator();
                    if ui.button("Quit").clicked() {
                        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                    }
                });
                ui.menu_button("Edit", |ui| {
                    if ui.add_enabled(!self.undo.is_empty(), egui::Button::new("Undo")).clicked() {
                        self.undo_last();
                        ui.close();
                    }
                    ui.add_enabled(false, egui::Button::new("Redo"));
                    ui.separator();
                    if ui.button("Copy").clicked() {
                        self.copy_selection();
                        ui.close();
                    }
                    if ui.button("Paste").clicked() {
                        self.paste_selection();
                        ui.close();
                    }
                    if ui.button("Duplicate").clicked() {
                        self.duplicate_selection();
                        ui.close();
                    }
                    if ui.button("Delete").clicked() {
                        self.delete_selection();
                        ui.close();
                    }
                    ui.separator();
                    if ui.button("Preferences…").clicked() {
                        self.preferences = true;
                        ui.close();
                    }
                });
                ui.menu_button("View", |ui| {
                    ui.checkbox(&mut self.state.show_tree, "Process tree");
                    ui.checkbox(&mut self.state.show_properties, "Properties");
                    if self.state.workspace == Workspace::Resin {
                        let mut off = false;
                        ui.add_enabled(false, egui::Checkbox::new(&mut off, "Timeline"))
                            .on_hover_text("The laser-style operation timeline is hidden on resin tabs. Use the layer slider on Slice.");
                    } else {
                        ui.checkbox(&mut self.state.show_timeline, "Timeline");
                    }
                    ui.separator();
                    if ui.button("Reset camera").clicked() {
                        if let Some(viewport) = &mut self.viewport {
                            viewport.fitted = false;
                            viewport.user_adjusted = false;
                            viewport.last_size = None;
                        }
                        self.state.status = "Camera reset".to_string();
                        ui.close();
                    }
                    ui.separator();
                    if ui.radio_value(&mut self.state.dark_theme, true, "Dark theme").clicked() {
                        ui.close();
                    }
                    if ui.radio_value(&mut self.state.dark_theme, false, "Light theme").clicked() {
                        ui.close();
                    }
                });
                ui.menu_button("Machine", |ui| {
                    if ui.button("Machines…").clicked() {
                        self.open_machines_manager();
                        ui.close();
                    }
                    if ui.button("Material library…").clicked() {
                        self.open_machines_manager();
                        ui.close();
                    }
                });
                ui.menu_button("Help", |ui| {
                    if ui.button("About CAMpanion").clicked() {
                        self.about = true;
                        ui.close();
                    }
                });
            });
        });
    }

    fn toolbar(&mut self, ui: &mut egui::Ui) {
        // Machine selector on the left, CAM stage tabs beside it, grouped commands under the
        // tabs, pinned STOP on the right.
        egui::Panel::top("toolbar").frame(bar_frame()).show(ui, |ui| {
            ui.set_height(RIBBON_HEIGHT);
            ui.horizontal(|ui| {
                ui.add_space(4.0);
                self.machine_selector(ui);
                ui.add_space(6.0);
                if ui.button("Edit machine setup").clicked() {
                    self.machine_setup_open = true;
                }
                let machine_id = self.session.machine_profile.clone();
                if !machine_id.is_empty() && !self.library.setup(&machine_id).is_complete() {
                    ui.label(RichText::new("Setup incomplete").color(theme::OVERRIDE).size(11.0));
                }
                ui.add_space(6.0);
                ui.separator();
                ui.add_space(6.0);
                ui.vertical(|ui| {
                    ui.set_height(RIBBON_HEIGHT - 4.0);
                    ui.horizontal(|ui| {
                        ui.set_height(RIBBON_TAB_ROW);
                        if self.show_legacy_stage_tabs {
                            self.stage_tabs(ui);
                        } else {
                            self.stage_shell_tabs(ui);
                        }
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            ui.add_space(8.0);
                            self.stop_button(ui);
                        });
                    });
                    ui.add_space(2.0);
                    ui.separator();
                    ui.add_space(2.0);
                    ui.horizontal(|ui| {
                        ui.set_height(RIBBON_GROUP_ROW);
                        if self.ops_job.blocks_export() && self.stage_reuses_legacy_panels() {
                            ui.label(RichText::new("Plan is stale. Re-plan on Ops before Export or Run.").color(theme::OVERRIDE).size(12.0));
                        } else if self.show_legacy_stage_tabs || self.stage_reuses_legacy_panels() {
                            self.command_groups(ui);
                        } else {
                            self.stage_shell_toolbar(ui);
                        }
                    });
                });
            });
        });
    }

    fn machine_selector(&mut self, ui: &mut egui::Ui) {
        let height = ui.available_height().max(RIBBON_HEIGHT - 8.0);
        let (rect, response) = ui.allocate_exact_size(Vec2::new(MACHINE_CARD_WIDTH, height), egui::Sense::click());
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, CornerRadius::same(4), theme::WIDGET);
        let stroke = if response.hovered() { theme::ACCENT_HOVER } else { theme::BORDER };
        painter.rect_stroke(rect, CornerRadius::same(4), Stroke::new(1.0, stroke), egui::StrokeKind::Inside);
        let text_color = ui.visuals().text_color();
        let (name, typ) = self.machine_card_labels();
        let text_rect = rect.shrink2(Vec2::new(8.0, 8.0));
        let name_galley = painter.layout(name, FontId::proportional(12.0), text_color, text_rect.width());
        let type_galley = painter.layout(format!("{typ} ▾"), FontId::proportional(11.0), theme::MUTED, text_rect.width());
        let total_h = name_galley.size().y + 4.0 + type_galley.size().y;
        let name_pos = egui::pos2(text_rect.center().x - name_galley.size().x / 2.0, text_rect.center().y - total_h / 2.0);
        let type_pos = egui::pos2(text_rect.center().x - type_galley.size().x / 2.0, name_pos.y + name_galley.size().y + 4.0);
        painter.galley(name_pos, name_galley, text_color);
        painter.galley(type_pos, type_galley, theme::MUTED);
        if response.hovered() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
        }
        if response.clicked() {
            self.machine_menu_open = !self.machine_menu_open;
        }
        egui::Popup::from_toggle_button_response(&response).open(self.machine_menu_open).width(340.0).show(|ui| {
            ui.label(RichText::new("MACHINE").color(theme::MUTED).size(11.0).strong());
            ui.add_space(6.0);
            let listed = self.profile_store.list().ok().unwrap_or_default();
            if listed.is_empty() {
                ui.label(RichText::new("No machine profiles yet. Use Manage… to add one.").color(theme::MUTED).size(12.0));
            }
            for (id, _) in &listed {
                let (label, typ) = self.profile_card_labels(id);
                let selected = self.session.machine_profile == *id;
                let heading = if selected { format!("{label}  (current)") } else { label };
                if ui.selectable_label(selected, RichText::new(heading).strong().size(13.0)).clicked() {
                    self.select_machine_profile(id);
                    self.machine_menu_open = false;
                    ui.close();
                }
                ui.label(RichText::new(format!("{typ}  ·  {id}")).color(theme::MUTED).size(11.0));
                ui.add_space(6.0);
            }
            if ui.button("Manage…").clicked() {
                self.open_machines_manager();
                self.machine_menu_open = false;
                ui.close();
            }
        });
    }

    fn machine_card_labels(&self) -> (String, String) {
        if self.session.machine_profile.is_empty() {
            return ("No machine".to_string(), "Select…".to_string());
        }
        let name = machines::session_machine(&self.profile_store, &self.session)
            .ok()
            .flatten()
            .map(|profile| if profile.name.is_empty() { self.session.machine_profile.clone() } else { profile.name })
            .unwrap_or_else(|| self.session.machine_profile.clone());
        (name, self.library.card_detail(&self.session.machine_profile))
    }

    fn profile_card_labels(&self, id: &str) -> (String, String) {
        match self.profile_store.load(id) {
            Ok(profile) => {
                if profile.kind == campanion_cli::MachineKind::Resin {
                    let name = if profile.name.is_empty() { id.to_string() } else { profile.name };
                    return (name, "Resin".to_string());
                }
                let typ = profile
                    .heads
                    .iter()
                    .find(|head| self.session.machine_head == head.id || self.session.machine_head.is_empty())
                    .and_then(|head| machines::process_from_id(&head.process).map(|(_, process)| process.label().to_string()))
                    .or_else(|| {
                        profile
                            .heads
                            .first()
                            .and_then(|head| machines::process_from_id(&head.process).map(|(_, process)| process.label().to_string()))
                    })
                    .unwrap_or_else(|| "Machine".to_string());
                let name = if profile.name.is_empty() { id.to_string() } else { profile.name };
                (name, typ)
            }
            Err(_) => (id.to_string(), "Machine".to_string()),
        }
    }

    fn select_machine_profile(&mut self, id: &str) {
        self.session.machine_profile = id.to_string();
        self.session.machine_path.clear();
        self.session.machine_head.clear();
        self.apply_machine_selection();
        self.prompt_setup_if_needed();
        self.open_tooling_stage();
    }

    /// Open machine setup the first time this machine is selected with an incomplete record.
    fn prompt_setup_if_needed(&mut self) {
        let id = self.session.machine_profile.clone();
        if id.is_empty() {
            return;
        }
        if self.library.note_selected(&id) {
            self.machine_setup_open = true;
        }
    }

    /// Picking a machine opens Tooling. No other stage change is automatic.
    fn open_tooling_stage(&mut self) {
        if self.session.machine_profile.is_empty() {
            return;
        }
        if let Some(index) = DEFAULT_STAGE_SET.stages.iter().position(|stage| stage.id == "tooling") {
            let _ = self.stages.activate(index);
        }
    }

    fn current_process_label(&self) -> Option<String> {
        machines::session_profile(&self.profile_store, &self.session)
            .ok()
            .flatten()
            .and_then(|(_, head)| machines::process_from_id(&head.process).map(|(_, process)| process.label().to_string()))
            .or_else(|| self.state.process.map(|process| process.label().to_string()))
    }

    fn stage_tabs(&mut self, ui: &mut egui::Ui) {
        let tabs: Vec<ModeTab> = self.state.workspace.tabs().to_vec();
        let current = self.state.tab;
        for tab in tabs {
            let selected = tab == current;
            let text = if selected {
                RichText::new(tab.label()).strong().size(14.0).color(Color32::WHITE)
            } else {
                RichText::new(tab.label()).size(14.0).color(theme::MUTED)
            };
            let button = if selected { egui::Button::new(text).fill(theme::ACCENT) } else { egui::Button::new(text).fill(Color32::TRANSPARENT) };
            if ui.add(button).clicked() {
                let _ = self.state.set_tab(tab);
            }
        }
    }

    fn stop_button(&mut self, ui: &mut egui::Ui) {
        let stop =
            egui::Button::new(RichText::new("STOP").strong().color(Color32::WHITE).size(15.0)).fill(theme::STOP).min_size(Vec2::new(88.0, 30.0));
        let response = ui.add_enabled(self.state.can_stop(), stop);
        if response.clicked() {
            self.stream_stop();
        }
        if !self.state.can_stop() {
            response.on_hover_text("STOP is live once a controller is connected.");
        }
    }

    fn command_groups(&mut self, ui: &mut egui::Ui) {
        match self.state.tab {
            ModeTab::Process => {
                ribbon_group(ui, "Machine", |ui| {
                    let text =
                        self.current_process_label().map(|label| format!("Process: {label}")).unwrap_or_else(|| "Select a machine".to_string());
                    ui.vertical(|ui| {
                        ui.add_space(6.0);
                        ui.label(RichText::new(text).size(12.0));
                        ui.label(RichText::new("Process comes from the selected machine head.").color(theme::MUTED).size(10.0));
                    });
                });
            }
            ModeTab::Setup => {
                ribbon_group(ui, "Source", |ui| {
                    if ribbon_command(ui, "Import part", false).clicked() {
                        self.request_import();
                    }
                    if ribbon_command(ui, "Open job", false).clicked() {
                        self.request_open();
                    }
                });
                ribbon_group_separator(ui);
                ribbon_group(ui, "Layout", |ui| {
                    if ribbon_command(ui, "Linked copy", false).clicked() {
                        let result = setup::linked_copy(&mut self.session);
                        self.apply_setup_result(result);
                    }
                    if ribbon_command(ui, "Array", self.layout_tool == Some(LayoutTool::Array)).clicked() {
                        self.toggle_layout_tool(LayoutTool::Array);
                    }
                    if ribbon_command(ui, "Arrange", self.layout_tool == Some(LayoutTool::Arrange)).clicked() {
                        self.toggle_layout_tool(LayoutTool::Arrange);
                    }
                    if ribbon_command(ui, "Align left", false).clicked() {
                        self.run_align(AlignMode::Left);
                    }
                    if ribbon_command(ui, "Align right", false).clicked() {
                        self.run_align(AlignMode::Right);
                    }
                    if ribbon_command(ui, "Mirror", false).clicked() {
                        let result = setup::mirror_targets(&mut self.session);
                        self.apply_setup_result(result);
                    }
                    if ribbon_command(ui, "Rotate", self.layout_tool == Some(LayoutTool::Rotate)).clicked() {
                        self.toggle_layout_tool(LayoutTool::Rotate);
                    }
                    if ribbon_command(ui, "Place at origin", false).clicked() {
                        let result = setup::place_at_origin(&mut self.session);
                        self.apply_setup_result(result);
                    }
                });
                ribbon_group_separator(ui);
                ribbon_group(ui, "Machine", |ui| {
                    if ribbon_command(ui, "Machines…", false).clicked() {
                        self.open_machines_manager();
                    }
                });
            }
            ModeTab::Operations => {
                ribbon_group(ui, "Tools", |ui| {
                    if ribbon_command(ui, "Add tool", false).clicked() {
                        self.add_session_tool();
                    }
                });
                ribbon_group_separator(ui);
                ribbon_group(ui, "Operations", |ui| {
                    self.add_operation_menu(ui);
                });
                ribbon_group_separator(ui);
                ribbon_group(ui, "Order", |ui| {
                    if ribbon_command(ui, "Reset order", false).clicked() {
                        operations::reset_cut_order(&mut self.session);
                        self.schedule_regen();
                    }
                });
            }
            ModeTab::Simulate => self.simulate_ribbon(ui),
            ModeTab::Orient => {
                ribbon_group(ui, "Orient", |ui| {
                    if ribbon_command(ui, "Reset orientation", false)
                        .on_hover_text("Clear typed position, rotation and lift. No values are filled in.")
                        .clicked()
                    {
                        self.reset_resin_orient();
                    }
                    let _ = ui.add_enabled(false, ribbon_command_widget("Lay flat on face", false)).on_hover_text("Lay flat is not in this release.");
                    let _ = ui.add_enabled(false, ribbon_command_widget("Auto orient", false)).on_hover_text("Auto orient is not in this release.");
                });
            }
            ModeTab::Supports => {
                ribbon_group(ui, "Generate", |ui| {
                    if self.resin_generate.is_running() {
                        if ribbon_command(ui, "Cancel generate", false)
                            .on_hover_text("Stop support generation at the next layer or stage check.")
                            .clicked()
                        {
                            self.resin_generate.cancel();
                            self.state.status = "Cancelling support generation…".to_string();
                        }
                    } else if ribbon_command(ui, "Generate supports", false)
                        .on_hover_text("Place supports on islands and overhangs using the values on the right. No sizes are assumed.")
                        .clicked()
                    {
                        self.generate_resin_supports(false);
                    }
                    if ribbon_command(ui, "Optimize supports", false)
                        .on_hover_text("Run the holding-force optimizer. Requires a complete calibration profile.")
                        .clicked()
                    {
                        self.generate_resin_supports(true);
                    }
                });
                ribbon_group_separator(ui);
                ribbon_group(ui, "Edit", |ui| {
                    if ribbon_command(ui, "Direct edit", self.resin.tool == SupportEditTool::Direct)
                        .on_hover_text("Click empty space to add a support, drag a point to move it, press Delete to remove the selection.")
                        .clicked()
                    {
                        self.resin.tool = SupportEditTool::Direct;
                    }
                    if ribbon_command(ui, "Add", self.resin.tool == SupportEditTool::Add)
                        .on_hover_text("Clicks in the viewport add a support at the pointer.")
                        .clicked()
                    {
                        self.resin.tool = SupportEditTool::Add;
                    }
                    if ribbon_command(ui, "Move", self.resin.tool == SupportEditTool::Move)
                        .on_hover_text("Drag a support in the viewport to move it.")
                        .clicked()
                    {
                        self.resin.tool = SupportEditTool::Move;
                    }
                    if ribbon_command(ui, "Delete", self.resin.tool == SupportEditTool::Delete)
                        .on_hover_text("Click a support to delete it, or press Delete with a selection.")
                        .clicked()
                    {
                        self.resin.tool = SupportEditTool::Delete;
                    }
                    if ribbon_command(ui, "Undo", false)
                        .on_hover_text("Undo the last add, move, delete or paint stroke. Ctrl+Z also works.")
                        .clicked()
                    {
                        self.undo_resin();
                    }
                });
                ribbon_group_separator(ui);
                ribbon_group(ui, "Paint", |ui| {
                    let reason = resin_ui::paint_disabled_reason(&self.resin, &self.state.support);
                    for (tool, label, tip) in [
                        (
                            SupportEditTool::PaintSupport,
                            "Paint support",
                            "Left-drag on the part to mark faces that must get supports (green). Uses the brush radius and painted zone spacing on the right.",
                        ),
                        (
                            SupportEditTool::PaintBlock,
                            "Paint no-support",
                            "Left-drag on the part to mark faces that must never get an automatic support (red), such as a cosmetic face.",
                        ),
                        (SupportEditTool::ErasePaint, "Erase paint", "Left-drag on the part to clear paint."),
                    ] {
                        let response = ribbon_command(ui, label, self.resin.tool == tool);
                        let tip = match &reason {
                            Some(reason) => format!("{tip}\n\n{reason}"),
                            None => tip.to_string(),
                        };
                        if response.on_hover_text(tip).clicked() {
                            self.resin.tool = tool;
                            if let Some(reason) = &reason {
                                self.state.status = reason.clone();
                            }
                        }
                    }
                });
                ribbon_group_separator(ui);
                ribbon_group(ui, "View", |ui| {
                    for view in [SupportView::Top, SupportView::Front, SupportView::Side, SupportView::ThreeQuarter] {
                        let selected = self.resin_view3d.camera.matches_standard(view.standard());
                        if ribbon_command(ui, view.label(), selected).on_hover_text(view.caption()).clicked() {
                            self.set_resin_view(view);
                        }
                    }
                });
            }
            ModeTab::Slice => {
                ribbon_group(ui, "Slice", |ui| {
                    if ribbon_command(ui, "Slice", false)
                        .on_hover_text("Run the same slicer as `campanion resin`. Choose a sample or params .pm7m first.")
                        .clicked()
                    {
                        self.slice_resin();
                    }
                    if ribbon_command(ui, "Print settings…", false)
                        .on_hover_text("Choose a sample .pm7m. The same file `campanion resin --params-from` uses. No values are assumed.")
                        .clicked()
                    {
                        self.launch_dialog(DialogKind::ParamsFrom, None);
                    }
                    if ribbon_command(ui, "Layer up", false).clicked() {
                        let _ = self.state.step_layer(1);
                    }
                    if ribbon_command(ui, "Layer down", false).clicked() {
                        let _ = self.state.step_layer(-1);
                    }
                });
            }
            ModeTab::Export => {
                if self.state.workspace == Workspace::Resin {
                    ribbon_group(ui, "Export", |ui| {
                        if ribbon_command(ui, "Export .pm7m", false)
                            .on_hover_text("Write the sliced .pm7m, including supports and raft when they were generated.")
                            .clicked()
                        {
                            self.request_resin_export();
                        }
                    });
                } else if self.state.workspace == Workspace::Fdm {
                    ribbon_group(ui, "Export", |ui| {
                        if ribbon_command(ui, "Export File", false)
                            .on_hover_text("Write the sliced FDM G-code (same output as `campanion fff`).")
                            .clicked()
                        {
                            self.export_fdm();
                        }
                    });
                } else {
                    ribbon_group(ui, "Preview", |ui| {
                        if ribbon_command(ui, "Preview G-code", false).clicked() {
                            self.preview_gcode();
                        }
                    });
                    ribbon_group_separator(ui);
                    ribbon_group(ui, "Export", |ui| {
                        if ribbon_command(ui, "Export File", false).clicked() {
                            self.export_gcode();
                        }
                    });
                }
            }
            ModeTab::Run => {
                ribbon_group(ui, "Run", |ui| {
                    ui.add_enabled_ui(self.state.can_start(), |ui| {
                        if ribbon_command(ui, "Start", false).clicked() {
                            self.stream_start();
                        }
                    });
                    ui.add_enabled_ui(self.state.can_pause() || self.state.run == RunPhase::Paused, |ui| {
                        let label = if self.state.run == RunPhase::Paused { "Resume" } else { "Pause" };
                        if ribbon_command(ui, label, false).clicked() {
                            if self.state.run == RunPhase::Paused {
                                self.stream_resume();
                            } else {
                                self.stream_pause();
                            }
                        }
                    });
                });
            }
        }
    }

    fn add_session_tool(&mut self) {
        let kind = default_tool_kind(self.state.process, self.state.workspace);
        let id = crate::session::next_tool_id(&self.session.tools);
        self.session.tools.push(ToolDraft { id, name: String::new(), kind, size: String::new() });
        self.session.selected = Some(TreeSelection::Tool(self.session.tools.len() - 1));
        self.mark_dirty();
    }

    fn current_process_id(&self) -> Option<&str> {
        match self.state.process {
            Some(SubProcess::Laser) => Some("laser"),
            Some(SubProcess::Plasma) => Some("plasma"),
            Some(SubProcess::Waterjet) => Some("waterjet"),
            Some(SubProcess::OxyFuel) => Some("oxyfuel"),
            Some(SubProcess::WireEdm) => Some("wire_edm"),
            Some(SubProcess::Milling) => Some("milling"),
            Some(SubProcess::Routing) => Some("routing"),
            Some(SubProcess::Turning) => Some("turning"),
            Some(SubProcess::Sla | SubProcess::Fdm) | None => None,
        }
    }

    fn refresh_gcode_preview(&mut self) {
        if self.session.post_id.trim().is_empty() || self.document.is_none() {
            self.play_index = None;
            return;
        }
        self.preview_gcode();
    }

    fn rebuild_play_index(&mut self) {
        let (Some(scene), post) = (self.scene.as_ref(), self.session.post_id.trim()) else {
            self.play_index = None;
            return;
        };
        if post.is_empty() || self.state.gcode.is_empty() {
            self.play_index = None;
            return;
        }
        match play_index(scene, &self.state.gcode, post) {
            Ok(index) => self.play_index = Some(index),
            Err(_) => self.play_index = None,
        }
        self.apply_preview_speed();
    }

    fn apply_preview_speed(&mut self) {
        let Some(viewport) = self.viewport.as_mut() else {
            return;
        };
        let total = self.scene.as_ref().map(|scene| scene.total_length).unwrap_or(0.0);
        let base = (total / 10.0).max(1.0);
        viewport.playback.speed = base * f64::from(self.preview_speed_mult);
    }

    fn seek_playhead_fraction(&mut self, fraction: f64) {
        let Some(total) = self.scene.as_ref().map(|scene| scene.total_length) else {
            return;
        };
        if let Some(viewport) = self.viewport.as_mut() {
            viewport.playback.playing = false;
            viewport.playback.position = (total * fraction).clamp(0.0, total);
        }
    }

    fn seek_gcode_line(&mut self, line: usize) {
        let Some(position) = self.play_index.as_ref().and_then(|index| index.position_for_line(line)) else {
            return;
        };
        if let Some(viewport) = self.viewport.as_mut() {
            viewport.playback.playing = false;
            viewport.playback.position = position;
        }
    }

    fn current_gcode_line(&self) -> Option<usize> {
        let position = self.viewport.as_ref()?.playback.position;
        self.play_index.as_ref()?.line_at(position)
    }

    fn simulate_ribbon(&mut self, ui: &mut egui::Ui) {
        ribbon_group(ui, "Playback", |ui| {
            let playing = self.viewport.as_ref().is_some_and(|viewport| viewport.playback.playing);
            let label = if playing { "Pause" } else { "Play" };
            if ribbon_command(ui, label, playing).clicked() {
                let total = self.scene.as_ref().map(|scene| scene.total_length).unwrap_or(0.0);
                if let Some(viewport) = self.viewport.as_mut() {
                    if playing {
                        viewport.playback.playing = false;
                    } else {
                        if viewport.playback.position >= total {
                            viewport.playback.restart();
                        } else {
                            viewport.playback.playing = true;
                        }
                    }
                }
            }
            if ribbon_command(ui, "Restart", false).clicked()
                && let Some(viewport) = self.viewport.as_mut()
            {
                viewport.playback.restart();
            }
        });
        ribbon_group_separator(ui);
        ribbon_group(ui, "Preview speed", |ui| {
            ui.horizontal(|ui| {
                for speed in [0.25_f32, 0.5, 1.0, 2.0, 4.0] {
                    let selected = (self.preview_speed_mult - speed).abs() < 1e-6;
                    let label = if (speed - 1.0).abs() < 1e-6 { "1x".to_string() } else { format!("{speed}x") };
                    if ui.selectable_label(selected, label).clicked() {
                        self.preview_speed_mult = speed;
                        self.apply_preview_speed();
                    }
                }
            });
            ui.label(RichText::new("Preview only, not a machine rate.").color(theme::MUTED).size(10.0));
        });
        ribbon_group_separator(ui);
        ribbon_group(ui, "G-code", |ui| {
            if ribbon_command(ui, "Preview G-code", false).clicked() {
                self.preview_gcode();
            }
        });
    }

    fn simulate_right(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Simulate").strong().size(14.0));
        ui.add_space(4.0);
        if self.regen.stale {
            ui.label(RichText::new("Toolpaths are stale until regenerate finishes.").color(theme::OVERRIDE).size(12.0));
            ui.add_space(4.0);
        }
        if let Some(document) = self.document.as_ref() {
            ui.label(RichText::new(estimate_time(document).label()).size(12.0));
        } else {
            ui.label(RichText::new("Generate toolpaths to estimate time from entered feeds.").color(theme::MUTED).size(12.0));
        }
        ui.label(RichText::new("Cuts are cyan; rapids are grey. Time uses only feeds you entered.").color(theme::MUTED).size(11.0));
        ui.add_space(8.0);
        self.show_preflight_checks(ui);
        ui.add_space(8.0);
        ui.label(RichText::new("G-code").strong().size(13.0));
        ui.label(RichText::new("The current line follows the playhead. Click a line to jump.").color(theme::MUTED).size(11.0));
        ui.add_space(4.0);
        self.show_gcode_listing(ui);
    }

    fn show_preflight_checks(&mut self, ui: &mut egui::Ui) {
        let checks = session_checks(&self.session, self.document.as_ref(), Some(&self.profile_store), self.current_process_id());
        ui.label(RichText::new("Pre-flight checks").strong().size(13.0));
        if checks.is_empty() {
            ui.label(RichText::new("No issues. Export is allowed.").color(theme::START).size(12.0));
            return;
        }
        for item in &checks {
            let color = if item.blocks_export() { theme::OFF_BED } else { theme::OFF_SHEET };
            let prefix = if item.blocks_export() { "Error" } else { "Warning" };
            ui.label(RichText::new(format!("{prefix}: {}", item.message)).color(color).size(12.0));
        }
    }

    fn show_gcode_listing(&mut self, ui: &mut egui::Ui) {
        if self.state.gcode.is_empty() {
            ui.label(RichText::new("Preview G-code to link the listing to the playhead.").color(theme::MUTED).size(12.0));
            return;
        }
        let lines: Vec<String> =
            if let Some(index) = &self.play_index { index.lines.clone() } else { self.state.gcode.lines().map(str::to_string).collect() };
        let current = self.current_gcode_line();
        let mut clicked = None;
        egui::ScrollArea::vertical().id_salt("simulate-gcode").auto_shrink([false, false]).max_height(420.0).show(ui, |ui| {
            for (index, line) in lines.iter().enumerate() {
                let is_current = current == Some(index);
                let shown = if line.is_empty() { " ".to_string() } else { line.clone() };
                let text = format!("{:>4}  {shown}", index + 1);
                let mut rich = RichText::new(text).monospace().size(11.0);
                let rapid = self.play_index.as_ref().and_then(|play| play.spans.iter().find(|span| span.line == index).map(|span| span.rapid));
                if is_current {
                    rich = rich.color(Color32::WHITE).background_color(theme::ACCENT);
                } else if rapid == Some(true) {
                    rich = rich.color(theme::RAPID);
                } else if rapid == Some(false) {
                    rich = rich.color(theme::CUT);
                }
                let response = ui.add(egui::Label::new(rich).sense(egui::Sense::click()));
                if is_current {
                    response.scroll_to_me(Some(Align::Center));
                }
                if response.clicked() {
                    clicked = Some(index);
                }
            }
        });
        if let Some(line) = clicked {
            self.seek_gcode_line(line);
        }
    }

    fn add_session_operation(&mut self, kind: &str) {
        if !operations::kind_allowed(self.state.process, kind) {
            self.state.status = format!("`{kind}` is not a valid operation for the selected head");
            return;
        }
        let tool_id = self.session.tools.first().map(|tool| tool.id).unwrap_or(1);
        let stem = if kind == "profile" { "profile" } else { kind };
        let name = crate::session::next_operation_name(&self.session.operations, stem);
        self.session.operations.push(operations::new_operation_on_session(&self.session, name, kind, tool_id));
        self.session.selected = Some(TreeSelection::Operation(self.session.operations.len() - 1));
        self.mark_dirty();
    }

    fn add_operation_menu(&mut self, ui: &mut egui::Ui) {
        let kinds = operations::kinds_for_process(self.state.process);
        let mut chosen = None;
        egui::ComboBox::from_id_salt("add-operation").selected_text("Add Operation").show_ui(ui, |ui| {
            for (kind, label) in kinds {
                if ui.selectable_label(false, *label).clicked() {
                    chosen = Some(*kind);
                }
            }
        });
        if let Some(kind) = chosen {
            self.add_session_operation(kind);
        }
    }

    fn preview_banner(&mut self, ui: &mut egui::Ui) {
        egui::Panel::top("preview-banner").frame(bar_frame()).show(ui, |ui| {
            ui.set_height(22.0);
            ui.horizontal_centered(|ui| {
                ui.add_space(8.0);
                ui.label(RichText::new(GUI_PREVIEW_NOTICE).color(theme::OVERRIDE).size(12.0));
                ui.separator();
                ui.label(RichText::new(STREAM_HARDWARE_NOTICE).color(theme::OVERRIDE).size(12.0));
            });
        });
    }

    fn status_bar(&mut self, ui: &mut egui::Ui) {
        egui::Panel::bottom("status").frame(bar_frame()).show(ui, |ui| {
            ui.set_height(22.0);
            ui.horizontal_centered(|ui| {
                ui.add_space(8.0);
                ui.label(RichText::new(&self.state.status).color(theme::TEXT).size(12.0));
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    ui.add_space(8.0);
                    ui.label(RichText::new(format!("CAMpanion {}", env!("CARGO_PKG_VERSION"))).color(theme::MUTED).size(11.0));
                    ui.separator();
                    ui.label(RichText::new(format!("Units: {}", self.session.units)).color(theme::MUTED).size(11.0));
                    ui.separator();
                    ui.label(RichText::new(GUI_PREVIEW_NOTICE_SHORT).color(theme::OVERRIDE).size(11.0));
                });
            });
        });
    }

    fn timeline(&mut self, ui: &mut egui::Ui) {
        let ops_stage = self.stages.active_def(&DEFAULT_STAGE_SET).is_some_and(|stage| stage.id == "ops");
        egui::Panel::bottom("timeline").frame(panel_frame()).show(ui, |ui| {
            ui.set_height(148.0);
            ui.add_space(4.0);
            if ops_stage {
                self.ops_timeline(ui);
                return;
            }
            ui.label(RichText::new("Operation Timeline").color(theme::MUTED).size(12.0));
            let scene = self.scene.as_ref();
            let total = scene.map(|scene| scene.total_length).unwrap_or(0.0);
            if let Some(viewport) = self.viewport.as_mut() {
                ui.horizontal(|ui| {
                    let playing = viewport.playback.playing;
                    let label = if playing { "Pause" } else { "Play" };
                    if ui.button(label).clicked() {
                        if playing {
                            viewport.playback.playing = false;
                        } else if total > 0.0 {
                            if viewport.playback.position >= total {
                                viewport.playback.restart();
                            } else {
                                viewport.playback.playing = true;
                            }
                        }
                    }
                    if total > 0.0 {
                        let mut pos = viewport.playback.position;
                        if ui.add(egui::Slider::new(&mut pos, 0.0..=total).show_value(false)).changed() {
                            viewport.playback.position = pos;
                            viewport.playback.playing = false;
                        }
                        ui.label(RichText::new(format!("{pos:.1} / {total:.1} mm")).color(theme::MUTED).size(11.0));
                    } else {
                        ui.label(RichText::new("No toolpath loaded").color(theme::MUTED).size(11.0));
                    }
                });
                draw_timeline_segments(ui, scene, viewport.playback.position, total);
            } else {
                ui.label(RichText::new("Load an IR file to see operation segments, rapids and the playhead.").color(theme::MUTED).size(12.0));
                let _ = ui.allocate_exact_size(Vec2::new(ui.available_width(), 22.0), egui::Sense::hover());
            }
            ui.add_space(4.0);
            if let Some(position) = sample_path::show_rail(ui, &self.sample_path, self.scrub) {
                self.scrub.seek(&self.sample_path, position);
            }
        });
    }

    fn body(&mut self, ui: &mut egui::Ui) {
        if !self.show_legacy_stage_tabs && !self.stage_reuses_legacy_panels() {
            let stage_id = self.stages.active_def(&DEFAULT_STAGE_SET).map(|stage| stage.id).unwrap_or("");
            if stage_id == "parts" {
                self.parts_body(ui);
                return;
            }
            if stage_id == "ops" {
                self.ops_body(ui);
                return;
            }
            self.stage_shell_body(ui);
            return;
        }
        let fdm_export = self.state.workspace == Workspace::Fdm && self.state.tab == ModeTab::Export;
        let show_tree = self.state.show_tree
            && self.state.tab != ModeTab::Run
            && self.state.tab != ModeTab::Slice
            && self.state.tab != ModeTab::Simulate
            && !fdm_export;
        let show_props = self.state.show_properties && self.state.tab != ModeTab::Slice && !fdm_export;
        if show_tree {
            egui::Panel::left("tree").resizable(true).default_size(240.0).frame(panel_frame()).show(ui, |ui| {
                self.process_tree(ui);
            });
        }
        if show_props {
            let props_width =
                if self.state.tab == ModeTab::Simulate || (self.state.workspace == Workspace::Resin && self.state.tab == ModeTab::Supports) {
                    340.0
                } else {
                    280.0
                };
            egui::Panel::right("props").resizable(true).default_size(props_width).frame(panel_frame()).show(ui, |ui| {
                egui::ScrollArea::vertical().id_salt("props-scroll").auto_shrink([false, false]).show(ui, |ui| match self.state.tab {
                    ModeTab::Run => self.run_right(ui),
                    ModeTab::Export if self.state.workspace == Workspace::Resin => self.resin_export_properties(ui),
                    ModeTab::Export => self.export_form(ui),
                    ModeTab::Simulate => self.simulate_right(ui),
                    ModeTab::Orient => self.orient_properties(ui),
                    ModeTab::Supports => self.supports_properties(ui),
                    _ => self.default_properties(ui),
                });
            });
        }
        if self.state.tab == ModeTab::Run {
            egui::Panel::left("run-left").resizable(true).default_size(230.0).frame(panel_frame()).show(ui, |ui| {
                egui::ScrollArea::vertical().id_salt("run-left-scroll").auto_shrink([false, false]).show(ui, |ui| {
                    self.run_left(ui);
                });
            });
        }
        egui::CentralPanel::default().frame(egui::Frame::new().fill(theme::WINDOW).inner_margin(8.0)).show(ui, |ui| {
            if self.stage_reuses_legacy_panels() && !self.show_legacy_stage_tabs {
                self.legacy_stage_center(ui);
            } else {
                self.split_workspace(ui);
            }
        });
    }

    /// Export and Run fill the center with the panels those tabs already had.
    fn legacy_stage_center(&mut self, ui: &mut egui::Ui) {
        match self.state.tab {
            ModeTab::Export => self.legacy_workspace_body(ui),
            ModeTab::Run => self.viewport_panel(ui, "Simulation / Run View"),
            _ => self.viewport_panel(ui, "Viewport"),
        }
    }

    /// Central area while the old stage tabs are hidden: tree, properties, and the 50/50 split.
    fn stage_shell_body(&mut self, ui: &mut egui::Ui) {
        if self.state.show_tree {
            egui::Panel::left("tree").resizable(true).default_size(240.0).frame(panel_frame()).show(ui, |ui| {
                self.process_tree(ui);
            });
        }
        if self.state.show_properties {
            egui::Panel::right("props").resizable(true).default_size(280.0).frame(panel_frame()).show(ui, |ui| {
                egui::ScrollArea::vertical().id_salt("props-scroll").auto_shrink([false, false]).show(ui, |ui| {
                    self.default_properties(ui);
                });
            });
        }
        egui::CentralPanel::default().frame(egui::Frame::new().fill(theme::WINDOW).inner_margin(8.0)).show(ui, |ui| {
            self.split_workspace(ui);
        });
    }

    /// Left menu box and right viewport, even split until the divider is dragged.
    fn split_workspace(&mut self, ui: &mut egui::Ui) {
        let total = ui.available_width().max(1.0);
        let height = ui.available_height().max(1.0);
        let gap = 6.0;
        let fraction = self.split_fraction.clamp(0.2, 0.8);
        let left_w = ((total - gap) * fraction).clamp(160.0, (total - gap - 160.0).max(160.0));
        ui.horizontal(|ui| {
            ui.allocate_ui_with_layout(Vec2::new(left_w, height), Layout::top_down(Align::Min), |ui| {
                self.stage_menu_box(ui);
            });
            let (rect, response) = ui.allocate_exact_size(Vec2::new(gap, height), egui::Sense::drag());
            let color = if response.hovered() || response.dragged() { theme::ACCENT } else { theme::BORDER };
            ui.painter().rect_filled(rect, 2.0, color);
            if response.dragged() {
                let next = (left_w + response.drag_delta().x) / (total - gap);
                self.split_fraction = next.clamp(0.2, 0.8);
            }
            let right_w = (total - left_w - gap).max(1.0);
            ui.allocate_ui_with_layout(Vec2::new(right_w, height), Layout::top_down(Align::Min), |ui| {
                self.workspace_center(ui);
            });
        });
    }

    fn workspace_center(&mut self, ui: &mut egui::Ui) {
        // The right half is the viewport. Stage tabs that already draw their own center keep that
        // center under the viewport so those controls stay on screen.
        // New Job and the other old-tab centers stay implemented and show only with the legacy switch.
        if self.show_legacy_stage_tabs && self.legacy_center_under_viewport() {
            let height = ui.available_height().max(1.0);
            let view_h = (height * 0.55).clamp(180.0, height);
            ui.allocate_ui_with_layout(Vec2::new(ui.available_width(), view_h), Layout::top_down(Align::Min), |ui| {
                self.show_viewport(ui, "Viewport");
            });
            egui::ScrollArea::vertical().id_salt("legacy-center-scroll").auto_shrink([false, false]).show(ui, |ui| {
                self.legacy_workspace_body(ui);
            });
        } else {
            self.show_viewport(ui, "Viewport");
        }
    }

    /// True when the existing stage tab draws something other than the shared viewport.
    fn legacy_center_under_viewport(&self) -> bool {
        matches!(self.state.tab, ModeTab::Process | ModeTab::Slice | ModeTab::Export | ModeTab::Supports | ModeTab::Orient)
    }

    fn legacy_workspace_body(&mut self, ui: &mut egui::Ui) {
        match self.state.tab {
            ModeTab::Process => self.process_tab(ui),
            ModeTab::Slice if self.state.workspace == Workspace::Fdm => self.fdm_slice_tab(ui),
            ModeTab::Slice if self.state.workspace == Workspace::Resin => self.slice_tab(ui),
            ModeTab::Export if self.state.workspace == Workspace::Resin => self.resin_export_center(ui),
            ModeTab::Export if self.state.workspace == Workspace::Fdm => self.fdm_export_center(ui),
            ModeTab::Export => self.cutting_export_center(ui),
            ModeTab::Simulate => self.viewport_panel(ui, "Simulate"),
            ModeTab::Supports => self.supports_center(ui),
            ModeTab::Orient if self.state.workspace == Workspace::Resin || self.state.workspace == Workspace::Fdm => self.orient_center(ui),
            ModeTab::Run => self.viewport_panel(ui, "Simulation / Run View"),
            _ => self.viewport_panel(ui, "Viewport"),
        }
    }

    /// Placeholder stage tabs and the toolbar that belongs only to the active stage.
    /// Drawn as its own bar only while the old tab row is also on screen.
    fn stage_shell_bar(&mut self, ui: &mut egui::Ui) {
        egui::Panel::top("stage-shell").frame(bar_frame()).show(ui, |ui| {
            ui.set_height(74.0);
            ui.horizontal(|ui| {
                ui.set_height(30.0);
                self.stage_shell_tabs(ui);
            });
            ui.separator();
            ui.horizontal(|ui| {
                ui.set_height(32.0);
                self.stage_shell_toolbar(ui);
            });
        });
    }

    fn stage_shell_tabs(&mut self, ui: &mut egui::Ui) {
        let active = self.stages.active();
        for (index, stage) in DEFAULT_STAGE_SET.stages.iter().enumerate() {
            let selected = index == active;
            let text = if selected {
                RichText::new(stage.label).strong().size(14.0).color(Color32::WHITE)
            } else {
                RichText::new(stage.label).size(14.0).color(theme::MUTED)
            };
            let button = if selected { egui::Button::new(text).fill(theme::ACCENT) } else { egui::Button::new(text).fill(Color32::TRANSPARENT) };
            if ui.add(button).clicked() {
                let _ = self.stages.activate(index);
                self.mirror_stage_tab();
            }
        }
    }

    /// True when the visible stage should draw the old Export or Run command groups and panels.
    fn stage_reuses_legacy_panels(&self) -> bool {
        let Some(stage) = self.stages.active_def(&DEFAULT_STAGE_SET) else {
            return false;
        };
        if crate::stage_shell::legacy_tab_id(stage.id).is_some() {
            return true;
        }
        stage.id == "simulation" && self.ops_job.plan_ready && !self.ops_job.plan_stale
    }

    /// Keep `state.tab` aligned with Export and Run so their existing panels and refusals run.
    /// Other stages leave Job, Setup, Operations, and Simulate untouched unless we just left Export or Run.
    fn mirror_stage_tab(&mut self) {
        if self.show_legacy_stage_tabs {
            return;
        }
        let stage_id = self.stages.active_def(&DEFAULT_STAGE_SET).map(|stage| stage.id).unwrap_or("");
        match crate::stage_shell::legacy_tab_id(stage_id) {
            Some("export") => {
                let _ = self.state.set_tab(ModeTab::Export);
            }
            Some("run") => {
                let _ = self.state.set_tab(ModeTab::Run);
            }
            _ if stage_id == "simulation"
                && self.ops_job.plan_ready
                && !self.ops_job.plan_stale
                && self.state.workspace.has_tab(ModeTab::Simulate) =>
            {
                let _ = self.state.set_tab(ModeTab::Simulate);
            }
            _ => {
                if matches!(self.state.tab, ModeTab::Export | ModeTab::Run)
                    && let Some(landing) = self.state.workspace.tabs().first()
                {
                    let _ = self.state.set_tab(*landing);
                }
            }
        }
    }

    /// Select the Export stage and the legacy Export tab together.
    fn focus_export_stage(&mut self) {
        let _ = self.state.set_tab(ModeTab::Export);
        if self.show_legacy_stage_tabs {
            return;
        }
        if let Some(index) = DEFAULT_STAGE_SET.stages.iter().position(|stage| stage.id == "export") {
            let _ = self.stages.activate(index);
        }
    }

    /// Move the tab the user can see. Hidden legacy tabs stay put unless that row is switched on.
    fn step_visible_tab(&mut self, delta: i32) {
        if self.show_legacy_stage_tabs {
            if delta < 0 {
                self.state.prev_tab();
            } else {
                self.state.next_tab();
            }
            return;
        }
        let len = DEFAULT_STAGE_SET.stages.len();
        if len == 0 {
            return;
        }
        let current = self.stages.active();
        let next = if delta < 0 { (current + len - 1) % len } else { (current + 1) % len };
        let _ = self.stages.activate(next);
        self.mirror_stage_tab();
    }

    fn parts_toolbar(&mut self, ui: &mut egui::Ui) {
        if ui.button("Import").clicked() {
            self.request_import();
            self.ops_job.note_edit();
        }
        if ui.button("Place").clicked() {
            self.scaffold_notice = match setup::place_at_origin(&mut self.session) {
                Ok(text) => text,
                Err(err) => err,
            };
            self.ops_job.note_edit();
        }
        if ui.button("Orient").clicked() {
            if setup::linked_copy_blocks_tilt(&self.session) {
                self.scaffold_notice = "A linked copy can spin flat. Split and tilt to tip it off the bed.".to_string();
            } else {
                self.scaffold_notice = match setup::rotate_targets(&mut self.session, "90") {
                    Ok(text) => text,
                    Err(err) => err,
                };
                self.ops_job.note_edit();
            }
        }
        if ui.button("Duplicate").clicked() {
            self.scaffold_notice = match setup::linked_copy(&mut self.session) {
                Ok(text) => text,
                Err(err) => err,
            };
            self.ops_job.note_edit();
        }
        if ui.button("Split").clicked() {
            self.scaffold_notice = match setup::split_instance(&mut self.session) {
                Ok(text) => text,
                Err(err) => err,
            };
            self.ops_job.note_edit();
        }
        ui.label("Gap");
        ui.add(egui::TextEdit::singleline(&mut self.nest_gap).desired_width(48.0).hint_text("blank"));
        if ui.button("Nest").clicked() {
            self.scaffold_notice = if let Some(reason) = setup::nest_gap_refusal(&self.nest_gap) {
                reason.to_string()
            } else {
                let width = setup::sheet_bounds(&self.session).ok().flatten().map(|bounds| bounds[2]);
                match setup::arrange(&mut self.session, &self.nest_gap, width) {
                    Ok(text) => text,
                    Err(err) => err,
                }
            };
            self.ops_job.note_edit();
        }
        if ui.button("Delete from job").clicked() {
            self.delete_part_from_job();
        }
        if ui.button("Fit").clicked() {
            if let Some(viewport) = &mut self.viewport {
                viewport.fitted = false;
                viewport.user_adjusted = false;
            }
            self.scaffold_notice = "Camera fit on the next frame.".to_string();
        }
        if !self.scaffold_notice.is_empty() {
            ui.label(RichText::new(&self.scaffold_notice).color(theme::OVERRIDE).size(11.0));
        }
    }

    fn delete_part_from_job(&mut self) {
        let Some((part, inst)) = (match self.session.selected {
            Some(TreeSelection::Instance(part, inst)) => Some((part, Some(inst))),
            Some(TreeSelection::Part(part)) => Some((part, None)),
            _ => self.session.parts.first().map(|_| (0usize, None)),
        }) else {
            self.scaffold_notice = "Import a part on the Parts tab first.".to_string();
            return;
        };
        if part >= self.session.parts.len() {
            return;
        }
        if let Some(inst) = inst
            && self.session.parts[part].instances.len() > 1
            && inst < self.session.parts[part].instances.len()
        {
            self.session.parts[part].instances.remove(inst);
            self.scaffold_notice = "Removed that instance from the job. The file was kept.".to_string();
        } else {
            self.session.parts.remove(part);
            self.scaffold_notice = "Removed that part from the job. The file was kept.".to_string();
        }
        self.session.selected = None;
        self.session.dirty = true;
        self.ops_job.note_edit();
    }

    fn parts_body(&mut self, ui: &mut egui::Ui) {
        egui::CentralPanel::default().frame(egui::Frame::new().fill(theme::WINDOW).inner_margin(8.0)).show(ui, |ui| {
            self.show_viewport(ui, "Parts");
            ui.add_space(6.0);
            ui.label(self.part_card_text());
        });
    }

    fn part_card_text(&self) -> String {
        let Some((part, inst)) = self.selected_part_instance() else {
            return "No part yet. Import on this tab.".to_string();
        };
        let item = &self.session.parts[part];
        let source = item.source_path.as_ref().map(|path| path.display().to_string()).unwrap_or_else(|| "no file".to_string());
        let linked = if item.instances.len() > 1 { format!(" linked to: {}", item.id) } else { String::new() };
        format!("{}  {source}  instances {}  instance {}{linked}", item.id, item.instances.len(), item.instances[inst].id)
    }

    fn selected_part_instance(&self) -> Option<(usize, usize)> {
        match self.session.selected {
            Some(TreeSelection::Instance(part, inst)) if self.session.parts.get(part).and_then(|item| item.instances.get(inst)).is_some() => {
                Some((part, inst))
            }
            Some(TreeSelection::Part(part)) if self.session.parts.get(part).is_some_and(|item| !item.instances.is_empty()) => Some((part, 0)),
            _ if self.session.parts.first().is_some_and(|item| !item.instances.is_empty()) => Some((0, 0)),
            _ => None,
        }
    }

    fn ops_toolbar(&mut self, ui: &mut egui::Ui) {
        let processes = {
            let id = self.session.machine_profile.clone();
            crate::ops_model::processes_for_heads(self.library.record_mut(&id).model.heads)
        };
        if processes.is_empty() {
            ui.label(RichText::new("Check a head in Edit machine setup before adding an op.").color(theme::MUTED).size(12.0));
        } else if processes.len() == 1 {
            let process = processes[0];
            if ui.button(format!("Add {} op", process.label())).clicked() {
                self.add_ops_op(process);
            }
            ui.label(RichText::new(format!("Process: {} (from the only equipped head)", process.label())).size(11.0));
        } else {
            let first = processes[0];
            let picked = self.ops_job.picked.unwrap_or(first);
            egui::ComboBox::from_id_salt("ops-process").selected_text(picked.label()).show_ui(ui, |ui| {
                for process in processes {
                    if ui.selectable_label(self.ops_job.picked == Some(process), process.label()).clicked() {
                        self.ops_job.picked = Some(process);
                    }
                }
            });
            let process = self.ops_job.picked.unwrap_or(first);
            if ui.button("Add op").clicked() {
                self.add_ops_op(process);
            }
        }
        if let Some(index) = self.ops_job.selected {
            let kinds: Vec<(&'static str, &'static str)> = self.ops_job.ops.get(index).map(|op| op.process.kinds().to_vec()).unwrap_or_default();
            let mut chosen = None;
            for (kind, label) in kinds {
                if ui.button(label).clicked() {
                    chosen = Some((kind, label));
                }
            }
            if let Some((kind, label)) = chosen
                && let Some(op) = self.ops_job.ops.get_mut(index)
            {
                op.kind = kind.to_string();
                op.name = format!("{} {label}", op.process.label());
                self.ops_job.note_edit();
            }
        }
        if ui.button("Plan").clicked() {
            match self.ops_job.plan() {
                Ok(()) => {
                    self.scaffold_notice = "Plan is current. Simulation plays it. Export posts it after preflight.".to_string();
                }
                Err(reasons) => self.scaffold_notice = reasons.join("; "),
            }
        }
        if self.ops_job.plan_stale {
            ui.label(RichText::new("stale, re-plan").color(theme::OVERRIDE).size(12.0));
        }
        if !self.scaffold_notice.is_empty() {
            ui.label(RichText::new(&self.scaffold_notice).color(theme::MUTED).size(11.0));
        }
    }

    fn add_ops_op(&mut self, process: crate::ops_model::HeadProcess) {
        let kind = process.kinds().first().map(|(id, _)| *id).unwrap_or("profile");
        let part = self.selected_part_instance().map(|(index, _)| self.session.parts[index].id.clone()).unwrap_or_default();
        self.ops_job.add_op(crate::ops_model::OpsOp::new(process, kind, &part));
    }

    fn ops_body(&mut self, ui: &mut egui::Ui) {
        if !self.ops_job.ops.is_empty() {
            egui::Panel::left("ops-list").resizable(true).default_size(240.0).frame(panel_frame()).show(ui, |ui| {
                ui.label(RichText::new("Ops").strong().size(14.0));
                let count = self.ops_job.ops.len();
                for index in 0..count {
                    let name = self.ops_job.ops[index].name.clone();
                    let process = self.ops_job.ops[index].process.label();
                    let selected = self.ops_job.selected == Some(index);
                    if ui.selectable_label(selected, format!("{name} ({process})")).clicked() {
                        self.ops_job.selected = Some(index);
                    }
                    ui.horizontal(|ui| {
                        if ui.button("Up").clicked() && index > 0 {
                            let _ = self.ops_job.reorder_op(index, index - 1);
                        }
                        if ui.button("Down").clicked() && index + 1 < count {
                            let _ = self.ops_job.reorder_op(index, index + 1);
                        }
                    });
                }
            });
        }
        egui::Panel::right("ops-rules").resizable(true).default_size(280.0).frame(panel_frame()).show(ui, |ui| {
            self.ops_rules(ui);
        });
        egui::CentralPanel::default().frame(egui::Frame::new().fill(theme::WINDOW).inner_margin(8.0)).show(ui, |ui| {
            self.show_viewport(ui, "Ops");
            ui.label(RichText::new("Plan sends this list to Simulation, then Export runs preflight.").color(theme::MUTED).size(12.0));
        });
    }

    fn ops_rules(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Rules").strong().size(14.0));
        let Some(index) = self.ops_job.selected else {
            ui.label(RichText::new("Select an op.").color(theme::MUTED).size(12.0));
            return;
        };
        if index >= self.ops_job.ops.len() {
            return;
        }
        let process = self.ops_job.ops[index].process;
        ui.label(process.label());
        let changed =
            ui.add(egui::TextEdit::singleline(&mut self.ops_job.ops[index].cut_feed).desired_width(100.0).hint_text("feed, blank")).changed()
                | ui.add(egui::TextEdit::singleline(&mut self.ops_job.ops[index].depth).desired_width(100.0).hint_text("depth, blank")).changed();
        if process == crate::ops_model::HeadProcess::Mill {
            let wall = ui
                .add(egui::TextEdit::singleline(&mut self.ops_job.ops[index].stock_wall).desired_width(100.0).hint_text("wall stock, blank"))
                .changed();
            let floor = ui
                .add(egui::TextEdit::singleline(&mut self.ops_job.ops[index].stock_floor).desired_width(100.0).hint_text("floor stock, blank"))
                .changed();
            if wall || floor {
                self.ops_job.note_edit();
            }
        }
        if process == crate::ops_model::HeadProcess::Fdm {
            let layer = ui
                .add(egui::TextEdit::singleline(&mut self.ops_job.ops[index].layer_height).desired_width(100.0).hint_text("layer height, blank"))
                .changed();
            ui.label("Roughing flow %");
            let flow =
                ui.add(egui::TextEdit::singleline(&mut self.ops_job.ops[index].flow_percent).desired_width(100.0).hint_text("blank")).changed();
            ui.label(RichText::new(crate::ops_model::FDM_ROUGHING_FLOW_HINT).color(theme::MUTED).size(11.0));
            if layer || flow {
                self.ops_job.note_edit();
            }
        }
        if changed {
            self.ops_job.note_edit();
        }
        let reasons = self.ops_job.refusals();
        for reason in reasons {
            ui.label(RichText::new(reason).color(theme::OVERRIDE).size(11.0));
        }
    }

    fn ops_timeline(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Process blocks").size(12.0));
        if self.ops_job.blocks.is_empty() {
            ui.label(RichText::new("Add an op to start a block.").color(theme::MUTED).size(12.0));
            return;
        }
        let count = self.ops_job.blocks.len();
        let words: Vec<(String, String)> =
            self.ops_job.ops.iter().map(|op| (op.process.label().to_string(), op.process.count_word().to_string())).collect();
        let labels: Vec<(String, String)> = self
            .ops_job
            .blocks
            .iter()
            .map(|block| words.get(block.op_index).cloned().unwrap_or_else(|| ("Op".to_string(), "count".to_string())))
            .collect();
        let mut edited = false;
        let mut earlier = None;
        let mut later = None;
        for (index, (process, word)) in labels.iter().enumerate() {
            ui.horizontal(|ui| {
                ui.label(format!("{process} {word}"));
                if ui.add(egui::TextEdit::singleline(&mut self.ops_job.blocks[index].count).desired_width(48.0).hint_text("blank")).changed() {
                    edited = true;
                }
                if ui.button("Earlier").clicked() && index > 0 {
                    earlier = Some(index);
                }
                if ui.button("Later").clicked() && index + 1 < count {
                    later = Some(index);
                }
            });
        }
        if edited {
            self.ops_job.note_edit();
        }
        if let Some(index) = earlier {
            self.scaffold_notice = self.ops_job.reorder_block(index, index - 1).map(|()| "Block moved.".to_string()).unwrap_or_else(|err| err);
        }
        if let Some(index) = later {
            self.scaffold_notice = self.ops_job.reorder_block(index, index + 1).map(|()| "Block moved.".to_string()).unwrap_or_else(|err| err);
        }
        if ui.button("Add block").clicked()
            && let Some(index) = self.ops_job.selected
        {
            let _ = self.ops_job.add_block(index);
        }
    }

    fn stage_shell_toolbar(&mut self, ui: &mut egui::Ui) {
        let stage_id = self.stages.active_def(&DEFAULT_STAGE_SET).map(|stage| stage.id).unwrap_or("");
        if stage_id == "parts" {
            self.parts_toolbar(ui);
            return;
        }
        if stage_id == "ops" {
            self.ops_toolbar(ui);
            return;
        }
        let items = self.stages.active_def(&DEFAULT_STAGE_SET).map(|stage| stage.toolbar_items).unwrap_or(&[]);
        let clicks: Vec<(&'static str, &'static str)> = items.iter().map(|item| (stage_id, *item)).collect();
        let mut chosen = None;
        for (id, item) in clicks {
            if ui.button(item).clicked() {
                chosen = Some((id, item));
            }
        }
        if let Some((id, item)) = chosen {
            self.stage_toolbar_action(id, item);
        }
    }

    /// Left half of the central split. Tooling fills it; the other stages leave it labeled and empty.
    fn stage_menu_box(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical().id_salt("stage-menu-scroll").auto_shrink([false, false]).show(ui, |ui| {
            ui.label(RichText::new("Menu").strong().size(14.0));
            ui.label(RichText::new("Placeholder panel").color(theme::MUTED).size(11.0));
            let active = self.stages.active_def(&DEFAULT_STAGE_SET);
            let label = active.map(|stage| stage.label).unwrap_or("Stage");
            ui.label(RichText::new(label).size(12.0));
            ui.separator();
            if active.is_some_and(|stage| stage.id == "tooling") {
                self.tooling_menu(ui);
            } else if active.is_some_and(|stage| stage.id == "material") {
                self.material_menu(ui);
            } else {
                let note = match active.map(|stage| stage.id) {
                    Some("parts") => "Parts placement and nesting - coming next",
                    Some("ops") => "Operations timeline - coming next",
                    Some("simulation") => "Simulation - coming next",
                    _ => "Empty. Filled in later.",
                };
                ui.label(RichText::new(note).color(theme::MUTED).size(12.0));
            }
        });
    }

    fn tooling_menu(&mut self, ui: &mut egui::Ui) {
        let machine_id = self.session.machine_profile.clone();
        if let Err(err) = self.library.sync_tools(&machine_id) {
            ui.label(RichText::new(err).color(theme::OVERRIDE).size(11.0));
        }
        let type_label = self.library.type_label(&machine_id);
        let shown = if !type_label.is_empty() {
            type_label
        } else if machine_id.is_empty() {
            "no machine selected. Choose a machine, then set the type in Edit machine setup.".to_string()
        } else {
            "not set yet. Choose it in Edit machine setup.".to_string()
        };
        ui.label(RichText::new(format!("Machine type: {shown}")).size(12.0));
        self.units_picker(ui);
        let heading = if machine_id.is_empty() { "Tool table — no machine selected".to_string() } else { format!("Tool table — {machine_id}") };
        ui.label(RichText::new(heading).strong().size(12.0));
        let single = self.library.record_mut(&machine_id).model.multi_tool();
        ui.label(
            RichText::new(if single {
                "Multi-tool system is on."
            } else {
                "Single tool. A changer, a second carriage, a swappable node, or material switching allows more."
            })
            .color(theme::MUTED)
            .size(11.0),
        );
        let rows: Vec<(u32, String)> = self.library.visible_tools(&machine_id).iter().map(|row| (row.number, row.label())).collect();
        if rows.is_empty() {
            ui.label(RichText::new("No active tools. Reset or a blank capacity can hide every row.").color(theme::MUTED).size(12.0));
        }
        for (number, label) in rows {
            if ui.button(label).clicked() {
                self.editing_tool = Some(number);
            }
        }
        ui.add_space(6.0);
        ui.horizontal_wrapped(|ui| {
            if ui.button("Load").clicked() {
                self.import_clash = false;
                self.import_text.clear();
                self.import_open = true;
            }
            if ui.button("View Saved Presets").clicked() {
                self.preset_browser = true;
            }
            if ui.button("Save as Preset").clicked() {
                self.save_tool_preset(&machine_id);
            }
            if ui.button("Reset").clicked() {
                self.tool_reset_confirm = true;
            }
            if ui.button("Renumber").clicked() {
                self.renumber_confirm = true;
            }
        });
        if !self.scaffold_notice.is_empty() {
            ui.add_space(6.0);
            ui.label(RichText::new(&self.scaffold_notice).color(theme::OVERRIDE).size(12.0));
        }
    }

    fn stage_toolbar_action(&mut self, stage_id: &str, item: &str) {
        let machine_id = self.session.machine_profile.clone();
        match (stage_id, item) {
            ("tooling", "Load") | ("material", "Load") => {
                self.import_clash = false;
                self.import_text.clear();
                self.import_open = true;
            }
            (_, "View Saved Presets") => self.preset_browser = true,
            ("tooling", "Save as Preset") => self.save_tool_preset(&machine_id),
            ("tooling", "Reset") => self.tool_reset_confirm = true,
            ("material", "Confirm review") => {
                if let Some(applied) = self.library.record_mut(&machine_id).applied_tools.as_mut() {
                    applied.needs_review = false;
                    applied.review_diffs.clear();
                }
                self.scaffold_notice = "Review confirmed.".to_string();
            }
            _ => self.scaffold_notice = item.to_string(),
        }
    }

    fn material_menu(&mut self, ui: &mut egui::Ui) {
        let machine_id = self.session.machine_profile.clone();
        let record = self.library.record_mut(&machine_id);
        let equipped = hotend_signature(&record.tools);
        let selected = record.applied_tools.as_ref().map(|applied| applied.source_name.clone()).unwrap_or_default();
        let pick = crate::machine_ui::material_form(ui, &record.model, &mut record.materials, &record.profiles, equipped.as_ref(), &selected);
        if let Some(pick) = pick {
            self.apply_matched_preset(&machine_id, pick);
        }
        let record = self.library.record_mut(&machine_id);
        if record.applied_tools.as_ref().is_some_and(|applied| applied.needs_review) {
            let diffs = record.applied_tools.as_ref().map(|applied| applied.review_diffs.join(", ")).unwrap_or_default();
            ui.label(RichText::new(format!("Needs review: {diffs}. The job is refused until you confirm.")).color(theme::OVERRIDE).size(12.0));
            if ui.button("Confirm review").clicked()
                && let Some(applied) = record.applied_tools.as_mut()
            {
                applied.needs_review = false;
            }
        }
    }

    fn apply_matched_preset(&mut self, machine_id: &str, pick: crate::presets::PresetPick) {
        let Some(profile) = self.library.record_mut(machine_id).profiles.get(crate::presets::ProfileKind::MaterialProfile, &pick.name).cloned()
        else {
            self.scaffold_notice = format!("no profile named {}", pick.name);
            return;
        };
        let (needs_review, diffs) = crate::presets::review_state(&pick.class);
        let mut copy = crate::presets::AppliedCopy::from_profile(&profile);
        copy.needs_review = needs_review;
        copy.review_diffs = diffs;
        self.library.record_mut(machine_id).applied_tools = Some(copy);
        self.scaffold_notice = if needs_review {
            format!("Applied {}. Review the differences before the job can run.", pick.name)
        } else {
            format!("Applied {}.", pick.name)
        };
    }

    fn save_tool_preset(&mut self, machine_id: &str) {
        let mut body = serde_json::Map::new();
        let names: Vec<String> = self.library.visible_tools(machine_id).iter().map(|row| row.label()).collect();
        body.insert("tools".to_string(), serde_json::Value::Array(names.into_iter().map(serde_json::Value::String).collect()));
        let saved = self.library.record_mut(machine_id).profiles.save(crate::presets::ProfileKind::ToolPreset, "Saved tool table", body);
        self.scaffold_notice = match saved {
            Ok(()) => "Saved tool table preset.".to_string(),
            Err(err) => err,
        };
    }

    fn scaffold_dialogs(&mut self, ctx: &egui::Context) {
        let machine_id = self.session.machine_profile.clone();
        self.machine_setup_dialog(ctx, &machine_id);
        self.tool_dialogs(ctx, &machine_id);
    }

    fn machine_setup_dialog(&mut self, ctx: &egui::Context, machine_id: &str) {
        if !self.machine_setup_open {
            return;
        }
        let mut open = true;
        egui::Window::new("Machine setup").open(&mut open).collapsible(false).resizable(true).vscroll(true).show(ctx, |ui| {
            ui.label(RichText::new("One-time machine setup. Not a stage tab.").color(theme::MUTED).size(11.0));
            let missing = self.library.setup(machine_id).missing_fields();
            if missing.is_empty() {
                ui.label(RichText::new("Text fields are filled in. Other limits may still be blank.").color(theme::TEXT).size(12.0));
            } else {
                ui.label(RichText::new("Setup incomplete. No values are filled in.").color(theme::OVERRIDE).size(12.0));
                ui.label(RichText::new(format!("Missing: {}", missing.join(", "))).color(theme::MUTED).size(11.0));
            }
            ui.add_space(6.0);
            self.setup_field(ui, "Footprint", SetupField::Footprint);
            self.setup_field(ui, "Build area", SetupField::BuildArea);
            self.setup_field(ui, "Post processor", SetupField::Post);
            self.setup_field(ui, "Firmware", SetupField::Firmware);
            ui.separator();
            crate::machine_ui::model_form(ui, &mut self.library.record_mut(machine_id).model);
            ui.separator();
            ui.label(RichText::new("Profiles").strong());
            if ui.button("Duplicate setup").clicked() {
                self.duplicate_setup(machine_id);
            }
            if ui.button("Export setup JSON").clicked() {
                self.export_setup(machine_id);
            }
            if ui.button("Import profile JSON").clicked() {
                self.import_open = true;
            }
            if let Some(refusal) = tool_table::preflight_refusal(self.library.record_mut(machine_id)) {
                ui.label(RichText::new(format!("Pre-flight: {refusal}")).color(theme::OVERRIDE).size(11.0));
            }
        });
        self.machine_setup_open = open;
    }

    fn tool_dialogs(&mut self, ctx: &egui::Context, machine_id: &str) {
        if self.tool_reset_confirm {
            let mut open = true;
            egui::Window::new("Reset tool table").open(&mut open).collapsible(false).resizable(false).show(ctx, |ui| {
                ui.label(tool_table::RESET_CONFIRM);
                ui.horizontal(|ui| {
                    if ui.button("Clear").clicked() {
                        self.library.reset_tools(machine_id);
                        self.scaffold_notice = "Tool fields cleared. Rows and retired numbers were kept.".to_string();
                        self.tool_reset_confirm = false;
                    }
                    if ui.button("Cancel").clicked() {
                        self.tool_reset_confirm = false;
                    }
                });
            });
            if !open {
                self.tool_reset_confirm = false;
            }
        }
        if self.renumber_confirm {
            let mut open = true;
            egui::Window::new("Renumber tools").open(&mut open).collapsible(false).resizable(false).show(ctx, |ui| {
                ui.label(tool_table::RENUMBER_CONFIRM);
                ui.horizontal(|ui| {
                    if ui.button("Renumber").clicked() {
                        let record = self.library.record_mut(machine_id);
                        self.scaffold_notice = match record.tools.renumber(&record.model, true) {
                            Ok(()) => "Tools renumbered.".to_string(),
                            Err(err) => err,
                        };
                        self.renumber_confirm = false;
                    }
                    if ui.button("Cancel").clicked() {
                        self.renumber_confirm = false;
                    }
                });
            });
            if !open {
                self.renumber_confirm = false;
            }
        }
        if let Some(number) = self.editing_tool {
            let mut open = true;
            let allowed = {
                let record = self.library.record_mut(machine_id);
                crate::tool_editor::allowed_kinds(record.model.heads, crate::machine_model::HeadSet::default())
            };
            let mut requested = None;
            egui::Window::new("Tool editor").open(&mut open).collapsible(false).resizable(true).vscroll(true).show(ctx, |ui| {
                if let Some(row) = self.library.record_mut(machine_id).tools.rows.iter_mut().find(|row| row.number == number && row.active) {
                    requested = crate::machine_ui::tool_editor_form(ui, row, &allowed);
                } else {
                    ui.label("That tool is hidden.");
                }
            });
            if let Some(kind) = requested {
                let record = self.library.record_mut(machine_id);
                if let Some(row) = record.tools.rows.iter_mut().find(|row| row.number == number && row.active) {
                    if row.editor.kind.is_some() && row.editor.kind != Some(kind) {
                        self.pending_kind = Some(kind);
                    } else if let Err(err) = row.editor.set_kind(kind, false) {
                        self.scaffold_notice = err.to_string();
                    }
                }
            }
            if !open {
                self.editing_tool = None;
                self.pending_kind = None;
            }
        }
        if let Some(kind) = self.pending_kind
            && let Some(number) = self.editing_tool
        {
            egui::Window::new("Change tool type").collapsible(false).resizable(false).show(ctx, |ui| {
                ui.label("Hide the current fields? They are kept, not erased.");
                ui.horizontal(|ui| {
                    if ui.button("Hide and switch").clicked() {
                        let record = self.library.record_mut(machine_id);
                        if let Some(row) = record.tools.rows.iter_mut().find(|row| row.number == number) {
                            self.scaffold_notice = crate::machine_ui::confirm_kind(&mut row.editor, kind)
                                .map(|()| "Type changed. Previous fields are hidden.".to_string())
                                .unwrap_or_else(|err| err.to_string());
                        }
                        self.pending_kind = None;
                    }
                    if ui.button("Cancel").clicked() {
                        self.pending_kind = None;
                    }
                });
            });
        }
        if self.preset_browser {
            self.preset_browser_window(ctx, machine_id);
        }
        if self.import_open {
            self.import_window(ctx, machine_id);
        }
    }

    fn duplicate_setup(&mut self, machine_id: &str) {
        let body = setup_json(self.library.record_mut(machine_id));
        let record = self.library.record_mut(machine_id);
        if record.profiles.save(crate::presets::ProfileKind::MachineSetup, "Machine setup", body.clone()).is_err() {
            self.scaffold_notice = "Could not store the setup.".to_string();
            return;
        }
        self.scaffold_notice = match record.profiles.duplicate(crate::presets::ProfileKind::MachineSetup, "Machine setup") {
            Ok(name) => format!("Duplicated as {name}. The original is unchanged."),
            Err(err) => err,
        };
    }

    fn export_setup(&mut self, machine_id: &str) {
        let body = setup_json(self.library.record_mut(machine_id));
        let record = self.library.record_mut(machine_id);
        let _ = record.profiles.save(crate::presets::ProfileKind::MachineSetup, "Machine setup", body);
        self.scaffold_notice = match record.profiles.export_json(crate::presets::ProfileKind::MachineSetup, "Machine setup") {
            Ok(text) => text,
            Err(err) => err,
        };
    }

    fn preset_browser_window(&mut self, ctx: &egui::Context, machine_id: &str) {
        let mut open = true;
        egui::Window::new("Saved presets").open(&mut open).collapsible(false).resizable(true).vscroll(true).show(ctx, |ui| {
            let names: Vec<(crate::presets::ProfileKind, String)> =
                self.library.record_mut(machine_id).profiles.profiles.iter().map(|profile| (profile.kind, profile.name.clone())).collect();
            if names.is_empty() {
                ui.label("No presets yet.");
            }
            for (kind, name) in names {
                ui.label(name.clone());
                ui.horizontal_wrapped(|ui| {
                    if ui.button(format!("Apply {name}")).clicked() {
                        self.apply_preset(machine_id, kind, &name);
                    }
                    if ui.button("Set as default").clicked() {
                        self.scaffold_notice = set_default_tool_table(self.library.record_mut(machine_id), &name);
                    }
                    if ui.button("Duplicate").clicked() {
                        self.scaffold_notice = match self.library.record_mut(machine_id).profiles.duplicate(kind, &name) {
                            Ok(copy) => format!("Opened {copy}. {name} is unchanged."),
                            Err(err) => err,
                        };
                    }
                    if ui.button("Export").clicked() {
                        self.scaffold_notice = self.library.record_mut(machine_id).profiles.export_json(kind, &name).unwrap_or_else(|err| err);
                    }
                });
            }
            if ui.button("Close").clicked() {
                self.preset_browser = false;
            }
        });
        if !open {
            self.preset_browser = false;
        }
    }

    fn apply_preset(&mut self, machine_id: &str, kind: crate::presets::ProfileKind, name: &str) {
        let Some(profile) = self.library.record_mut(machine_id).profiles.get(kind, name).cloned() else {
            self.scaffold_notice = format!("no profile named {name}");
            return;
        };
        let copy = crate::presets::AppliedCopy::from_profile(&profile);
        self.library.record_mut(machine_id).applied_tools = Some(copy);
        self.scaffold_notice = format!("Applied a copy of {name}.");
    }

    fn import_window(&mut self, ctx: &egui::Context, machine_id: &str) {
        let mut open = true;
        egui::Window::new("Import profile").open(&mut open).collapsible(false).resizable(true).show(ctx, |ui| {
            ui.label("Paste JSON. A name clash asks before anything is replaced.");
            ui.add(egui::TextEdit::multiline(&mut self.import_text).desired_width(360.0).desired_rows(8));
            let choice = if self.import_clash { None } else { Some(crate::presets::ClashChoice::Ask) };
            ui.horizontal(|ui| {
                if ui.button("Import").clicked() {
                    let choice = choice.unwrap_or(crate::presets::ClashChoice::Ask);
                    match self.library.record_mut(machine_id).profiles.import_json(&self.import_text, choice) {
                        Ok(crate::presets::ImportOutcome::Stored { name }) => {
                            self.scaffold_notice = format!("Imported {name}.");
                            self.import_clash = false;
                            self.import_open = false;
                        }
                        Ok(crate::presets::ImportOutcome::Clash { name }) => {
                            self.scaffold_notice = format!("{name} already exists.");
                            self.import_clash = true;
                        }
                        Err(err) => self.scaffold_notice = err,
                    }
                }
                if self.import_clash && ui.button("Replace").clicked() {
                    self.finish_import(machine_id, crate::presets::ClashChoice::Replace);
                }
                if self.import_clash && ui.button("Keep both").clicked() {
                    self.finish_import(machine_id, crate::presets::ClashChoice::KeepBoth);
                }
                if ui.button("Close").clicked() {
                    self.import_open = false;
                }
            });
        });
        if !open {
            self.import_open = false;
        }
    }

    fn finish_import(&mut self, machine_id: &str, choice: crate::presets::ClashChoice) {
        match self.library.record_mut(machine_id).profiles.import_json(&self.import_text, choice) {
            Ok(crate::presets::ImportOutcome::Stored { name }) => {
                self.scaffold_notice = format!("Imported {name}.");
                self.import_clash = false;
                self.import_open = false;
            }
            Ok(crate::presets::ImportOutcome::Clash { name }) => self.scaffold_notice = format!("{name} already exists."),
            Err(err) => self.scaffold_notice = err,
        }
    }

    fn setup_field(&mut self, ui: &mut egui::Ui, label: &str, field: SetupField) {
        let machine_id = self.session.machine_profile.clone();
        ui.horizontal(|ui| {
            ui.label(RichText::new(label).size(12.0));
            let setup = self.library.setup_mut(&machine_id);
            let value = match field {
                SetupField::Footprint => &mut setup.footprint,
                SetupField::BuildArea => &mut setup.build_area,
                SetupField::Post => &mut setup.post_processor,
                SetupField::Firmware => &mut setup.firmware,
            };
            ui.add(egui::TextEdit::singleline(value).desired_width(180.0));
        });
    }

    fn open_machines_manager(&mut self) {
        match MachinesUi::open_user() {
            Ok(ui) => self.machines = Some(ui),
            Err(err) => self.state.status = err,
        }
    }

    fn apply_machine_selection(&mut self) {
        if let Ok(Some(profile)) = machines::session_machine(&self.profile_store, &self.session)
            && profile.kind == campanion_cli::MachineKind::Resin
        {
            self.state.set_workspace(Workspace::Resin);
            let _ = self.state.set_process(SubProcess::Sla);
            self.session.post_id.clear();
            self.state.export_name.clear();
            self.session.dirty = true;
            self.state.status = format!("Machine: {} (Resin)", profile.name);
            self.refresh_placed_scene();
            return;
        }
        match machines::session_profile(&self.profile_store, &self.session) {
            Ok(Some((profile, head))) => {
                if let Some((workspace, process)) = machines::process_from_id(&head.process) {
                    self.state.set_workspace(workspace);
                    let _ = self.state.set_process(process);
                }
                if self.session.post_id.is_empty()
                    && let Some(post) = campanion_cli::effective_post(&profile, &head)
                {
                    self.session.post_id = post;
                }
                self.session.dirty = true;
                let process = machines::process_from_id(&head.process).map(|(_, process)| process.label()).unwrap_or(head.process.as_str());
                self.state.status = format!("Machine: {} ({process})", profile.name);
                self.refresh_placed_scene();
            }
            Ok(None) => {}
            Err(err) => self.state.status = err,
        }
    }

    fn machine_job_picker(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Machine").strong().size(13.0));
        let listed = self.profile_store.list().ok().unwrap_or_default();
        ui.horizontal(|ui| {
            let current = if self.session.machine_profile.is_empty() { "Not selected".to_string() } else { self.session.machine_profile.clone() };
            ui.label("Profile");
            egui::ComboBox::from_id_salt("job-machine-profile").selected_text(current).show_ui(ui, |ui| {
                if ui.selectable_label(self.session.machine_profile.is_empty(), "Not selected").clicked() {
                    self.session.machine_profile.clear();
                    self.session.machine_head.clear();
                    self.session.dirty = true;
                }
                for (id, _) in &listed {
                    if ui.selectable_label(self.session.machine_profile == *id, id).clicked() {
                        self.session.machine_profile = id.clone();
                        self.session.machine_path.clear();
                        self.session.machine_head.clear();
                        self.apply_machine_selection();
                        self.prompt_setup_if_needed();
                        self.open_tooling_stage();
                    }
                }
            });
            if ui.button("Manage…").clicked() {
                self.open_machines_manager();
            }
        });
        if !self.session.machine_profile.is_empty() {
            match machines::session_profile(&self.profile_store, &self.session) {
                Ok(Some((profile, selected))) => {
                    let head_ids: Vec<String> = profile.heads.iter().map(|head| head.id.clone()).collect();
                    let selected_id = selected.id.clone();
                    let materials = profile.heads.iter().find(|head| head.id == selected_id).map(|head| head.materials.clone()).unwrap_or_default();
                    ui.horizontal(|ui| {
                        ui.label("Head");
                        let current_head = if self.session.machine_head.is_empty() { selected_id.clone() } else { self.session.machine_head.clone() };
                        egui::ComboBox::from_id_salt("job-machine-head").selected_text(current_head).show_ui(ui, |ui| {
                            for id in &head_ids {
                                let is_sel = self.session.machine_head == *id || (self.session.machine_head.is_empty() && *id == selected_id);
                                if ui.selectable_label(is_sel, id).clicked() {
                                    self.session.machine_head = id.clone();
                                    self.apply_machine_selection();
                                }
                            }
                        });
                    });
                    if !materials.is_empty() {
                        ui.label("Material");
                        for entry in materials {
                            if ui.button(&entry.name).clicked() {
                                match machines::apply_material(&mut self.session, &entry) {
                                    Ok(status) => self.state.status = status,
                                    Err(err) => self.state.status = err,
                                }
                            }
                        }
                    } else {
                        ui.label(RichText::new("No materials in this head. Add them in Machine → Machines…").color(theme::MUTED).size(11.0));
                    }
                }
                Ok(None) => {}
                Err(err) => {
                    ui.label(RichText::new(err).color(theme::MUTED).size(11.0));
                }
            }
        }
        ui.label(RichText::new("Material values stay empty until you enter them.").color(theme::MUTED).size(11.0));
    }

    fn tree_context_menu(&mut self, response: egui::Response) {
        response.context_menu(|ui| {
            if ui.button("Copy").clicked() {
                self.copy_selection();
                ui.close();
            }
            if ui.button("Paste").clicked() {
                self.paste_selection();
                ui.close();
            }
            if ui.button("Duplicate").clicked() {
                self.duplicate_selection();
                ui.close();
            }
            if ui.button("Delete").clicked() {
                self.delete_selection();
                ui.close();
            }
        });
    }

    fn process_tree(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Process Tree").strong().size(14.0));
        ui.add_space(6.0);
        self.machine_job_picker(ui);
        if matches!(self.state.workspace, Workspace::Resin | Workspace::Fdm) {
            ui.separator();
            ui.collapsing("Models", |ui| {
                if let Some(path) = &self.resin.mesh_path {
                    ui.label(RichText::new(path.display().to_string()).size(12.0));
                } else {
                    ui.label(RichText::new("No model imported").color(theme::MUTED).size(12.0));
                }
            });
            if self.state.workspace == Workspace::Resin {
                ui.collapsing("Model", |ui| {
                    match &self.resin.mesh_path {
                        Some(path) => ui.label(RichText::new(path.display().to_string()).size(12.0)),
                        None => ui.label(RichText::new("No model imported. File → Import part…").color(theme::MUTED).size(12.0)),
                    };
                });
                ui.collapsing("Supports", |ui| {
                    ui.label(RichText::new(format!("{} support(s)", self.resin.points.len())).size(12.0));
                    let islands = self.resin.features.as_ref().map(|f| f.islands.len()).unwrap_or(0);
                    ui.label(RichText::new(format!("{islands} island(s) detected")).size(12.0));
                });
            }
            return;
        }
        ui.separator();
        let parts_open = Some(self.parts_tree_open);
        let parts_header = egui::CollapsingHeader::new("Parts").id_salt("parts-tree").default_open(true).open(parts_open).show(ui, |ui| {
            if self.session.parts.is_empty() {
                ui.label(RichText::new("Import a part on the Parts tab").color(theme::MUTED).size(12.0));
            }
            let part_count = self.session.parts.len();
            for part_index in 0..part_count {
                let id = self.session.parts[part_index].id.clone();
                let inst_count = self.session.parts[part_index].instances.len();
                let selected = self.session.selected == Some(TreeSelection::Part(part_index));
                if ui.selectable_label(selected, format!("{id} ({inst_count})")).clicked() {
                    self.session.selected = Some(TreeSelection::Part(part_index));
                    self.session.sync_placement_from_selection();
                }
                for inst in 0..inst_count {
                    let inst_id = self.session.parts[part_index].instances[inst].id.clone();
                    let x = self.session.parts[part_index].instances[inst].x.clone();
                    let y = self.session.parts[part_index].instances[inst].y.clone();
                    let selected = self.session.selected == Some(TreeSelection::Instance(part_index, inst));
                    if ui.selectable_label(selected, format!("    {inst_id}  ({x}, {y})")).clicked() {
                        self.session.select_instance(part_index, inst);
                    }
                }
            }
        });
        if parts_header.header_response.clicked() {
            self.parts_tree_open = !self.parts_tree_open;
        }
        if let Some(label) = self.session.source_path.as_ref().map(|path| path.display().to_string()) {
            let selected = self.session.selected == Some(TreeSelection::Source);
            let response = ui.selectable_label(selected, format!("Source: {label}"));
            if response.clicked() {
                self.session.selected = Some(TreeSelection::Source);
                self.session.sync_placement_from_selection();
            }
            self.tree_context_menu(response);
        } else if self.session.parts.is_empty() {
            tree_line(ui, "Source", "Not imported");
        }
        ui.collapsing("Layers", |ui| {
            let layers = all_part_layers(&self.session);
            if layers.is_empty() {
                ui.label(RichText::new("Import a part to list layers").color(theme::MUTED).size(12.0));
            } else {
                for layer in layers {
                    let id = TreeSelection::Layer(layer.name.clone());
                    let selected = self.session.selected.as_ref() == Some(&id);
                    let label = format!("{} ({})", layer_parts_label(&self.session, &layer.name), layer.contour_count);
                    if ui.selectable_label(selected, label).clicked() {
                        self.session.selected = Some(id);
                    }
                }
            }
        });
        ui.collapsing("Tools", |ui| {
            let count = self.session.tools.len();
            for index in 0..count {
                let tool = &self.session.tools[index];
                let label =
                    if tool.name.is_empty() { format!("T{} {}", tool.id, tool_kind_label(tool.kind)) } else { format!("T{} {}", tool.id, tool.name) };
                let selected = self.session.selected == Some(TreeSelection::Tool(index));
                let response = ui.selectable_label(selected, label);
                if response.clicked() {
                    self.session.selected = Some(TreeSelection::Tool(index));
                }
                self.tree_context_menu(response);
            }
            if ui.button("Add tool").clicked() {
                self.add_session_tool();
            }
        });
        let ops_open = Some(self.operations_tree_open);
        let ops_header = egui::CollapsingHeader::new("Operations").id_salt("ops-tree").default_open(true).open(ops_open).show(ui, |ui| {
            let count = self.session.operations.len();
            for index in 0..count {
                let op = &self.session.operations[index];
                let name = if op.name.is_empty() { format!("Operation {}", index + 1) } else { op.name.clone() };
                let unmatched = operation_match_warning(&self.session, op);
                let selected = self.session.selected == Some(TreeSelection::Operation(index));
                let label = if unmatched.is_some() { RichText::new(format!("{name}  !")).color(theme::OVERRIDE) } else { RichText::new(name) };
                let response = ui.selectable_label(selected, label);
                if response.clicked() {
                    self.session.selected = Some(TreeSelection::Operation(index));
                }
                self.tree_context_menu(response);
                if let Some(warning) = unmatched {
                    ui.label(RichText::new(warning).color(theme::OVERRIDE).size(11.0));
                }
            }
            if self.session.operations.is_empty() {
                ui.label(RichText::new("No operations yet").color(theme::MUTED).size(12.0));
            }
            self.add_operation_menu(ui);
            self.cut_order_list(ui);
        });
        if ops_header.header_response.clicked() {
            self.operations_tree_open = !self.operations_tree_open;
        }
    }

    fn cut_order_list(&mut self, ui: &mut egui::Ui) {
        if self.session.operations.len() < 2 {
            return;
        }
        ui.add_space(6.0);
        ui.label(RichText::new("Cut order").strong().size(13.0));
        ui.checkbox(&mut self.session.order_rules_set, "Use automatic rules");
        if self.session.order_rules_set {
            if ui.checkbox(&mut self.session.order_inner_first, "Inner first").changed() {
                self.mark_dirty();
            }
            if ui.checkbox(&mut self.session.order_cuts_last, "Cuts last").changed() {
                self.mark_dirty();
            }
        }
        if self.session.cut_order_explicit {
            ui.label(RichText::new("Drag or use the arrows to override automatic order.").color(theme::OVERRIDE).size(11.0));
        } else {
            ui.label(RichText::new("Drag or use the arrows to set an explicit order.").color(theme::MUTED).size(11.0));
        }
        let count = self.session.operations.len();
        let mut reorder = None;
        for index in 0..count {
            let id = ui.scope_id().with("cut-order").with(index);
            let name = if self.session.operations[index].name.is_empty() {
                format!("Operation {}", index + 1)
            } else {
                self.session.operations[index].name.clone()
            };
            let mut move_up = false;
            let mut move_down = false;
            let response = ui
                .dnd_drag_source(id, index, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;
                        if ui.add_enabled(index > 0, egui::Button::new("↑").small()).clicked() {
                            move_up = true;
                        }
                        if ui.add_enabled(index + 1 < count, egui::Button::new("↓").small()).clicked() {
                            move_down = true;
                        }
                        ui.label("☰");
                        ui.add(egui::Label::new(&name).truncate());
                    });
                })
                .response;
            if move_up {
                reorder = Some((index, index - 1));
            } else if move_down {
                reorder = Some((index, index + 1));
            } else if ui.input(|input| input.pointer.any_released())
                && let Some(from) = response.dnd_hover_payload::<usize>()
                && *from != index
            {
                reorder = Some((*from, index));
            }
        }
        if let Some((from, to)) = reorder {
            operations::reorder_operation(&mut self.session, from, to);
            self.schedule_regen();
        }
        if ui.button("Reset to rules").clicked() {
            operations::reset_cut_order(&mut self.session);
            self.schedule_regen();
        }
    }

    fn default_properties(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Properties").strong().size(14.0));
        ui.add_space(6.0);
        self.placement_properties(ui);
        match self.session.selected.clone() {
            Some(TreeSelection::Tool(index)) if index < self.session.tools.len() => {
                self.tool_properties(ui, index);
            }
            Some(TreeSelection::Operation(index)) if index < self.session.operations.len() => {
                self.operation_properties(ui, index);
            }
            Some(TreeSelection::Source) => {
                ui.label(RichText::new("Imported part").strong().size(13.0));
                ui.label(RichText::new("Delete (Edit → Delete, or the Delete key) removes the part from this job. Tools and operations are kept. Ctrl+Z undoes the removal.").color(theme::MUTED).size(12.0));
            }
            Some(TreeSelection::Layer(name)) => {
                ui.label(format!("Layer: {name}"));
                ui.label(RichText::new("Assign this layer to a profile in the operation properties.").color(theme::MUTED).size(12.0));
                ui.label(
                    RichText::new("Overridden material fields are shown in orange. Reset restores the last applied preset.")
                        .color(theme::MUTED)
                        .size(11.0),
                );
            }
            _ => {
                if self.state.tab != ModeTab::Setup {
                    ui.label(RichText::new("Select a tool, an operation, or the imported part in the process tree.").color(theme::MUTED).size(12.0));
                }
            }
        }
        self.show_messages(ui);
    }

    fn placement_properties(&mut self, ui: &mut egui::Ui) {
        if self.session.source_drawing.is_none() && self.session.parts.is_empty() {
            if self.state.tab == ModeTab::Setup {
                ui.label(RichText::new("Import a part on the Parts tab to edit its placement.").color(theme::MUTED).size(12.0));
                ui.separator();
                self.job_section(ui);
            }
            return;
        }
        let selected = match self.session.selected {
            Some(TreeSelection::Instance(part, inst)) => format!("Instance {}.{}", part + 1, inst + 1),
            Some(TreeSelection::Part(part)) => {
                self.session.parts.get(part).map(|part| format!("Part `{}`", part.id)).unwrap_or_else(|| "Part".to_string())
            }
            _ => self.session.parts.first().map(|part| format!("Part `{}`", part.id)).unwrap_or_else(|| "Selected part".to_string()),
        };
        ui.label(RichText::new("Placement").strong().size(13.0));
        ui.label(RichText::new(selected).color(theme::MUTED).size(11.0));
        let mut changed = false;
        changed |= self.placement_field(ui, "X (mm)", 0);
        changed |= self.placement_field(ui, "Y (mm)", 1);
        changed |= self.placement_field(ui, "Rotation (deg, CCW)", 2);
        ui.label("Scale");
        if ui.add(egui::TextEdit::singleline(&mut self.session.placement_scale).desired_width(180.0).hint_text("1")).changed() {
            changed = true;
        }
        if ui.checkbox(&mut self.session.placement_mirror, "Mirror").changed() {
            changed = true;
        }
        ui.label(
            RichText::new("Drag the part in the viewport to move it. Shift-drag, Alt-drag, or middle-drag pans the view.")
                .color(theme::MUTED)
                .size(11.0),
        );
        if changed {
            self.session.commit_placement();
            self.session.dirty = true;
            self.document = None;
            self.state.gcode.clear();
            self.refresh_placed_scene();
        }
        if self.state.tab == ModeTab::Setup {
            ui.separator();
            self.job_section(ui);
        }
    }

    fn job_section(&mut self, ui: &mut egui::Ui) {
        let response =
            egui::CollapsingHeader::new("Job").id_salt("job-section").default_open(false).open(Some(self.job_section_open)).show(ui, |ui| {
                ui.label(RichText::new("Origin").strong().size(13.0));
                ui.label("Z-zero");
                ui.horizontal(|ui| {
                    for (value, label) in [("", "unset"), ("stock_top", "stock top"), ("bed", "bed")] {
                        if ui.selectable_label(self.session.z_zero == value, label).clicked() {
                            self.session.z_zero = value.to_string();
                            self.session.dirty = true;
                        }
                    }
                });
                if self.session.z_zero == "bed" {
                    ui.label("Stock thickness (mm)");
                    if ui.add(egui::TextEdit::singleline(&mut self.session.stock_thickness).desired_width(180.0).hint_text("required")).changed() {
                        self.session.dirty = true;
                    }
                }
                ui.label("XY datum");
                ui.horizontal_wrapped(|ui| {
                    for (value, label) in [
                        ("", "unset"),
                        ("min_min", "min/min"),
                        ("max_min", "max/min"),
                        ("min_max", "min/max"),
                        ("max_max", "max/max"),
                        ("center", "centre"),
                    ] {
                        if ui.selectable_label(self.session.datum_anchor == value, label).clicked() {
                            self.session.datum_anchor = value.to_string();
                            self.session.dirty = true;
                        }
                    }
                });
                ui.horizontal(|ui| {
                    ui.label("Offset X");
                    if ui.add(egui::TextEdit::singleline(&mut self.session.datum_offset_x).desired_width(70.0)).changed() {
                        self.session.dirty = true;
                    }
                    ui.label("Y");
                    if ui.add(egui::TextEdit::singleline(&mut self.session.datum_offset_y).desired_width(70.0)).changed() {
                        self.session.dirty = true;
                    }
                });
                ui.label("Start-from");
                ui.horizontal_wrapped(|ui| {
                    for (value, label) in
                        [("", "unset"), ("absolute", "absolute"), ("current_position", "current position"), ("user_origin", "user origin")]
                    {
                        if ui.selectable_label(self.session.start_from == value, label).clicked() {
                            self.session.start_from = value.to_string();
                            self.session.dirty = true;
                        }
                    }
                });
                if self.session.start_from == "current_position" || self.session.start_from == "user_origin" {
                    ui.label("Job origin");
                    ui.horizontal_wrapped(|ui| {
                        for (value, label) in [
                            ("", "unset"),
                            ("min_min", "SW"),
                            ("mid_min", "S"),
                            ("max_min", "SE"),
                            ("min_mid", "W"),
                            ("center", "centre"),
                            ("max_mid", "E"),
                            ("min_max", "NW"),
                            ("mid_max", "N"),
                            ("max_max", "NE"),
                        ] {
                            if ui.selectable_label(self.session.job_origin == value, label).clicked() {
                                self.session.job_origin = value.to_string();
                                self.session.dirty = true;
                            }
                        }
                    });
                } else {
                    ui.label(RichText::new("Job origin is used with current-position or user-origin starts.").color(theme::MUTED).size(11.0));
                }
                ui.separator();
                ui.label(RichText::new("Sheet").strong().size(13.0));
                ui.label(
                    RichText::new("The sheet is the stock rectangle. The bed comes from the machine profile and is not invented.")
                        .color(theme::MUTED)
                        .size(11.0),
                );
                ui.horizontal(|ui| {
                    ui.label("Width (mm)");
                    if ui.add(egui::TextEdit::singleline(&mut self.session.sheet_width).desired_width(70.0)).changed() {
                        self.session.dirty = true;
                        self.refresh_placed_scene();
                    }
                    ui.label("Height");
                    if ui.add(egui::TextEdit::singleline(&mut self.session.sheet_height).desired_width(70.0)).changed() {
                        self.session.dirty = true;
                        self.refresh_placed_scene();
                    }
                });
                if self.reveal_sheet_fields {
                    ui.scroll_to_cursor(Some(Align::BOTTOM));
                }
                ui.separator();
                ui.label(RichText::new("Heights").strong().size(13.0));
                ui.label(
                    RichText::new("Clearance and retract stay empty until typed. The planner uses its own defaults only when the job omits them.")
                        .color(theme::MUTED)
                        .size(11.0),
                );
                ui.label("Clearance (mm)");
                if ui.add(egui::TextEdit::singleline(&mut self.session.clearance).desired_width(70.0).hint_text("optional")).changed() {
                    self.mark_dirty();
                }
                ui.label("Retract (mm)");
                if ui.add(egui::TextEdit::singleline(&mut self.session.retract).desired_width(70.0).hint_text("optional")).changed() {
                    self.mark_dirty();
                }
                if !self.session.order_rules_set {
                    if ui.button("Set order rules").clicked() {
                        self.session.order_rules_set = true;
                        self.mark_dirty();
                    }
                } else {
                    if ui.checkbox(&mut self.session.order_inner_first, "Inner contours first").changed() {
                        self.mark_dirty();
                    }
                    if ui.checkbox(&mut self.session.order_cuts_last, "Cuts last").changed() {
                        self.mark_dirty();
                    }
                    ui.label(
                        RichText::new("Automatic rules apply when cut_order is empty. An explicit cut-order list still wins.")
                            .color(theme::MUTED)
                            .size(11.0),
                    );
                }
            });
        if response.header_response.clicked() {
            self.job_section_open = !self.job_section_open;
        }
    }

    fn placement_field(&mut self, ui: &mut egui::Ui, label: &str, field: usize) -> bool {
        ui.label(label);
        let value = match field {
            0 => &mut self.session.placement_x,
            1 => &mut self.session.placement_y,
            _ => &mut self.session.placement_rotate,
        };
        ui.add(egui::TextEdit::singleline(value).desired_width(180.0).hint_text("0")).changed()
    }

    fn tool_properties(&mut self, ui: &mut egui::Ui, index: usize) {
        ui.label(RichText::new("Tool").strong().size(13.0));
        let tool = &mut self.session.tools[index];
        ui.label("Name");
        if ui.add(egui::TextEdit::singleline(&mut tool.name).desired_width(180.0)).changed() {
            self.session.dirty = true;
        }
        ui.label("Kind");
        ui.horizontal(|ui| {
            let kinds = self.process_fields().tool_kinds;
            let tool = &mut self.session.tools[index];
            if !kinds.is_empty() && !kinds.contains(&tool.kind) {
                tool.kind = kinds[0];
                self.session.dirty = true;
            }
            for kind in kinds {
                let label = tool_kind_label(*kind);
                if ui.selectable_label(tool.kind == *kind, label).clicked() {
                    tool.kind = *kind;
                    self.session.dirty = true;
                }
            }
        });
        let size_label = match self.session.tools[index].kind {
            ToolKind::Kerf => "Kerf (mm)",
            ToolKind::Diameter => "Diameter (mm)",
            ToolKind::Wire => "Wire diameter (mm)",
        };
        ui.label(size_label);
        if ui.add(egui::TextEdit::singleline(&mut self.session.tools[index].size).desired_width(180.0).hint_text("enter a value")).changed() {
            self.session.dirty = true;
        }
    }

    fn operation_properties(&mut self, ui: &mut egui::Ui, index: usize) {
        ui.label(RichText::new("Operation").strong().size(13.0));
        ui.label("Name");
        if ui.add(egui::TextEdit::singleline(&mut self.session.operations[index].name).desired_width(180.0)).changed() {
            self.session.dirty = true;
        }
        ui.label(format!("Type: {}", self.session.operations[index].kind));
        if let Some(warning) = operation_match_warning(&self.session, &self.session.operations[index]) {
            ui.label(RichText::new(warning).color(theme::OVERRIDE).size(12.0));
        }
        if self.reveal_material_fields && !self.session.operations[index].override_fields.is_empty() {
            ui.label(
                RichText::new(format!("Orange overrides: {}", self.session.operations[index].override_fields.join(", ")))
                    .color(theme::OVERRIDE)
                    .strong()
                    .size(13.0),
            );
        }
        self.assign_editor(ui, index);
        let fields = self.process_fields();
        if self.session.operations[index].kind == "profile" {
            if fields.side {
                ui.label("Side");
                ui.horizontal(|ui| {
                    for side in ["inside", "outside", "on", "auto"] {
                        let selected = self.session.operations[index].side == side;
                        if ui.selectable_label(selected, side).clicked() {
                            self.session.operations[index].side = side.to_string();
                            self.session.dirty = true;
                        }
                    }
                });
            }
            ui.label("Layers");
            let available: Vec<String> = {
                let mut names: Vec<String> = all_part_layers(&self.session).into_iter().map(|layer| layer.name).collect();
                for layer in &self.session.operations[index].layers {
                    if !names.iter().any(|name| name == layer) {
                        names.push(layer.clone());
                    }
                }
                names
            };
            for layer in available {
                let mut on = self.session.operations[index].layers.iter().any(|item| item == &layer);
                let label = layer_parts_label(&self.session, &layer);
                if ui.checkbox(&mut on, label).changed() {
                    let layers = &mut self.session.operations[index].layers;
                    if on {
                        if !layers.iter().any(|item| item == &layer) {
                            layers.push(layer);
                        }
                    } else {
                        layers.retain(|item| item != &layer);
                    }
                    self.mark_dirty();
                }
            }
            if all_part_layers(&self.session).is_empty() {
                ui.label(
                    RichText::new("Import a part to pick layers. SVG and DXF layer names are listed from every part.").color(theme::MUTED).size(11.0),
                );
            }
        }
        ui.label("Tool id");
        let mut tool_text = self.session.operations[index].tool_id.to_string();
        if ui.add(egui::TextEdit::singleline(&mut tool_text).desired_width(80.0)).changed()
            && let Ok(id) = tool_text.parse::<u32>()
        {
            self.session.operations[index].tool_id = id;
            self.session.dirty = true;
        }
        let op_fields: Vec<(&str, usize)> = [
            fields.depth.then_some(("Depth (mm)", 0usize)),
            fields.step_down.then_some(("Step down (mm)", 1)),
            fields.cut_feed.then_some(("Cut feed (mm/min)", 2)),
            fields.plunge_feed.then_some(("Plunge feed (mm/min)", 3)),
            fields.power.then_some(("Power (0..1)", 4)),
        ]
        .into_iter()
        .flatten()
        .collect();
        for (label, field) in op_fields {
            let name = field_name(field);
            let color = self.override_color(index, name);
            ui.label(RichText::new(label).color(color));
            let value = match field {
                0 => &mut self.session.operations[index].depth,
                1 => &mut self.session.operations[index].step_down,
                2 => &mut self.session.operations[index].cut_feed,
                3 => &mut self.session.operations[index].plunge_feed,
                _ => &mut self.session.operations[index].power,
            };
            if ui.add(egui::TextEdit::singleline(value).desired_width(180.0).hint_text("enter a value").text_color(color)).changed() {
                operations::mark_override(&mut self.session.operations[index], name);
                self.mark_dirty();
            }
        }
        if fields.leads {
            ui.label(RichText::new("Leads (omit to use the job-file default)").color(theme::MUTED).size(11.0));
            ui.label("Lead in");
            self.lead_editor(ui, index, true);
            ui.label("Lead out");
            self.lead_editor(ui, index, false);
            ui.label(
                RichText::new("Overridden material fields are shown in orange. Reset restores the last applied preset.")
                    .color(theme::MUTED)
                    .size(11.0),
            );
        }
        if fields.direction {
            ui.label("Direction");
            ui.horizontal(|ui| {
                for item in ["", "auto", "climb", "conventional"] {
                    let label = if item.is_empty() { "default" } else { item };
                    let selected = self.session.operations[index].direction == item;
                    if ui.selectable_label(selected, label).clicked() {
                        self.session.operations[index].direction = item.to_string();
                        self.session.dirty = true;
                    }
                }
            });
        }
        if fields.compensation {
            ui.label("Compensation");
            ui.horizontal(|ui| {
                for item in ["", "computed", "controller_left", "controller_right"] {
                    let label = if item.is_empty() { "default" } else { item };
                    let selected = self.session.operations[index].compensation == item;
                    if ui.selectable_label(selected, label).clicked() {
                        self.session.operations[index].compensation = item.to_string();
                        self.session.dirty = true;
                    }
                }
            });
        }
        if fields.pierce_delay {
            ui.label("Pierce delay (s)");
            if ui
                .add(egui::TextEdit::singleline(&mut self.session.operations[index].pierce_delay).desired_width(180.0).hint_text("optional"))
                .changed()
            {
                self.session.dirty = true;
            }
        }
        if fields.post_delay {
            ui.label("Post delay (s)");
            if ui.add(egui::TextEdit::singleline(&mut self.session.operations[index].post_delay).desired_width(180.0).hint_text("optional")).changed()
            {
                self.mark_dirty();
            }
        }
        self.tabs_editor(ui, index);
        if self.state.process == Some(SubProcess::Plasma) {
            self.small_hole_editor(ui, index);
        }
        self.material_editor(ui, index);
    }

    fn override_color(&self, index: usize, field: &str) -> Color32 {
        if self.session.operations.get(index).is_some_and(|op| op.override_fields.iter().any(|name| name == field)) {
            theme::OVERRIDE
        } else {
            theme::TEXT
        }
    }

    fn assign_editor(&mut self, ui: &mut egui::Ui, index: usize) {
        ui.label("Assign");
        ui.horizontal(|ui| {
            for (id, label) in [("", "layers"), ("parts", "part"), ("layers", "layer"), ("contours", "contour")] {
                let selected = self.session.operations[index].assign == id;
                if ui.selectable_label(selected, label).clicked() {
                    if id == "parts" {
                        let parts = all_part_ids(&self.session);
                        let op = &mut self.session.operations[index];
                        op.assign = "parts".to_string();
                        op.assign_parts = parts;
                        op.layers.clear();
                    } else {
                        self.session.operations[index].assign = id.to_string();
                    }
                    self.mark_dirty();
                }
            }
        });
        if self.session.operations[index].assign == "parts" || self.session.operations[index].assign == "contours" {
            ui.label(if self.session.operations[index].assign == "parts" { "Part ids (comma-separated)" } else { "Part id" });
            if ui.add(egui::TextEdit::singleline(&mut self.session.operations[index].assign_parts).desired_width(180.0)).changed() {
                self.mark_dirty();
            }
            if self.session.operations[index].assign == "parts" && self.session.operations[index].assign_parts.trim().is_empty() {
                ui.label(
                    RichText::new("Enter at least one part id, or pick part assignment again to use every part.").color(theme::OVERRIDE).size(11.0),
                );
            }
        }
        if self.session.operations[index].assign == "contours" {
            ui.label("Contour ids (comma-separated)");
            if ui.add(egui::TextEdit::singleline(&mut self.session.operations[index].assign_contours).desired_width(180.0)).changed() {
                self.mark_dirty();
            }
        }
    }

    fn tabs_editor(&mut self, ui: &mut egui::Ui, index: usize) {
        if self.session.operations[index].kind != "profile" {
            return;
        }
        ui.add_space(6.0);
        ui.label(RichText::new("Tabs / bridges").strong().size(13.0));
        ui.label(
            RichText::new("Leave these empty until you want tabs. Width is required when a count or spacing is set.").color(theme::MUTED).size(11.0),
        );
        ui.label("Count");
        if ui.add(egui::TextEdit::singleline(&mut self.session.operations[index].tabs_count).desired_width(80.0).hint_text("optional")).changed() {
            self.mark_dirty();
        }
        ui.label("Spacing (mm)");
        if ui.add(egui::TextEdit::singleline(&mut self.session.operations[index].tabs_spacing).desired_width(80.0).hint_text("optional")).changed() {
            self.mark_dirty();
        }
        ui.label("Width (mm)");
        if ui.add(egui::TextEdit::singleline(&mut self.session.operations[index].tabs_width).desired_width(80.0).hint_text("optional")).changed() {
            self.mark_dirty();
        }
        ui.label("Height (mm)");
        if ui.add(egui::TextEdit::singleline(&mut self.session.operations[index].tabs_height).desired_width(80.0).hint_text("optional")).changed() {
            self.mark_dirty();
        }
    }

    fn small_hole_editor(&mut self, ui: &mut egui::Ui, index: usize) {
        ui.add_space(6.0);
        ui.label(RichText::new("Plasma small-hole rules").strong().size(13.0));
        ui.label(
            RichText::new("Enter both a max diameter and an action. Values are recorded as entered. Posts do not invent THC codes.")
                .color(theme::MUTED)
                .size(11.0),
        );
        ui.label("Max diameter (mm)");
        if ui
            .add(egui::TextEdit::singleline(&mut self.session.operations[index].small_hole_max).desired_width(80.0).hint_text("user-entered"))
            .changed()
        {
            self.mark_dirty();
        }
        ui.label("Action");
        ui.horizontal(|ui| {
            for action in ["", "pierce_only", "thc_off"] {
                let label = if action.is_empty() { "unset" } else { action };
                let selected = self.session.operations[index].small_hole_action == action;
                if ui.selectable_label(selected, label).clicked() {
                    self.session.operations[index].small_hole_action = action.to_string();
                    self.mark_dirty();
                }
            }
        });
    }

    fn material_editor(&mut self, ui: &mut egui::Ui, index: usize) {
        ui.add_space(6.0);
        ui.label(RichText::new("Material").strong().size(13.0));
        let materials =
            machines::session_profile(&self.profile_store, &self.session).ok().flatten().map(|(_, head)| head.materials).unwrap_or_default();
        if materials.is_empty() {
            ui.label(RichText::new("No materials on the selected head. Enter values, then Save to library.").color(theme::MUTED).size(11.0));
        } else {
            let current = self.session.operations[index].material_name.clone();
            let mut applied = None;
            egui::ComboBox::from_id_salt("material-preset")
                .selected_text(if current.is_empty() { "Select a preset".to_string() } else { current })
                .show_ui(ui, |ui| {
                    for entry in &materials {
                        if ui.selectable_label(self.session.operations[index].material_name == entry.name, &entry.name).clicked() {
                            applied = Some(entry.clone());
                        }
                    }
                });
            if let Some(entry) = applied {
                self.session.selected = Some(TreeSelection::Operation(index));
                match machines::apply_material(&mut self.session, &entry) {
                    Ok(msg) => {
                        self.state.status = msg;
                        self.schedule_regen();
                    }
                    Err(err) => self.state.status = err,
                }
            }
        }
        ui.horizontal(|ui| {
            if ui.button("Reset").clicked() {
                let name = self.session.operations[index].material_name.clone();
                operations::reset_overrides(&mut self.session.operations[index]);
                if let Some(entry) = materials.iter().find(|item| item.name == name).cloned() {
                    self.session.selected = Some(TreeSelection::Operation(index));
                    let _ = machines::apply_material(&mut self.session, &entry);
                }
                self.schedule_regen();
            }
        });
        ui.horizontal(|ui| {
            ui.label("Save as");
            ui.add(egui::TextEdit::singleline(&mut self.material_save_name).desired_width(140.0).hint_text("library name"));
            if ui.button("Save to library").clicked() {
                self.session.selected = Some(TreeSelection::Operation(index));
                match machines::material_from_selected_operation(&self.session, &self.material_save_name)
                    .and_then(|entry| machines::save_material(&self.profile_store, &self.session, entry))
                {
                    Ok(msg) => self.state.status = msg,
                    Err(err) => self.state.status = err,
                }
            }
        });
        if !self.session.operations[index].override_fields.is_empty() {
            ui.label(
                RichText::new(format!("Overrides: {}", self.session.operations[index].override_fields.join(", "))).color(theme::OVERRIDE).size(11.0),
            );
        }
    }

    fn lead_editor(&mut self, ui: &mut egui::Ui, index: usize, lead_in: bool) {
        ui.horizontal(|ui| {
            let kind = if lead_in { &mut self.session.operations[index].lead_in } else { &mut self.session.operations[index].lead_out };
            for item in ["", "none", "line", "arc", "perpendicular"] {
                let label = if item.is_empty() { "default" } else { item };
                if ui.selectable_label(kind.as_str() == item, label).clicked() {
                    *kind = item.to_string();
                    self.session.dirty = true;
                }
            }
        });
        let kind = if lead_in { self.session.operations[index].lead_in.as_str() } else { self.session.operations[index].lead_out.as_str() };
        if kind == "line" || kind == "arc" || kind == "perpendicular" {
            let label = if kind == "arc" { "Radius (mm)" } else { "Length (mm)" };
            ui.label(label);
            let size = if lead_in { &mut self.session.operations[index].lead_in_size } else { &mut self.session.operations[index].lead_out_size };
            if ui.add(egui::TextEdit::singleline(size).desired_width(180.0).hint_text("enter a value")).changed() {
                self.session.dirty = true;
            }
        }
    }

    /// Job units. Display stays in millimetres; inch is written into the job file when selected.
    fn units_picker(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Units").strong().size(13.0));
        ui.horizontal(|ui| {
            for units in ["mm", "inch"] {
                if ui.selectable_label(self.session.units == units, units).clicked() {
                    self.session.units = units.to_string();
                    self.session.dirty = true;
                }
            }
        });
        ui.label(RichText::new("Displayed values are millimetres. Inch is stored on save when selected.").color(theme::MUTED).size(11.0));
    }

    fn process_tab(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("New Job").strong().size(16.0));
        ui.add_space(6.0);
        ui.label(
            RichText::new("Select a machine and units, then go to Setup to import parts. The process comes from the selected machine head.")
                .color(theme::MUTED)
                .size(12.0),
        );
        ui.add_space(10.0);
        if let Some(label) = self.current_process_label() {
            ui.label(RichText::new("Process").strong().size(13.0));
            ui.label(RichText::new(label).size(13.0));
            if let Some(process) = self.state.process
                && let Some(id) = suggested_post_for_process(process.label())
            {
                ui.label(RichText::new(format!("Suggested post: {id} (you can change this on the Export tab)")).color(theme::MUTED).size(12.0));
            }
            ui.add_space(10.0);
        } else {
            ui.label(RichText::new("Process").strong().size(13.0));
            ui.label(RichText::new("Select a machine to set the process from its head.").color(theme::MUTED).size(12.0));
            ui.add_space(10.0);
        }
        ui.label(RichText::new("Machine").strong().size(13.0));
        ui.label(RichText::new("Profile and head are chosen in the process tree.").color(theme::MUTED).size(12.0));
        ui.add_space(8.0);
        self.units_picker(ui);
        ui.add_space(8.0);
        if let Some(path) = &self.session.job_path {
            ui.label(RichText::new(format!("Save location: {}", path.display())).color(theme::MUTED).size(12.0));
        } else {
            ui.label(RichText::new("Save location: unsaved (File → Save Job As…)").color(theme::MUTED).size(12.0));
        }
        ui.add_space(12.0);
        if ui.button("Continue to Setup").clicked() && self.state.workspace.has_tab(ModeTab::Setup) {
            let _ = self.state.set_tab(ModeTab::Setup);
        }
    }

    fn orient_center(&mut self, ui: &mut egui::Ui) {
        ui.vertical(|ui| {
            let caption = if self.resin.has_part() {
                "Build plate — orbit to inspect the pose"
            } else {
                "Build plate — import an STL to begin (File → Import part…)"
            };
            self.show_resin_viewport(ui, caption);
        });
    }

    fn orient_properties(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Transform").strong().size(14.0));
        ui.add_space(6.0);
        ui.label(RichText::new("Position X Y Z (mm)").color(theme::MUTED).size(12.0));
        field_row(ui, "X", &mut self.state.position_mm[0], self.state.dark_theme);
        field_row(ui, "Y", &mut self.state.position_mm[1], self.state.dark_theme);
        field_row(ui, "Z", &mut self.state.position_mm[2], self.state.dark_theme);
        ui.add_space(6.0);
        ui.label(RichText::new("Rotation X Y Z (deg)").color(theme::MUTED).size(12.0));
        field_row(ui, "X", &mut self.state.rotation_deg[0], self.state.dark_theme);
        field_row(ui, "Y", &mut self.state.rotation_deg[1], self.state.dark_theme);
        field_row(ui, "Z", &mut self.state.rotation_deg[2], self.state.dark_theme);
        ui.add_space(6.0);
        ui.label(RichText::new("Rotate step").color(theme::MUTED).size(12.0));
        ui.horizontal(|ui| {
            for step in ROTATE_STEPS_DEG {
                let selected = self.state.rotate_step_deg == step;
                let label = format!("{step}°");
                if ui.selectable_label(selected, label).clicked() {
                    self.state.rotate_step_deg = step;
                }
            }
        });
        ui.add_space(6.0);
        ui.label(RichText::new("Move snap (mm)").color(theme::MUTED).size(12.0));
        ui.horizontal(|ui| {
            for step in JOG_STEPS_MM {
                let selected = (self.state.move_step_mm - step).abs() < 1e-12;
                let label = format!("{step}");
                if ui.selectable_label(selected, label).clicked() {
                    self.state.move_step_mm = step;
                }
            }
        });
        field_row(ui, "Lift from plate (mm)", &mut self.state.lift_mm, self.state.dark_theme);
        if let Err(err) = resin_ui::apply_pose_fields(&mut self.resin, &self.state.position_mm, &self.state.rotation_deg) {
            ui.label(RichText::new(err).color(theme::OFF_BED).size(11.0));
        }
        ui.add_space(8.0);
        let pose_reason = resin_ui::pose_action_disabled_reason(&self.resin, "Center on plate");
        if resin_ui::primary_button(ui, "Center on plate", pose_reason.as_deref()) {
            match resin_ui::center_session_on_plate(&mut self.resin, &mut self.state.position_mm, &mut self.state.rotation_deg) {
                Ok(()) => self.state.status = "Part centred on the plate.".to_string(),
                Err(err) => self.state.status = err,
            }
        }
        let drop_reason = resin_ui::pose_action_disabled_reason(&self.resin, "Drop to plate");
        if resin_ui::primary_button(ui, "Drop to plate", drop_reason.as_deref()) {
            match resin_ui::drop_session_to_plate(&mut self.resin, &mut self.state.position_mm, &mut self.state.rotation_deg) {
                Ok(()) => self.state.status = "Part dropped to the plate.".to_string(),
                Err(err) => self.state.status = err,
            }
        }
        resin_ui::show_disabled_reason(ui, pose_reason.as_deref().or(drop_reason.as_deref()));
        ui.label(
            RichText::new("Left-drag in the viewport to move the part in X and Y. Move snap applies while dragging.").color(theme::MUTED).size(11.0),
        );
        let _ = ui.add_enabled(false, egui::Button::new("Lay flat on face")).on_hover_text("Lay flat is not in this release.");
        let _ = ui.add_enabled(false, egui::Button::new("Auto orient")).on_hover_text("Auto orient is not in this release.");
        if ui.button("Reset").on_hover_text("Clear typed position, rotation and lift. No values are filled in.").clicked() {
            self.reset_resin_orient();
        }
        ui.add_space(10.0);
        if resin_ui::primary_button(ui, "Continue to Supports", None) {
            let _ = self.state.set_tab(ModeTab::Supports);
        }
        ui.separator();
        let advanced = egui::CollapsingHeader::new("Array and arrange").id_salt("orient-advanced").default_open(false).show(ui, |ui| {
            ui.label(
                RichText::new("Array and automatic arrange are not in this release. The fields stay visible here so they are not hidden later.")
                    .color(theme::MUTED)
                    .size(11.0),
            );
            field_row(ui, "Count X", &mut self.state.array_x, self.state.dark_theme);
            field_row(ui, "Count Y", &mut self.state.array_y, self.state.dark_theme);
            field_row(ui, "Spacing (mm)", &mut self.state.array_spacing_mm, self.state.dark_theme);
            field_row(ui, "Minimum gap (mm)", &mut self.state.arrange_gap_mm, self.state.dark_theme);
            let _ = ui.add_enabled(false, egui::Button::new("Arrange")).on_hover_text("Arrange is not in this release.");
        });
        let _ = advanced;
        ui.separator();
        ui.label(RichText::new("Info").strong().size(13.0));
        if let Some(mesh) = &self.resin.mesh {
            if let Ok(bounds) = mesh.bounds() {
                let (min, max) = (bounds.min(), bounds.max());
                ui.label(RichText::new(format!("Bounding box: {:.2} × {:.2} × {:.2} mm", max.x - min.x, max.y - min.y, max.z - min.z)).size(12.0));
            }
            let volume = campanion_resin::supports::signed_volume(mesh).abs();
            ui.label(RichText::new(format!("Volume: {:.3} mm³", volume)).size(12.0));
        } else {
            ui.label(RichText::new("Volume: — (import a part)").color(theme::MUTED).size(12.0));
            ui.label(RichText::new("Bounding box: —").color(theme::MUTED).size(12.0));
        }
    }

    fn supports_center(&mut self, ui: &mut egui::Ui) {
        let gen_reason = resin_ui::generate_disabled_reason(&self.resin, &self.state.support, &self.state.lift_mm);
        let opt_reason = resin_ui::optimize_disabled_reason(&self.resin, &self.state.support, &self.state.lift_mm);
        ui.horizontal(|ui| {
            if self.resin_generate.is_running() {
                if ui.button("Cancel generate").on_hover_text("Stop support generation at the next layer or stage check.").clicked() {
                    self.resin_generate.cancel();
                    self.state.status = "Cancelling support generation…".to_string();
                }
            } else if resin_ui::primary_button(ui, "Generate supports", gen_reason.as_deref()) {
                self.generate_resin_supports(false);
            }
            ui.add_space(8.0);
            if resin_ui::primary_button(ui, "Optimize supports", opt_reason.as_deref()) {
                self.generate_resin_supports(true);
            }
        });
        if self.resin_generate.is_running() {
            if let Some(text) = self.resin_generate.progress_text() {
                let frac = self.resin_generate.progress_fraction().unwrap_or(0.0);
                ui.add(egui::ProgressBar::new(frac).text(text).desired_width(ui.available_width()));
            }
        } else {
            resin_ui::show_disabled_reason(ui, opt_reason.as_deref().or(gen_reason.as_deref()));
        }
        if let Some(note) = &self.resin.last_generate_note {
            ui.label(RichText::new(note).size(12.0));
        }
        if let Some(summary) = &self.resin.optimize_summary {
            ui.label(RichText::new(summary).size(12.0));
        }
        for warning in &self.resin.warnings.clone() {
            ui.label(RichText::new(warning).color(theme::OFF_BED).size(11.0));
        }
        ui.add_space(4.0);
        // View chips and Fit all live on the 3D viewport chrome.
        ui.label(
            RichText::new(
                "Click the part surface to add a support. Drag a tip to move it. Press Delete (or use the Delete tool) to remove the selection. Ctrl+Z undoes an edit.",
            )
            .color(theme::MUTED)
            .size(11.0),
        );
        self.show_resin_viewport(ui, self.resin.view.caption());
    }

    fn supports_properties(&mut self, ui: &mut egui::Ui) {
        let dark = self.state.dark_theme;
        resin_ui::show_supports_properties(ui, &mut self.resin, &mut self.state.support, &mut self.state.lift_mm, dark);
        self.state.support.selected_count = resin_ui::selected_count(&self.resin);
        ui.separator();
        ui.label(RichText::new(format!("Selected: {} support(s)", self.state.support.selected_count)).strong().size(13.0));
        if let Some(index) = self.resin.selected_point
            && let Some(point) = self.resin.points.get(index)
        {
            ui.label(RichText::new(format!("#{index}: ({:.3}, {:.3}, {:.3}) mm", point.x, point.y, point.contact_z)).size(12.0));
        }
    }

    fn prepare_fdm_screenshot(&mut self, name: &str) {
        let wanted = if name.contains("wave") {
            "fff/example_wave.fff.json"
        } else if name.contains("support") {
            "fff/example_support.fff.json"
        } else if name.contains("gyroid") {
            "fff/example_gyroid.fff.json"
        } else if name.contains("bridge") {
            "fff/example_bridge.fff.json"
        } else {
            "fff/example.fff.json"
        };
        let Some(path) = screenshot_part_path(wanted) else {
            self.state.status = format!("examples/{wanted} not found");
            return;
        };
        if !self.fdm.sliced() || self.fdm.job_path.as_deref() != Some(path.as_path()) {
            self.open_fff_job(&path);
            self.slice_fdm();
        }
        let last = self.fdm.layers.len().saturating_sub(1);
        self.fdm.single = false;
        self.fdm.travels = false;
        // First and last layers that print a feature, for the bridge views.
        let has = |l: &campanion_view::FffLayerView, feature: PrintFeature| l.runs.iter().any(|r| r.feature == Some(feature));
        let first_with = |feature: PrintFeature| self.fdm.layers.iter().position(|l| has(l, feature)).unwrap_or(last);
        let last_with = |feature: PrintFeature| self.fdm.layers.iter().rposition(|l| has(l, feature)).unwrap_or(last);
        let standard = if name.contains("wave-layer-above") {
            // The layer over the waves, from above: the skin that the fronts carry.
            self.fdm.layer = (first_with(PrintFeature::WaveOverhang) + 1).min(last);
            self.fdm.single = true;
            campanion_view::StandardView::Top
        } else if name.contains("wave-layer-hole-zoom") || name.contains("wave-layer-corner-zoom") {
            // Close-ups of the first wave layer: fronts parting round the hole and meeting
            // behind it; fronts bending round the post's corner.
            self.fdm.layer = first_with(PrintFeature::WaveOverhang);
            self.fdm.single = true;
            campanion_view::StandardView::Top
        } else if name.contains("wave-layer-top") || name.contains("wave-layer-travels") {
            // The first wave layer alone, from above: fronts from the post's edges, round its
            // corner, the hole and the notch (travels in a second view).
            self.fdm.layer = first_with(PrintFeature::WaveOverhang);
            self.fdm.single = true;
            self.fdm.travels = name.contains("travels");
            campanion_view::StandardView::Top
        } else if name.contains("wave-layer-iso") {
            self.fdm.layer = first_with(PrintFeature::WaveOverhang);
            campanion_view::StandardView::Iso
        } else if name.contains("support-interface") {
            // Every layer up to the top interface layer, from the side.
            self.fdm.layer = last_with(PrintFeature::SupportInterface);
            campanion_view::StandardView::Iso
        } else if name.contains("support-gap-fill") {
            // One support layer from above: support, travel round the post, anchored infill
            // in the post and gap fill in the fin.
            self.fdm.layer = (first_with(PrintFeature::Support) + 20).min(last_with(PrintFeature::Support));
            self.fdm.single = true;
            self.fdm.travels = true;
            campanion_view::StandardView::Top
        } else if name.contains("internal-bridge-layer") {
            // The deck's own internal bridge over its sparse infill (the last one).
            self.fdm.layer = last_with(PrintFeature::InternalBridge);
            self.fdm.single = true;
            campanion_view::StandardView::Top
        } else if name.contains("bridge-layer") {
            self.fdm.layer = first_with(PrintFeature::Bridge);
            self.fdm.single = true;
            self.fdm.travels = true;
            campanion_view::StandardView::Top
        } else if name.contains("travel-routing") {
            self.fdm.layer = 24.min(last);
            self.fdm.single = true;
            self.fdm.travels = true;
            campanion_view::StandardView::Top
        } else if name.contains("first-layer") {
            self.fdm.layer = 0;
            self.fdm.single = true;
            self.fdm.travels = true;
            campanion_view::StandardView::Top
        } else if name.contains("layer-25") {
            self.fdm.layer = 24.min(last);
            self.fdm.travels = true;
            campanion_view::StandardView::Iso
        } else if name.contains("top-skin") {
            self.fdm.layer = last;
            self.fdm.single = true;
            campanion_view::StandardView::Top
        } else {
            self.fdm.layer = last;
            campanion_view::StandardView::Iso
        };
        self.fdm_view3d = View3d::default();
        self.fdm_view3d.set_standard(standard);
        self.fdm_view3d.user_adjusted = false;
        if name.contains("wave-layer-hole-zoom") {
            self.fdm_view3d.pending_zoom = Some((3.5, 0.62, 0.25));
        } else if name.contains("wave-layer-corner-zoom") {
            self.fdm_view3d.pending_zoom = Some((3.5, 0.63, 0.8));
        }
        // The settings form opens empty: no host or credential is ever filled in for the user.
        self.prusalink.editing = name.contains("prusalink");
        if name.contains("export") {
            self.state.set_workspace(Workspace::Fdm);
            self.focus_export_stage();
        }
    }

    fn open_fff_job(&mut self, path: &Path) {
        self.fdm.open(path);
        self.state.set_workspace(Workspace::Fdm);
        let _ = self.state.set_tab(ModeTab::Slice);
        self.state.remember_open(path.to_path_buf());
        if self.state.export_name.is_empty()
            && let Some(stem) = path.file_stem().and_then(|stem| stem.to_str())
        {
            self.state.export_name = stem.trim_end_matches(".fff").to_string();
        }
        self.state.status = format!("Opened FDM job {} — press Slice", path.display());
        self.file_dialog = None;
    }

    fn slice_fdm(&mut self) {
        self.fdm.slice(&self.profile_store);
        self.fdm_view3d = View3d::default();
        self.fdm_view3d.set_standard(campanion_view::StandardView::Iso);
        self.fdm_view3d.user_adjusted = false;
        self.state.status = match &self.fdm.error {
            Some(err) => format!("Slice failed: {err}"),
            None => format!("Sliced {} layer(s)", self.fdm.layers.len()),
        };
    }

    fn export_fdm(&mut self) {
        if self.fdm.gcode.is_empty() {
            self.state.status = "Slice the FDM job before exporting".to_string();
            return;
        }
        match export_destination(&self.state.export_path, &self.state.export_name, ".gcode") {
            Ok(path) => {
                self.state.status = match write_gcode(&path, &self.fdm.gcode) {
                    Ok(()) => format!("Wrote {}", path.display()),
                    Err(err) => err,
                };
            }
            Err(err) => self.state.status = err,
        }
    }

    fn fdm_slice_tab(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            let reason = if self.fdm.job_path.is_none() { Some("Open a campanion-fff/1 job first (File → Open job…)") } else { None };
            if resin_ui::primary_button(ui, "Slice", reason) {
                self.slice_fdm();
            }
            ui.add_space(8.0);
            if let Some(path) = &self.fdm.job_path {
                ui.label(RichText::new(format!("Job: {}", path.display())).size(12.0));
            }
        });
        ui.label(RichText::new(crate::session::GUI_PREVIEW_NOTICE).color(theme::MUTED).size(11.0));
        if self.fdm.sliced() && !ui.ctx().egui_wants_keyboard_input() {
            if ui.input(|input| input.key_pressed(egui::Key::ArrowUp)) {
                self.fdm.step(1);
            }
            if ui.input(|input| input.key_pressed(egui::Key::ArrowDown)) {
                self.fdm.step(-1);
            }
        }
        ui.add_space(4.0);
        let avail = ui.available_size();
        ui.horizontal_top(|ui| {
            let side = 230.0f32;
            ui.vertical(|ui| {
                ui.set_width((avail.x - side - 16.0).max(200.0));
                ui.set_height(avail.y);
                if self.fdm.sliced() {
                    let scene = self.fdm.scene();
                    let _ = view3d::show_with_controls(ui, &mut self.fdm_view3d, &scene, "Layer preview (feature colours; lower layers dimmed)");
                } else {
                    placeholder_pane(ui, "Slice to see the paths layer by layer.");
                }
            });
            ui.vertical(|ui| {
                ui.set_width(side);
                egui::ScrollArea::vertical().id_salt("fdm-side").show(ui, |ui| {
                    ui.vertical_centered(|ui| crate::fdm_ui::layer_controls(ui, &mut self.fdm));
                    ui.separator();
                    crate::fdm_ui::legend(ui);
                    ui.separator();
                    crate::fdm_ui::report(ui, &self.fdm);
                });
            });
        });
    }

    fn fdm_export_center(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Exported G-code").strong().size(14.0));
        ui.label(RichText::new(crate::session::GUI_PREVIEW_NOTICE).color(theme::MUTED).size(11.0));
        crate::fdm_ui::report(ui, &self.fdm);
        if self.fdm.gcode.is_empty() {
            placeholder_pane(ui, "Slice the job on the Slice tab to see its G-code here.");
            return;
        }
        ui.horizontal(|ui| {
            ui.label("Save to");
            ui.add(egui::TextEdit::singleline(&mut self.state.export_path).desired_width(260.0).hint_text("folder"));
            ui.label("File name");
            ui.add(egui::TextEdit::singleline(&mut self.state.export_name).desired_width(140.0));
            ui.label(".gcode");
            if ui.button("Export File").clicked() {
                self.export_fdm();
            }
            ui.label(RichText::new(format!("{} lines", self.fdm.gcode.lines().count())).color(theme::MUTED).size(11.0));
        });
        crate::prusalink_ui::show(ui, &mut self.prusalink, &self.profile_store, &self.fdm.gcode, &self.state.export_name);
        ui.separator();
        egui::ScrollArea::vertical().id_salt("fdm-gcode").auto_shrink([false, false]).show(ui, |ui| {
            let shown: String = self.fdm.gcode.lines().take(400).collect::<Vec<_>>().join("\n");
            ui.label(RichText::new(shown).monospace().size(11.0));
            if self.fdm.gcode.lines().count() > 400 {
                ui.label(RichText::new("… (first 400 lines shown; Export File writes all of it)").color(theme::MUTED).size(11.0));
            }
        });
    }

    fn slice_tab(&mut self, ui: &mut egui::Ui) {
        let machine_ok = self.resin_machine_selected();
        let reason = resin_ui::slice_disabled_reason(&self.resin, machine_ok);
        ui.horizontal(|ui| {
            if resin_ui::primary_button(ui, "Slice", reason.as_deref()) {
                self.slice_resin();
            }
            ui.add_space(8.0);
            if ui.button("Choose print settings…").on_hover_text("A sample .pm7m, the same file `campanion resin --params-from` uses.").clicked() {
                self.launch_dialog(DialogKind::ParamsFrom, None);
            }
        });
        resin_ui::show_disabled_reason(ui, reason.as_deref());
        if let Some(path) = &self.resin.params_from {
            ui.label(RichText::new(format!("Print settings from: {}", path.display())).size(12.0));
        }
        if let Some(err) = &self.resin.settings_error {
            ui.label(RichText::new(err).color(theme::OFF_BED).size(11.0));
        }
        if self.resin.sliced {
            ui.label(
                RichText::new(format!("Sliced {} layer(s) with the same slicer as `campanion resin`. NOT printer-tested.", self.state.layer_count))
                    .size(12.0),
            );
            self.slice_islands_bar(ui);
        }
        ui.add_space(6.0);
        ui.columns(3, |columns| {
            if let Some(left) = columns.get_mut(0) {
                left.label(RichText::new("Supported part").strong().size(14.0));
                if self.resin.sliced || self.resin.supported.is_some() {
                    self.show_resin_viewport(left, "Sliced solid (supports and raft included when generated)");
                } else {
                    placeholder_pane(left, "Slice to see the solid that will be printed, including supports and the raft.");
                }
            }
            if let Some(mid) = columns.get_mut(1) {
                mid.set_width(88.0);
                mid.vertical_centered(|ui| {
                    if ui.button("▲").clicked() {
                        let _ = self.state.step_layer(1);
                    }
                    let count = self.state.layer_count;
                    let caption = if count == 0 { "Layer — / —".to_string() } else { format!("Layer {} / {count}", self.state.layer) };
                    ui.label(RichText::new(caption).size(12.0));
                    if count > 0 {
                        let mut layer = self.state.layer;
                        if ui.add(egui::Slider::new(&mut layer, 1..=count).vertical().show_value(false)).changed() {
                            self.state.set_layer(layer);
                        }
                    } else {
                        let mut unused = 0u32;
                        ui.add_enabled(false, egui::Slider::new(&mut unused, 0..=1).vertical().show_value(false));
                    }
                    ui.add(egui::TextEdit::singleline(&mut self.state.layer_text).desired_width(56.0));
                    if ui.input(|input| input.key_pressed(egui::Key::Enter)) {
                        self.state.apply_layer_text();
                    }
                    ui.label(RichText::new("Arrow keys: up / down one layer").color(theme::MUTED).size(10.0));
                    if ui.button("▼").clicked() {
                        let _ = self.state.step_layer(-1);
                    }
                });
            }
            if let Some(right) = columns.get_mut(2) {
                right.label(RichText::new("LCD layer").strong().size(14.0));
                self.show_resin_layer_image(right);
            }
        });
        ui.add_space(8.0);
        ui.horizontal(|ui| {
            let height_label = self
                .resin
                .settings
                .as_ref()
                .map(|s| format!("Layer height: {} mm", s.layer_height_mm))
                .unwrap_or_else(|| "Layer height: — (from the sample / params file)".to_string());
            ui.label(RichText::new(height_label).color(theme::MUTED));
            ui.separator();
            let z_label = self
                .resin
                .settings
                .as_ref()
                .and_then(|s| {
                    if self.state.layer_count == 0 { None } else { Some((f64::from(self.state.layer.saturating_sub(1)) + 0.5) * s.layer_height_mm) }
                })
                .map(|z| format!("Z height: {z:.3} mm"))
                .unwrap_or_else(|| "Z height: —".to_string());
            ui.label(RichText::new(z_label).color(theme::MUTED));
            ui.separator();
            let time_label = self
                .resin
                .settings
                .as_ref()
                .and_then(|s| {
                    if !self.resin.sliced {
                        return None;
                    }
                    let n = self.state.layer_count;
                    let bottom = s.bottom_layers.min(n);
                    let normal = n.saturating_sub(bottom);
                    Some(f64::from(bottom) * s.bottom.exposure_s + f64::from(normal) * s.normal.exposure_s)
                })
                .map(|t| format!("Exposure time: {t:.1} s (lift and settle not included)"))
                .unwrap_or_else(|| "Print time estimate: —".to_string());
            ui.label(RichText::new(time_label).color(theme::MUTED));
        });
        ui.label(RichText::new("Image orientation is unverified until an asymmetric test part is printed.").color(theme::MUTED).size(11.0));
    }

    /// Island summary and jump buttons for the Slice tab.
    fn slice_islands_bar(&mut self, ui: &mut egui::Ui) {
        let total = self.resin.slice_islands.total();
        let current = self.state.layer.saturating_sub(1) as usize;
        ui.horizontal(|ui| {
            if total == 0 {
                ui.label(RichText::new("Islands: none. Every lit region sits on the layer below or on the plate.").size(12.0));
                return;
            }
            let mut layers: Vec<usize> = self.resin.slice_islands.islands.iter().map(|island| island.layer).collect();
            layers.dedup();
            let area: f64 = self.resin.slice_islands.islands.iter().map(|island| island.pixels as f64).sum::<f64>() * self.resin.pixel_area_mm2;
            ui.label(
                RichText::new(format!(
                    "Islands: {total} region(s) on {} layer(s), {area:.2} mm² in all, start with nothing under them.",
                    layers.len()
                ))
                .color(theme::OFF_BED)
                .size(12.0),
            );
            let prev = self.resin.slice_islands.prev_layer_before(current);
            let next = self.resin.slice_islands.next_layer_after(current);
            let prev_btn = ui.add_enabled(prev.is_some(), egui::Button::new("◀ Previous island"));
            let prev_btn = if prev.is_none() { prev_btn.on_disabled_hover_text("No island below this layer.") } else { prev_btn };
            if let Some(layer) = prev
                && prev_btn.on_hover_text(format!("Go to layer {}", layer + 1)).clicked()
            {
                self.state.set_layer(u32::try_from(layer + 1).unwrap_or(1));
            }
            let next_btn = ui.add_enabled(next.is_some(), egui::Button::new("Next island ▶"));
            let next_btn = if next.is_none() { next_btn.on_disabled_hover_text("No island above this layer.") } else { next_btn };
            if let Some(layer) = next
                && next_btn.on_hover_text(format!("Go to layer {}", layer + 1)).clicked()
            {
                self.state.set_layer(u32::try_from(layer + 1).unwrap_or(1));
            }
        });
    }

    fn cutting_export_center(&mut self, ui: &mut egui::Ui) {
        ui.columns(2, |columns| {
            if let Some(left) = columns.get_mut(0) {
                left.label(RichText::new("Toolpath").strong().size(14.0));
                self.show_viewport_area(left);
            }
            if let Some(right) = columns.get_mut(1) {
                right.label(RichText::new("G-code preview").strong().size(14.0));
                egui::ScrollArea::vertical().id_salt("cutting-gcode-scroll").auto_shrink([false, false]).show(right, |ui| {
                    if self.state.gcode.is_empty() {
                        ui.label(
                            RichText::new("No G-code loaded. Open a .ngc file, or an IR file next to one of the same name.").color(theme::MUTED),
                        );
                    } else {
                        ui.add(egui::TextEdit::multiline(&mut self.state.gcode).code_editor().desired_width(f32::INFINITY));
                    }
                });
            }
        });
    }

    fn resin_export_properties(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Export").strong().size(14.0));
        ui.add_space(6.0);
        ui.label(RichText::new(self.resin_target_text()).size(12.0));
        ui.add_space(8.0);
        if ui.button("Choose print settings…").on_hover_text("A sample .pm7m, the same file `campanion resin --params-from` uses.").clicked() {
            self.launch_dialog(DialogKind::ParamsFrom, None);
        }
        if let Some(path) = &self.resin.params_from {
            ui.label(RichText::new(format!("Settings: {}", path.display())).size(11.0));
        }
        ui.add_space(8.0);
        ui.label(RichText::new("Status").strong().size(13.0));
        ui.label(if self.resin.has_part() { "Part loaded".to_string() } else { "Part — import an STL first".to_string() });
        ui.label(if self.resin.points.is_empty() {
            "Supports — not generated yet (the model would sit on the plate with no raft)".to_string()
        } else {
            format!("{} support(s) included in the slice", self.resin.points.len())
        });
        ui.label(if self.resin.sliced {
            format!("Sliced {} layer(s), ready to write.", self.state.layer_count)
        } else {
            "Slice — not sliced yet".to_string()
        });
        if let Some(path) = &self.resin.last_export_path {
            ui.label(RichText::new(format!("Last written: {}", path.display())).size(11.0));
        }
        ui.add_space(8.0);
        ui.label(
            RichText::new("NOT printer-tested. Check the file on the printer screen and print a test before a real job.")
                .color(theme::MUTED)
                .size(11.0),
        );
        ui.label(RichText::new("Image orientation is unverified until an asymmetric test part is printed.").color(theme::MUTED).size(11.0));
    }

    fn resin_export_center(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Job Summary").strong().size(16.0));
        ui.add_space(8.0);
        ui.label(RichText::new(self.resin_target_text()).size(13.0));
        ui.add_space(8.0);
        let machine_ok = self.resin_machine_selected();
        let reason = resin_ui::export_disabled_reason(&self.resin, machine_ok);
        if resin_ui::primary_button(ui, "Export .pm7m", reason.as_deref()) {
            self.request_resin_export();
        }
        resin_ui::show_disabled_reason(ui, reason.as_deref());
        ui.add_space(8.0);
        let height_value = self
            .resin
            .settings
            .as_ref()
            .map(|s| format!("{} mm", s.layer_height_mm))
            .unwrap_or_else(|| "— (from the sample / params file)".to_string());
        let layers = if self.state.layer_count == 0 { "—".to_string() } else { self.state.layer_count.to_string() };
        let supports = if self.resin.points.is_empty() { "not generated".to_string() } else { format!("{} tip(s)", self.resin.points.len()) };
        let size = self.resin.slice_report.as_ref().map(|r| format!("{:.2} MB", r.bytes as f64 / 1e6)).unwrap_or_else(|| "—".to_string());
        for (label, value) in [
            ("Printer", self.resin_target_short()),
            ("Layers", layers),
            ("Layer height (mm)", height_value),
            ("File size", size),
            ("Supports", supports),
        ] {
            ui.horizontal(|ui| {
                ui.label(RichText::new(label).color(theme::MUTED));
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    ui.label(value);
                });
            });
        }
        ui.separator();
        ui.label(RichText::new("Pre-flight checks").strong().size(13.0));
        ui.label(if self.resin_machine_selected() { "Resin printer selected" } else { "Printer — select a resin printer in the machine selector" });
        ui.label(if self.resin.has_part() { "Part loaded" } else { "Part — import an STL on Orient or via File → Import part…" });
        ui.label(if self.resin.sliced {
            "Slice up to date (supports and raft included when generated)"
        } else {
            "Slice — not sliced yet (Slice tab)"
        });
        ui.label(if self.resin.points.is_empty() { "Supports — not generated yet (Supports tab)" } else { "Supports generated" });
        ui.label(if self.resin.has_print_settings() {
            "Print settings loaded from a sample .pm7m"
        } else {
            "Print settings — choose a sample .pm7m"
        });
        ui.label(
            RichText::new("NOT printer-tested. Check the file on the printer screen and print a test before a real job.")
                .color(theme::MUTED)
                .size(11.0),
        );
        ui.label(RichText::new("Image orientation is unverified until an asymmetric test part is printed.").color(theme::MUTED).size(11.0));
    }

    fn export_form(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Export").strong().size(14.0));
        ui.add_space(6.0);
        ui.label("Post");
        let current = if self.session.post_id.is_empty() { "Choose a post".to_string() } else { self.session.post_id.clone() };
        let process = self.current_process_id().unwrap_or("").to_string();
        let include = self.session.post_id.clone();
        let posts = if process.is_empty() { list_posts() } else { list_posts_for_process(&process, Some(include.as_str())) };
        egui::ComboBox::from_id_salt("post-id").selected_text(current).width(200.0).show_ui(ui, |ui| {
            for (id, name, _) in posts {
                if ui.selectable_label(self.session.post_id == id, format!("{id} ({name})")).clicked() {
                    self.session.post_id = id;
                    self.rebuild_play_index();
                }
            }
        });
        if !process.is_empty() {
            ui.label(RichText::new("Posts shown are those documented for this head.").color(theme::MUTED).size(11.0));
        }
        if self.session.machine_profile.trim().is_empty() && self.session.machine_path.trim().is_empty() {
            ui.add_space(4.0);
            ui.label(RichText::new(campanion_cli::GENERIC_OUTPUT_WARNING).color(theme::OVERRIDE).size(11.0));
        }
        if ui.button("Preview G-code").clicked() {
            self.preview_gcode();
        }
        ui.add_space(6.0);
        ui.label("Format");
        ui.add(egui::TextEdit::singleline(&mut self.state.export_format).desired_width(200.0));
        ui.label("File name");
        ui.add(egui::TextEdit::singleline(&mut self.state.export_name).desired_width(200.0));
        ui.label("Save to");
        ui.add(egui::TextEdit::singleline(&mut self.state.export_path).desired_width(200.0));
        ui.checkbox(&mut self.state.embed_thumbnail, "Embed thumbnail preview");
        ui.label(RichText::new("Thumbnail embedding is not written for G-code.").color(theme::MUTED).size(11.0));
        ui.add_space(8.0);
        self.show_preflight_checks(ui);
        ui.add_space(8.0);
        let checks = session_checks(&self.session, self.document.as_ref(), Some(&self.profile_store), self.current_process_id());
        let blocked = blocks_export(&checks);
        let export = egui::Button::new(RichText::new("Export File").color(Color32::WHITE)).fill(theme::ACCENT).min_size(Vec2::new(200.0, 28.0));
        if ui.add_enabled(!blocked, export).clicked() {
            self.export_gcode();
        }
        if blocked {
            ui.label(RichText::new("Export is blocked until the errors above are fixed.").color(theme::OFF_BED).size(11.0));
        }
        ui.add_space(6.0);
        ui.add_enabled(false, egui::Button::new("Send to printer").min_size(Vec2::new(200.0, 28.0)));
        ui.label(RichText::new("coming later").color(theme::MUTED).size(11.0));
        self.show_messages(ui);
    }

    fn stream_connect(&mut self) {
        match run_stream::stream_mode_from_session(&self.session, &self.profile_store, self.state.safe_mode) {
            Ok(mode) => match RunConnection::connect(&self.state.port, &self.state.baud, mode) {
                Ok((mut conn, events)) => {
                    run_stream::apply_events(&mut self.state, &events, &mut conn);
                    self.state.connected = true;
                    self.state.status = "Connected".to_string();
                    self.run_conn = Some(conn);
                }
                Err(err) => self.state.status = err,
            },
            Err(err) => self.state.status = err,
        }
    }

    fn stream_disconnect(&mut self) {
        if let Some(mut conn) = self.run_conn.take() {
            match conn.close() {
                Ok(events) => run_stream::apply_events(&mut self.state, &events, &mut conn),
                Err(err) => self.state.status = err,
            }
        }
        self.state.connected = false;
        if !self.state.status.contains("not complete") {
            self.state.status = "Disconnected".to_string();
        }
    }

    fn preflight_blocks_motion(&self) -> Option<String> {
        let checks = session_checks(&self.session, self.document.as_ref(), Some(&self.profile_store), self.current_process_id());
        if blocks_export(&checks) { Some("pre-flight has errors; no motion is sent until they are fixed".to_string()) } else { None }
    }

    fn handle_stream_result(&mut self, result: Result<Vec<campanion_stream::StreamEvent>, String>) {
        match result {
            Ok(events) => {
                if let Some(conn) = self.run_conn.as_mut() {
                    run_stream::apply_events(&mut self.state, &events, conn);
                }
                if let Some(line) = self.run_conn.as_ref().and_then(|conn| conn.last_acked_program_line()) {
                    self.seek_gcode_line(line);
                }
            }
            Err(err) => {
                self.state.status = err;
                if self.state.status.contains("disconnected") {
                    self.state.connected = false;
                    self.run_conn = None;
                }
            }
        }
    }

    fn stream_start(&mut self) {
        if let Some(err) = self.preflight_blocks_motion() {
            self.state.status = err;
            return;
        }
        if self.state.gcode.trim().is_empty() {
            self.generate_and_post();
        }
        if self.state.gcode.trim().is_empty() {
            self.state.status = "Start needs posted G-code; plan and post the job first".to_string();
            return;
        }
        let lines: Vec<String> = self.state.gcode.lines().map(str::to_string).collect();
        self.state.run_lines = crate::gcode_line_count(&self.state.gcode);
        self.state.run_line = 0;
        let result = match self.run_conn.as_mut() {
            Some(conn) => conn.start(lines, JobKind::Program),
            None => Err("Start needs a connected controller".to_string()),
        };
        if result.is_ok() {
            let _ = self.state.start_run();
        }
        self.handle_stream_result(result);
    }

    fn stream_frame(&mut self) {
        if let Some(err) = self.preflight_blocks_motion() {
            self.state.status = err;
            return;
        }
        let feed = match run_stream::parse_jog_or_frame_feed(&self.state.frame_feed) {
            Ok(feed) => feed,
            Err(err) => {
                self.state.status = err;
                return;
            }
        };
        let Some(scene) = self.scene.as_ref() else {
            self.state.status = "Frame needs a planned toolpath".to_string();
            return;
        };
        let Some((min, max)) = projected_bounds(scene, Projection::Top).or(scene.bounds) else {
            self.state.status = "Frame needs a planned toolpath with bounds".to_string();
            return;
        };
        let bounds = match FrameBounds::new(min[0], min[1], max[0], max[1]) {
            Ok(bounds) => bounds,
            Err(err) => {
                self.state.status = err;
                return;
            }
        };
        let lines = match frame_program(bounds, feed) {
            Ok(lines) => lines,
            Err(err) => {
                self.state.status = err;
                return;
            }
        };
        let result = match self.run_conn.as_mut() {
            Some(conn) => conn.start(lines, JobKind::Frame),
            None => Err("Frame needs a connected controller".to_string()),
        };
        self.handle_stream_result(result);
    }

    fn stream_pause(&mut self) {
        let result = match self.run_conn.as_mut() {
            Some(conn) => conn.pause(),
            None => Err("Pause needs a connected controller".to_string()),
        };
        self.handle_stream_result(result);
    }

    fn stream_resume(&mut self) {
        let result = match self.run_conn.as_mut() {
            Some(conn) => conn.resume(),
            None => Err("Resume needs a connected controller".to_string()),
        };
        self.handle_stream_result(result);
    }

    fn stream_stop(&mut self) {
        let result = match self.run_conn.as_mut() {
            Some(conn) => conn.stop(),
            None => {
                self.state.stop_run();
                return;
            }
        };
        self.handle_stream_result(result);
    }

    fn stream_jog(&mut self, axis: usize, sign: i32) {
        let feed = match run_stream::parse_jog_or_frame_feed(&self.state.jog_feed) {
            Ok(feed) => feed,
            Err(err) => {
                self.state.status = err;
                return;
            }
        };
        let delta = self.state.jog_step_mm * f64::from(sign.signum());
        let result = match self.run_conn.as_mut() {
            Some(conn) => conn.jog(axis, delta, feed),
            None => Err("Jog needs a connected controller".to_string()),
        };
        self.handle_stream_result(result);
    }

    fn stream_unlock(&mut self) {
        let result = match self.run_conn.as_mut() {
            Some(conn) => conn.unlock_after_confirm(),
            None => Err("$X needs a connected controller".to_string()),
        };
        self.handle_stream_result(result);
    }

    fn tick_stream(&mut self, ctx: &egui::Context) {
        if self.run_conn.is_none() {
            return;
        }
        let _ = self.tick_stream_once(false);
        ctx.request_repaint_after(std::time::Duration::from_millis(50));
    }

    fn tick_stream_once(&mut self, force_status: bool) -> Result<(), String> {
        let events = match self.run_conn.as_mut() {
            Some(conn) => conn.tick(force_status)?,
            None => return Ok(()),
        };
        if let Some(conn) = self.run_conn.as_mut() {
            run_stream::apply_events(&mut self.state, &events, conn);
        }
        if let Some(line) = self.run_conn.as_ref().and_then(|conn| conn.last_acked_program_line()) {
            self.seek_gcode_line(line);
        }
        Ok(())
    }

    fn run_alarm_panel(&mut self, ui: &mut egui::Ui) {
        let Some(conn) = self.run_conn.as_ref() else {
            return;
        };
        if conn.phase() != campanion_stream::HostPhase::Alarm && !self.state.in_alarm {
            return;
        }
        ui.label(RichText::new("Alarm").strong().color(theme::OFF_BED).size(13.0));
        if let Some((code, text)) = conn.last_alarm() {
            ui.label(RichText::new(format!("ALARM:{code}")).color(theme::OFF_BED).size(12.0).monospace());
            ui.label(RichText::new(text).color(theme::OFF_BED).size(11.0));
        } else {
            ui.label(RichText::new("Controller is in alarm.").color(theme::OFF_BED).size(11.0));
        }
        if let Some((code, text)) = conn.last_error() {
            ui.label(RichText::new(format!("error:{code}")).color(theme::OFF_BED).size(12.0).monospace());
            ui.label(RichText::new(text).color(theme::OFF_BED).size(11.0));
        }
        ui.label(RichText::new("$X unlock requires confirm.").color(theme::OFF_BED).size(11.0));
        if ui.button("Confirm $X unlock").clicked()
            && let Some(conn) = self.run_conn.as_mut()
        {
            conn.confirm_unlock = true;
        }
        let confirmed = self.run_conn.as_ref().is_some_and(|conn| conn.confirm_unlock);
        ui.add_enabled_ui(confirmed, |ui| {
            if ui.button("Send $X").clicked() {
                self.stream_unlock();
            }
        });
        ui.add_space(6.0);
        ui.separator();
        ui.add_space(4.0);
    }

    fn run_left(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Machine").strong().size(14.0));
        ui.label(RichText::new(STREAM_HARDWARE_NOTICE).color(theme::OVERRIDE).size(10.0));
        ui.label("Port");
        let ports = run_stream::available_ports(self.screenshot.is_some());
        let current_port = self.state.port.clone();
        egui::ComboBox::from_id_salt("run-port")
            .selected_text(if current_port.is_empty() { "Select a port".to_string() } else { current_port })
            .width(180.0)
            .show_ui(ui, |ui| {
                for port in &ports {
                    if ui.selectable_label(self.state.port == *port, port).clicked() {
                        self.state.port = port.clone();
                    }
                }
            });
        if ui.button("Refresh ports").clicked() {
            self.state.status = format!("{} port(s) found", run_stream::available_ports(self.screenshot.is_some()).len());
        }
        ui.label(
            RichText::new("Linux: membership in the dialout group is typically required to open a USB serial device.").color(theme::MUTED).size(10.0),
        );
        ui.label("Baud");
        let baud_choices = ["115200 (Grbl documented)", "57600", "38400", "19200", "9600"];
        let baud_label = if self.state.baud.is_empty() { "Select or type a baud rate".to_string() } else { self.state.baud.clone() };
        egui::ComboBox::from_id_salt("run-baud").selected_text(baud_label).width(180.0).show_ui(ui, |ui| {
            for choice in baud_choices {
                if ui.selectable_label(self.state.baud == choice, choice).clicked() {
                    self.state.baud = choice.to_string();
                }
            }
        });
        ui.add(egui::TextEdit::singleline(&mut self.state.baud).desired_width(180.0).hint_text("baud rate"));
        ui.checkbox(&mut self.state.safe_mode, "Send-response safe mode (no RX buffer required)");
        ui.label(
            RichText::new("Character-counting needs an RX buffer on the machine profile. Safe mode waits for ok or error after each line.")
                .color(theme::MUTED)
                .size(10.0),
        );
        ui.horizontal(|ui| {
            if self.state.connected {
                if ui.button("Disconnect").clicked() {
                    self.stream_disconnect();
                }
                ui.label(RichText::new("Connected").color(theme::START));
            } else if ui.button("Connect").clicked() {
                self.stream_connect();
            }
        });
        ui.separator();
        ui.horizontal(|ui| {
            ui.label("Position");
            let work = self.state.dro_work;
            if ui.selectable_label(work, "Work").clicked() {
                self.state.dro_work = true;
            }
            if ui.selectable_label(!work, "Machine").clicked() {
                self.state.dro_work = false;
            }
        });
        let dro = self.state.dro();
        for (axis, value) in ["X", "Y", "Z"].iter().zip(dro.iter()) {
            ui.label(format!("{axis}  {value:.3} mm"));
        }
        ui.separator();
        ui.label(RichText::new("Jog").strong().size(13.0));
        let enabled = self.state.can_jog();
        if !self.state.connected {
            ui.label(RichText::new("Connect a controller to jog, frame, start, or use STOP.").color(theme::MUTED).size(11.0));
        } else if !enabled {
            ui.label(RichText::new("Jog is locked while running, in hold, or in alarm.").color(theme::MUTED).size(11.0));
        }
        ui.label("Jog feed (mm/min)");
        ui.add_enabled_ui(enabled, |ui| {
            ui.add(egui::TextEdit::singleline(&mut self.state.jog_feed).desired_width(180.0).hint_text("required, not assumed"));
        });
        ui.add_enabled_ui(enabled, |ui| {
            if !enabled {
                ui.visuals_mut().widgets.inactive.fg_stroke.color = theme::MUTED;
                ui.visuals_mut().widgets.inactive.weak_bg_fill = theme::PANEL;
                ui.visuals_mut().override_text_color = Some(theme::MUTED);
            }
            ui.horizontal(|ui| {
                ui.add_space(28.0);
                if jog_pad_button(ui, "↑", enabled).clicked() {
                    self.stream_jog(1, 1);
                }
            });
            ui.horizontal(|ui| {
                if jog_pad_button(ui, "←", enabled).clicked() {
                    self.stream_jog(0, -1);
                }
                if jog_pad_button(ui, "→", enabled).clicked() {
                    self.stream_jog(0, 1);
                }
            });
            ui.horizontal(|ui| {
                ui.add_space(28.0);
                if jog_pad_button(ui, "↓", enabled).clicked() {
                    self.stream_jog(1, -1);
                }
                ui.add_space(12.0);
                if jog_pad_button(ui, "Z+", enabled).clicked() {
                    self.stream_jog(2, 1);
                }
                if jog_pad_button(ui, "Z−", enabled).clicked() {
                    self.stream_jog(2, -1);
                }
            });
        });
        ui.horizontal(|ui| {
            ui.label("Step");
            for step in JOG_STEPS_MM {
                let selected = (self.state.jog_step_mm - step).abs() < 1e-12;
                if ui.selectable_label(selected, format!("{step}")).clicked() {
                    self.state.jog_step_mm = step;
                }
            }
            ui.label("mm");
        });
        ui.horizontal(|ui| {
            ui.add_enabled_ui(false, |ui| {
                let _ = ui.button("Home");
                let _ = ui.button("Set Origin");
            });
        });
        ui.label(RichText::new("Home ($H) and Set Origin are not sent in this slice.").color(theme::MUTED).size(11.0));
    }

    fn run_right(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Job").strong().size(14.0));
        ui.add_space(4.0);
        self.run_alarm_panel(ui);
        ui.label("Frame feed (mm/min)");
        ui.add(egui::TextEdit::singleline(&mut self.state.frame_feed).desired_width(180.0).hint_text("required, laser stays off"));
        ui.add_enabled_ui(self.state.can_frame(), |ui| {
            if ui.add(egui::Button::new("Frame").min_size(Vec2::new(180.0, 26.0))).clicked() {
                self.stream_frame();
            }
        });
        ui.label(RichText::new("Frame traces the job bounding box with M5/S0 at the feed you entered.").color(theme::MUTED).size(11.0));
        let can_start = self.state.can_start();
        ui.add_enabled_ui(can_start, |ui| {
            let fill = if can_start { theme::START } else { theme::MUTED };
            let start = egui::Button::new(RichText::new("Start").color(Color32::WHITE)).fill(fill).min_size(Vec2::new(180.0, 28.0));
            if ui.add(start).clicked() {
                self.stream_start();
            }
        });
        ui.add_enabled_ui(self.state.can_pause() || self.state.run == RunPhase::Paused, |ui| {
            let label = if self.state.run == RunPhase::Paused { "Resume" } else { "Pause" };
            if ui.add(egui::Button::new(label).min_size(Vec2::new(180.0, 28.0))).clicked() {
                if self.state.run == RunPhase::Paused {
                    self.stream_resume();
                } else {
                    self.stream_pause();
                }
            }
        });
        let phase = if !self.state.connected {
            "Not connected".to_string()
        } else {
            match self.state.run {
                RunPhase::Idle => "Idle".to_string(),
                RunPhase::Running => "Running".to_string(),
                RunPhase::Paused => "Hold".to_string(),
                RunPhase::Stopped => "Stopped — last line kept".to_string(),
                RunPhase::Finished => "Finished".to_string(),
            }
        };
        ui.label(RichText::new(phase).color(theme::MUTED).size(12.0));
        ui.label(format!("Line {} / {}", self.state.run_line, self.state.run_lines));
        self.show_preflight_checks(ui);
        ui.separator();
        ui.label(RichText::new("Console").strong().size(13.0));
        egui::ScrollArea::vertical().id_salt("run-console-scroll").max_height(180.0).stick_to_bottom(true).show(ui, |ui| {
            if let Some(conn) = &self.run_conn {
                if conn.console.is_empty() {
                    ui.label(RichText::new("Connected. Waiting for messages.").color(theme::MUTED).size(11.0).monospace());
                } else {
                    for line in &conn.console {
                        ui.label(RichText::new(line).size(11.0).monospace());
                    }
                }
            } else {
                ui.label(RichText::new("Not connected.").color(theme::MUTED).size(11.0).monospace());
            }
        });
    }

    fn load_resin_part(&mut self, path: &Path) {
        match std::fs::read(path) {
            Ok(bytes) => match campanion_mesh::parse_stl(&bytes) {
                Ok(mesh) => {
                    let scene = resin_ui::mesh_xy_scene(&mesh);
                    self.viewport = Some(Viewport::new(&scene));
                    self.scene = Some(scene);
                    self.state.has_scene = true;
                    self.resin.mesh = Some(mesh);
                    self.resin.mesh_path = Some(path.to_path_buf());
                    self.resin.pose = campanion_resin::MeshPose::empty();
                    self.resin.invalidate_pose();
                    self.state.position_mm = [UserField::empty(), UserField::empty(), UserField::empty()];
                    self.state.rotation_deg = [UserField::empty(), UserField::empty(), UserField::empty()];
                    self.resin.points.clear();
                    self.resin.zones = None;
                    self.resin.features = None;
                    self.resin.supported = None;
                    self.resin.points_dirty = false;
                    self.resin.invalidate_solids();
                    self.resin.invalidate_slice();
                    self.resin_view3d = View3d::default();
                    self.state.remember_open(path.to_path_buf());
                    if self.state.export_name.is_empty()
                        && let Some(stem) = path.file_stem().and_then(|stem| stem.to_str())
                    {
                        self.state.export_name = stem.to_string();
                    }
                    self.state.status = format!("Opened {} for resin. Continue on Orient, then Supports.", path.display());
                }
                Err(err) => self.state.status = format!("STL: {err}"),
            },
            Err(err) => self.state.status = format!("open {}: {err}", path.display()),
        }
    }

    fn push_resin_undo(&mut self) {
        const LIMIT: usize = 32;
        self.resin_undo.push(self.resin.snapshot());
        if self.resin_undo.len() > LIMIT {
            self.resin_undo.remove(0);
        }
    }

    fn undo_resin(&mut self) {
        let Some(snapshot) = self.resin_undo.pop() else {
            self.state.status = "Nothing to undo".to_string();
            return;
        };
        self.resin.restore(snapshot);
        self.state.status = "Undo".to_string();
    }

    fn delete_resin_point(&mut self) {
        let Some(index) = self.resin.selected_point else {
            self.state.status = "Select a support in the viewport first, or use the Delete tool and click one.".to_string();
            return;
        };
        self.push_resin_undo();
        match campanion_resin::delete_support_point(&mut self.resin.points, index) {
            Ok(_) => {
                self.resin.selected_point = None;
                self.resin.points_dirty = true;
                self.resin.invalidate_slice();
                self.state.status = "Deleted support".to_string();
            }
            Err(err) => self.state.status = err.to_string(),
        }
    }

    fn generate_resin_supports(&mut self, optimize: bool) {
        if self.resin_generate.is_running() {
            return;
        }
        match self.resin_generate.start(&self.resin, self.state.support.clone(), self.state.lift_mm.clone(), optimize) {
            Ok(()) => self.state.status = "Generating supports…".to_string(),
            Err(err) => self.state.status = err,
        }
    }

    fn tick_resin_generate(&mut self, ctx: &egui::Context) {
        if let Some(text) = self.resin_generate.progress_text() {
            self.state.status = text;
        }
        if let Some(result) = self.resin_generate.tick() {
            match result {
                Ok(worker) => {
                    resin_ui::commit_generate_session(&mut self.resin, worker);
                    self.refresh_resin_view();
                    if let Some(note) = &self.resin.last_generate_note {
                        self.state.status = note.clone();
                    }
                }
                Err(err) if err == "cancelled" => self.state.status = "Generate supports cancelled.".to_string(),
                Err(err) => self.state.status = err,
            }
        }
        if self.resin_generate.is_running() {
            ctx.request_repaint();
        }
    }

    fn reset_resin_orient(&mut self) {
        self.state.reset_orient();
        self.resin.pose = campanion_resin::MeshPose::empty();
        if self.resin.has_part() {
            self.resin.invalidate_pose();
        }
    }

    fn slice_resin(&mut self) {
        let machine_ok = self.resin_machine_selected();
        match resin_ui::apply_slice(&mut self.resin, &self.state.support, &self.state.lift_mm, machine_ok) {
            Ok(report) => {
                self.state.layer_count = u32::try_from(report.layers).unwrap_or(1).max(1);
                self.state.set_layer(1);
                let empty = if report.empty_layers > 0 { format!(" {} empty layer(s).", report.empty_layers) } else { String::new() };
                self.state.status = format!(
                    "Sliced {} layer(s) for {}, {:.2} mm tall, {:.3} mL solid.{empty} NOT printer-tested.",
                    report.layers,
                    campanion_resin::M7_MAX.name,
                    report.height_mm,
                    report.volume_ml
                );
            }
            Err(err) => self.state.status = err,
        }
    }

    fn request_resin_export(&mut self) {
        let machine_ok = self.resin_machine_selected();
        if let Some(reason) = resin_ui::export_disabled_reason(&self.resin, machine_ok) {
            self.state.status = reason;
            return;
        }
        let suggested = if self.state.export_name.is_empty() { "output.pm7m".to_string() } else { self.state.export_name.clone() };
        let suggested = if suggested.ends_with(".pm7m") { suggested } else { format!("{suggested}.pm7m") };
        self.launch_dialog(DialogKind::ExportPm7m, Some(&suggested));
    }

    fn export_resin_pm7m_to(&mut self, path: &Path) {
        let machine_ok = self.resin_machine_selected();
        match resin_ui::write_export(&mut self.resin, path, machine_ok) {
            Ok(()) => {
                self.state.remember_open(path.to_path_buf());
                self.state.status = format!(
                    "Wrote {} for {}. NOT printer-tested. Image orientation is unverified until an asymmetric test part is printed.",
                    path.display(),
                    campanion_resin::M7_MAX.name
                );
            }
            Err(err) => self.state.status = err,
        }
    }

    fn load_resin_params(&mut self, path: &Path) {
        match resin_ui::load_params_file(&mut self.resin, path.to_path_buf()) {
            Ok(settings) => {
                self.state.status = format!(
                    "Loaded print settings from {}: layer height {} mm, {} bottom layer(s).",
                    path.display(),
                    settings.layer_height_mm,
                    settings.bottom_layers
                );
            }
            Err(err) => self.state.status = err,
        }
    }

    fn resin_machine_selected(&self) -> bool {
        machines::session_machine(&self.profile_store, &self.session)
            .ok()
            .flatten()
            .is_some_and(|profile| profile.kind == campanion_cli::MachineKind::Resin)
    }

    fn resin_machine_name(&self) -> Option<String> {
        let profile = machines::session_machine(&self.profile_store, &self.session).ok().flatten()?;
        if profile.kind != campanion_cli::MachineKind::Resin {
            return None;
        }
        let name = if profile.name.is_empty() { self.session.machine_profile.clone() } else { profile.name };
        Some(name)
    }

    fn resin_target_short(&self) -> String {
        self.resin_machine_name().unwrap_or_else(|| "no resin printer selected".to_string())
    }

    fn resin_target_text(&self) -> String {
        match self.resin_machine_name() {
            Some(name) => {
                format!("Target printer: {name}. The written file is the {} `.pm7m` format.", campanion_resin::M7_MAX.name)
            }
            None => "Select a resin printer in the machine selector (Manage… to add one).".to_string(),
        }
    }

    fn set_resin_view(&mut self, view: SupportView) {
        self.resin.view = view;
        self.resin_view3d.set_standard(view.standard());
        self.refresh_resin_view();
    }

    fn resin_build_volume(&self) -> Option<BuildVolume> {
        let profile = machines::session_machine(&self.profile_store, &self.session).ok().flatten()?;
        if profile.kind != campanion_cli::MachineKind::Resin {
            return None;
        }
        let xy = profile.screen.or(profile.bed)?;
        let z = profile.bed.and_then(|bed| bed.z).or_else(|| profile.screen.and_then(|screen| screen.z));
        BuildVolume::centered_plate(xy.x, xy.y, z)
    }

    fn refresh_resin_view(&mut self) {
        let mesh = self.resin.supported.as_ref().map(|supported| &supported.mesh).or(self.resin.mesh.as_ref());
        let Some(mesh) = mesh else {
            return;
        };
        let scene = resin_ui::mesh_view_scene(mesh, self.resin.view);
        self.viewport = Some(Viewport::new(&scene));
        self.scene = Some(scene);
        self.state.has_scene = true;
    }

    fn resin_edit_mesh(&self) -> Option<&campanion_mesh::Mesh> {
        self.resin.supported.as_ref().map(|supported| &supported.part).or_else(|| self.resin.display_mesh())
    }

    fn show_resin_layer_image(&mut self, ui: &mut egui::Ui) {
        if !self.resin.sliced || self.resin.layer_images.is_empty() {
            placeholder_pane(ui, "LCD layer image appears here after slicing.");
            return;
        }
        let index = self.state.layer.saturating_sub(1) as usize;
        let Some(image) = self.resin.layer_images.get(index) else {
            placeholder_pane(ui, "That layer is not in this slice.");
            return;
        };
        let islands: Vec<(&[campanion_resin::Span], egui::Color32)> = self
            .resin
            .slice_islands
            .on_layer(index)
            .enumerate()
            .map(|(k, island)| (island.spans.as_slice(), resin_ui::island_color(u32::try_from(k).unwrap_or(0).saturating_add(1))))
            .collect();
        let island_count = islands.len();
        let cached = self.resin.layer_cache.as_ref().filter(|(i, _)| *i == index).map(|(_, preview)| preview.clone());
        let preview = match cached {
            Some(preview) => Ok(preview),
            None => resin_ui::layer_preview_with_islands(image, self.resin.slice_width, self.resin.slice_height, 640, &islands),
        };
        if let Ok(preview) = &preview {
            self.resin.layer_cache = Some((index, preview.clone()));
        }
        match preview {
            Ok(preview) => {
                let (w, h) = (preview.width, preview.height);
                let color = egui::ColorImage::from_rgba_unmultiplied([w as usize, h as usize], &preview.rgba);
                let texture = ui.ctx().load_texture("resin-layer", color, egui::TextureOptions::NEAREST);
                let avail = ui.available_size();
                let avail = egui::vec2(avail.x, (avail.y - 40.0).max(80.0));
                let scale = (avail.x / w as f32).min(avail.y / h as f32).max(0.05);
                let response = ui.image((texture.id(), egui::vec2(w as f32 * scale, h as f32 * scale)));
                let origin = response.rect.min;
                let painter = ui.painter_at(response.rect.expand(8.0));
                for (color, b) in &preview.island_boxes {
                    let rect = egui::Rect::from_min_max(
                        egui::pos2(origin.x + b[0] * scale, origin.y + b[1] * scale),
                        egui::pos2(origin.x + b[2] * scale, origin.y + b[3] * scale),
                    )
                    .expand(4.0);
                    painter.rect_stroke(rect, 2.0, egui::Stroke::new(2.0, *color), egui::StrokeKind::Outside);
                }
                if island_count > 0 {
                    ui.label(
                        RichText::new(format!(
                            "{island_count} island(s) start on this layer with nothing under them (outlined). They will not attach; add supports there."
                        ))
                        .color(theme::OFF_BED)
                        .size(11.0),
                    );
                }
                ui.label(
                    RichText::new(format!(
                        "Zoomed to exposed pixels. Full layer {}×{} px. Orientation unverified.",
                        self.resin.slice_width, self.resin.slice_height
                    ))
                    .color(theme::MUTED)
                    .size(10.0),
                );
            }
            Err(err) => {
                ui.label(RichText::new(err).color(theme::OFF_BED).size(11.0));
            }
        }
    }

    fn show_resin_viewport(&mut self, ui: &mut egui::Ui, caption: &str) {
        if !self.resin.has_part() {
            ui.label(RichText::new(caption).color(theme::MUTED).size(11.0));
            placeholder_pane(ui, "Import a part to place supports.\nFile → Import part… (STL, millimetres)");
            return;
        }
        let layer = self.state.support.layer_height_mm.value.trim().parse::<f64>().ok().filter(|v| *v > 0.0);
        self.resin.ensure_solid_meshes(layer);
        let volume = self.resin_build_volume();
        if volume.is_none() && self.state.workspace == crate::Workspace::Resin && self.state.tab == ModeTab::Supports {
            ui.label(RichText::new("Build volume is hidden: enter the bed or screen size on the machine profile.").color(theme::MUTED).size(11.0));
        }
        let scene = self.resin.scene3(volume);
        let output = view3d::show_with_controls(ui, &mut self.resin_view3d, &scene, caption);
        self.handle_resin_pointer(&output);
        if self.state.tab == ModeTab::Supports
            && let Some((center, radius_px)) = self.resin.brush_hover
        {
            let rect = output.rect;
            let p = self.resin_view3d.camera.project(center, f64::from(rect.width()), f64::from(rect.height()));
            let pos = egui::pos2(rect.left() + p.x as f32, rect.top() + p.y as f32);
            let color = match self.resin.tool {
                SupportEditTool::PaintSupport => egui::Color32::from_rgb(70, 190, 110),
                SupportEditTool::PaintBlock => egui::Color32::from_rgb(220, 70, 70),
                _ => egui::Color32::from_rgb(230, 230, 230),
            };
            let painter = ui.painter_at(rect);
            painter.circle_stroke(pos, radius_px.max(3.0), egui::Stroke::new(2.0, color));
            painter.circle_filled(pos, 2.0, color);
        }
    }

    fn handle_orient_drag(&mut self, output: &view3d::View3dOutput) {
        let Some(pointer) = output.pointer else {
            if output.primary_drag_stopped {
                self.orient_drag = None;
            }
            return;
        };
        let width = f64::from(output.rect.width());
        let height = f64::from(output.rect.height());
        let px = f64::from(pointer.x - output.rect.left());
        let py = f64::from(pointer.y - output.rect.top());
        let z = self.resin.display_mesh().and_then(|mesh| mesh.bounds().ok()).map(|bounds| (bounds.min().z + bounds.max().z) / 2.0).unwrap_or(0.0);
        let Some((wx, wy)) = plane_xy_at_z(self.resin_view3d.camera, px, py, width, height, z) else {
            return;
        };
        if output.primary_drag_started {
            let Some(source) = self.resin.mesh.as_ref() else {
                return;
            };
            let Ok(posed) = campanion_resin::apply_mesh_pose(source, self.resin.pose) else {
                return;
            };
            let Ok(bounds) = posed.bounds() else {
                return;
            };
            let ox = (bounds.min().x + bounds.max().x) / 2.0;
            let oy = (bounds.min().y + bounds.max().y) / 2.0;
            self.orient_drag = Some(OrientDrag { start_x: wx, start_y: wy, origin_x: ox, origin_y: oy });
        }
        if output.primary_dragging
            && let Some(drag) = self.orient_drag
        {
            let step = if self.state.move_step_mm > 0.0 { self.state.move_step_mm } else { 1.0 };
            if let Err(err) = resin_ui::place_session_xy(
                &mut self.resin,
                drag.origin_x + (wx - drag.start_x),
                drag.origin_y + (wy - drag.start_y),
                step,
                &mut self.state.position_mm,
                &mut self.state.rotation_deg,
            ) {
                self.state.status = err;
            }
        }
        if output.primary_drag_stopped {
            self.orient_drag = None;
        }
    }

    fn handle_resin_pointer(&mut self, output: &view3d::View3dOutput) {
        if self.resin.mesh.is_none() {
            return;
        }
        if self.state.workspace == Workspace::Resin && self.state.tab == ModeTab::Orient {
            self.handle_orient_drag(output);
            return;
        }
        if let Some(mark) = self.resin.tool.paint_mark() {
            self.handle_resin_paint(output, mark);
            return;
        }
        self.resin.brush_hover = None;
        let raft_top = self.state.support.raft_thickness_mm.value.trim().parse::<f64>().ok().filter(|v| *v > 0.0).unwrap_or(0.0);
        if output.primary_drag_started
            && let Some(id) = output.hover_hit.and_then(|hit| hit.marker_id)
            && self.resin.tool != SupportEditTool::Add
        {
            self.push_resin_undo();
            self.resin.selected_point = Some(id);
            self.resin.dragging = Some(id);
        }
        if output.primary_dragging
            && let Some(index) = self.resin.dragging
            && (self.resin.tool == SupportEditTool::Direct || self.resin.tool == SupportEditTool::Move)
            && let Some(hit) = output.hover_mesh_hit
            && (hit.role == campanion_view::MeshRole::Part)
            && let Some(mesh) = self.resin_edit_mesh().cloned()
        {
            let _ = campanion_resin::move_support_point(&mut self.resin.points, index, &mesh, hit.point.x, hit.point.y, Some(hit.point.z), raft_top);
            self.resin.points_dirty = true;
            self.resin.invalidate_slice();
        }
        if output.primary_drag_stopped {
            self.resin.dragging = None;
        }
        if let Some(hit) = output.click_hit
            && self.resin.dragging.is_none()
        {
            match self.resin.tool {
                SupportEditTool::Delete => {
                    if let Some(index) = hit.marker_id {
                        self.push_resin_undo();
                        let _ = campanion_resin::delete_support_point(&mut self.resin.points, index);
                        self.resin.selected_point = None;
                        self.state.status = "Deleted support".to_string();
                    }
                }
                SupportEditTool::Move => {
                    self.resin.selected_point = hit.marker_id;
                }
                SupportEditTool::PaintSupport | SupportEditTool::PaintBlock | SupportEditTool::ErasePaint => {}
                SupportEditTool::Add | SupportEditTool::Direct => {
                    if let Some(index) = hit.marker_id {
                        self.resin.selected_point = Some(index);
                    } else if hit.role == campanion_view::MeshRole::Part {
                        self.push_resin_undo();
                        if let Some(mesh) = self.resin_edit_mesh().cloned() {
                            match campanion_resin::add_support_point(
                                &mut self.resin.points,
                                &mesh,
                                hit.point.x,
                                hit.point.y,
                                Some(hit.point.z),
                                raft_top,
                            ) {
                                Ok(index) => {
                                    self.resin.selected_point = Some(index);
                                    self.resin.points_dirty = true;
                                    self.resin.invalidate_slice();
                                    self.state.status = format!("Added support at ({:.3}, {:.3}, {:.3}) mm", hit.point.x, hit.point.y, hit.point.z);
                                }
                                Err(err) => self.state.status = err.to_string(),
                            }
                        }
                    }
                }
            }
        }
        if output.response.hovered()
            && let Some(hit) = output.hover_hit
        {
            let text = if let Some(index) = hit.marker_id
                && let Some(point) = self.resin.points.get(index)
            {
                format!("Support {index}: ({:.3}, {:.3}, {:.3}) mm", point.x, point.y, point.contact_z)
            } else {
                format!("({:.3}, {:.3}, {:.3}) mm", hit.point.x, hit.point.y, hit.point.z)
            };
            output.response.clone().on_hover_ui_at_pointer(move |ui| {
                ui.label(text);
            });
        }
    }

    /// Left-drag paints with the current paint tool. Right and middle drag still orbit and pan.
    fn handle_resin_paint(&mut self, output: &view3d::View3dOutput, mark: campanion_resin::ZoneMark) {
        let reason = resin_ui::paint_disabled_reason(&self.resin, &self.state.support);
        let radius = resin_ui::parse_optional(&self.state.support.brush_radius_mm, "brush radius (mm)").ok().flatten().filter(|r| *r > 0.0);
        let camera = self.resin_view3d.camera;
        let hit = output.hover_mesh_hit.filter(|hit| hit.role == campanion_view::MeshRole::Part);
        self.resin.brush_hover = match (hit, radius) {
            (Some(hit), Some(r)) => Some((hit.point, (r * camera.pixels_per_mm(f64::from(output.rect.height()))) as f32)),
            _ => None,
        };
        let clicked = output.response.clicked_by(egui::PointerButton::Primary);
        let started = output.primary_drag_started || clicked;
        if started && let Some(reason) = &reason {
            self.state.status = reason.clone();
        }
        if let (None, Some(hit), Some(radius)) = (&reason, hit, radius)
            && (output.primary_dragging || clicked)
        {
            if !self.resin_paint_stroke {
                self.push_resin_undo();
                self.resin_paint_stroke = true;
            }
            let view_dir = Some(camera.basis().forward);
            match self.resin.paint_at(hit.point, radius, mark, view_dir) {
                Ok(_) => {
                    let (support, block) = self.resin.zone_counts();
                    self.state.status =
                        format!("Painted: {support} support face(s), {block} no-support face(s). Generate supports to apply the zones.");
                }
                Err(err) => self.state.status = err,
            }
        }
        if output.primary_drag_stopped || clicked || !output.primary_dragging {
            self.resin_paint_stroke = false;
        }
    }

    fn viewport_panel(&mut self, ui: &mut egui::Ui, caption: &str) {
        self.show_viewport(ui, caption);
    }

    fn dialogs(&mut self, ctx: &egui::Context) {
        self.scaffold_dialogs(ctx);
        if let Some(kind) = self.file_dialog {
            let mut open = true;
            let (title, prompt, action) = match kind {
                FileDialogKind::Open => ("Open", "Path to a job, part (DXF/SVG/STEP/STL), IR JSON, or G-code file:", "Open"),
                FileDialogKind::Import => ("Import part", "Path to a DXF, SVG, STEP or STL file:", "Import"),
                FileDialogKind::SaveJob => ("Save job", "Path for a campanion-job/1 file:", "Save"),
                FileDialogKind::ExportGcode => ("Export G-code", "Path for a .ngc or .gcode file:", "Export"),
                FileDialogKind::ParamsFrom => {
                    ("Print settings", "Path to a sample .pm7m (the same file `campanion resin --params-from` uses):", "Load")
                }
                FileDialogKind::ExportPm7m => ("Export .pm7m", "Path for a .pm7m file:", "Export"),
            };
            egui::Window::new(title).open(&mut open).collapsible(false).resizable(false).show(ctx, |ui| {
                ui.label(prompt);
                let cwd = std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."));
                ui.label(RichText::new(format!("Current directory: {}", current_dir_display(&cwd))).color(theme::MUTED).size(11.0));
                ui.label(RichText::new("Relative paths and ~ are accepted.").color(theme::MUTED).size(11.0));
                ui.add(egui::TextEdit::singleline(&mut self.path_text).desired_width(420.0).hint_text("path/to/file"));
                ui.horizontal(|ui| {
                    if ui.button(action).clicked() && !self.path_text.trim().is_empty() {
                        self.confirm_typed_path(kind);
                    }
                    if ui.button("Cancel").clicked() {
                        self.file_dialog = None;
                    }
                });
            });
            if !open {
                self.file_dialog = None;
            }
        }
        show_placeholder_window(ctx, "About CAMpanion", &mut self.about, |ui| {
            ui.label(RichText::new(format!("CAMpanion {}", env!("CARGO_PKG_VERSION"))).strong().size(16.0));
            ui.label("Machine-neutral CAM companion.");
            ui.add_space(6.0);
            ui.label(GUI_PREVIEW_NOTICE);
            ui.label(STREAM_HARDWARE_NOTICE);
            ui.label(
                "The Run tab can stream to a Grbl-class controller over USB serial when you connect. Home and Set Origin are not sent in this slice.",
            );
            ui.add_space(6.0);
            ui.label("Licence: MIT OR Apache-2.0");
        });
        show_placeholder_window(ctx, "Preferences", &mut self.preferences, |ui| {
            ui.label("Units are millimetres.");
            ui.label("The program never ships default power, speed or material values.");
            ui.label("Further preferences will land with the full GUI.");
        });
        if self.machines.is_some() {
            let mut open = true;
            egui::Window::new("Machines").open(&mut open).default_size([960.0, 680.0]).min_size([720.0, 480.0]).resizable(true).show(ctx, |ui| {
                if let Some(manager) = self.machines.as_mut() {
                    manager.show(ui);
                }
            });
            if !open {
                self.machines = None;
                if let Ok(store) = campanion_cli::ProfileStore::from_env() {
                    self.profile_store = store;
                }
            }
        }
    }

    fn tick_screenshots(&mut self, ctx: &egui::Context) {
        let mut switch_to: Option<(Workspace, ModeTab)> = None;
        {
            let Some(job) = self.screenshot.as_mut() else {
                return;
            };
            if let Some(error) = &job.error {
                eprintln!("campanion-gui: screenshot failed: {error}");
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                return;
            }
            if let Ok(image) = job.receiver.try_recv() {
                job.awaiting = false;
                if let Some((_, _, name)) = job.plan.get(job.index) {
                    let path = job.dir.join(name);
                    match save_screenshot(&path, &image) {
                        Ok(()) => {
                            job.written.push(path);
                            job.index += 1;
                            job.frames_waited = 0;
                            switch_to = job.plan.get(job.index).map(|(workspace, tab, _)| (*workspace, *tab));
                        }
                        Err(err) => job.error = Some(err),
                    }
                }
            }
        }
        let shot_name = self.screenshot.as_ref().and_then(|job| job.plan.get(job.index).map(|(_, _, name)| name.clone()));
        if let Some((workspace, tab)) = switch_to {
            self.state.set_workspace(workspace);
            let _ = self.state.set_tab(tab);
            self.prepare_screenshot_frame(shot_name.as_deref());
        }
        let (progress_shot, frames_waited, should_return) = {
            let Some(job) = self.screenshot.as_mut() else {
                return;
            };
            if job.index >= job.plan.len() {
                if !job.finished {
                    for path in &job.written {
                        eprintln!("campanion-gui: wrote {}", path.display());
                    }
                    job.finished = true;
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                }
                return;
            }
            if job.awaiting {
                ctx.request_repaint();
                return;
            }
            job.frames_waited = job.frames_waited.saturating_add(1);
            let progress_shot = job.plan.get(job.index).is_some_and(|(_, _, name)| name.contains("progress"));
            (progress_shot, job.frames_waited, false)
        };
        let _ = should_return;
        if progress_shot {
            // Start the real generate on a background thread, then capture once its progress is visible.
            if !self.resin_generate.is_running() {
                if self.screenshot.as_ref().is_some_and(|job| job.frames_waited <= 2) {
                    self.generate_resin_supports(false);
                    ctx.request_repaint();
                    return;
                }
                if let Some(job) = self.screenshot.as_mut() {
                    job.error = Some("progress screenshot finished before a frame could be captured".to_string());
                }
                ctx.request_repaint();
                return;
            }
            let mid_run = self.resin_generate.progress_fraction().is_some_and(|frac| frac > 0.05 && frac < 0.95);
            let ready = mid_run && self.screenshot.as_ref().is_some_and(|job| job.frames_waited >= 2);
            if !ready {
                ctx.request_repaint();
                return;
            }
        } else if frames_waited < 8 {
            ctx.request_repaint();
            return;
        }
        let Some(job) = self.screenshot.as_mut() else {
            return;
        };
        let sender = job.sender.clone();
        job.awaiting = true;
        ctx.request_screenshot(move |image| {
            let _ = sender.send(image);
        });
        ctx.request_repaint();
    }
}

fn empty_scene_with_bounds(bounds: [f64; 4]) -> Scene {
    Scene {
        strokes: Vec::new(),
        pierces: Vec::new(),
        labels: Vec::new(),
        bounds: Some(([bounds[0], bounds[1]], [bounds[2], bounds[3]])),
        z_range: None,
        total_length: 0.0,
        names: Vec::new(),
        rotary: None,
        lathe: None,
        timeline: Vec::new(),
        head_changes: Vec::new(),
    }
}

fn screenshot_resin_part() -> campanion_mesh::Mesh {
    use campanion_mesh::{Aabb, Mesh, Vec3};
    let mut tris = Vec::new();
    if let Ok(base) = Mesh::new(Aabb::from_corners(Vec3::new(-8.0, -8.0, 0.0), Vec3::new(8.0, 8.0, 4.0)).face_triangles().to_vec()) {
        tris.extend_from_slice(base.triangles());
    }
    if let Ok(island) = Mesh::new(Aabb::from_corners(Vec3::new(16.0, 16.0, 12.0), Vec3::new(22.0, 22.0, 16.0)).face_triangles().to_vec()) {
        tris.extend_from_slice(island.triangles());
    }
    match Mesh::new(tris) {
        Ok(mesh) => mesh,
        Err(_) => match Mesh::new(Aabb::from_corners(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 1.0)).face_triangles().to_vec()) {
            Ok(mesh) => mesh,
            Err(_) => match Mesh::new(Vec::new()) {
                Ok(mesh) => mesh,
                Err(_) => screenshot_resin_part(),
            },
        },
    }
}

fn screenshot_island_part() -> campanion_mesh::Mesh {
    // Screenshot stand-in only: a tall block with a floating block beside it, so the first
    // island layer also shows the main body.
    use campanion_mesh::{Aabb, Mesh, Vec3};
    let mut tris = Vec::new();
    if let Ok(base) = Mesh::new(Aabb::from_corners(Vec3::new(-8.0, -8.0, 0.0), Vec3::new(8.0, 8.0, 20.0)).face_triangles().to_vec()) {
        tris.extend_from_slice(base.triangles());
    }
    if let Ok(island) = Mesh::new(Aabb::from_corners(Vec3::new(16.0, 16.0, 12.0), Vec3::new(22.0, 22.0, 16.0)).face_triangles().to_vec()) {
        tris.extend_from_slice(island.triangles());
    }
    match Mesh::new(tris) {
        Ok(mesh) => mesh,
        Err(_) => screenshot_resin_part(),
    }
}

fn screenshot_dense_resin_part() -> campanion_mesh::Mesh {
    // Screenshot stand-in only. Dense enough that generate stays mid-run for a progress frame.
    use campanion_mesh::{Aabb, Mesh, Triangle, Vec3};
    let mut tris = Vec::new();
    if let Ok(floor) = Mesh::new(Aabb::from_corners(Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 2.0)).face_triangles().to_vec()) {
        tris.extend_from_slice(floor.triangles());
    }
    let div = 48usize;
    for iy in 0..div {
        for ix in 0..div {
            let x0 = -22.0 + 44.0 * ix as f64 / div as f64;
            let x1 = -22.0 + 44.0 * (ix + 1) as f64 / div as f64;
            let y0 = -22.0 + 44.0 * iy as f64 / div as f64;
            let y1 = -22.0 + 44.0 * (iy + 1) as f64 / div as f64;
            tris.push(Triangle { a: Vec3::new(x0, y0, 16.0), b: Vec3::new(x1, y1, 16.0), c: Vec3::new(x1, y0, 16.0) });
            tris.push(Triangle { a: Vec3::new(x0, y0, 16.0), b: Vec3::new(x0, y1, 16.0), c: Vec3::new(x1, y1, 16.0) });
            tris.push(Triangle { a: Vec3::new(x0, y0, 17.0), b: Vec3::new(x1, y0, 17.0), c: Vec3::new(x1, y1, 17.0) });
            tris.push(Triangle { a: Vec3::new(x0, y0, 17.0), b: Vec3::new(x1, y1, 17.0), c: Vec3::new(x0, y1, 17.0) });
        }
    }
    match Mesh::new(tris) {
        Ok(mesh) => mesh,
        Err(_) => screenshot_resin_part(),
    }
}

fn screenshot_offcenter_resin_part() -> campanion_mesh::Mesh {
    // Screenshot stand-in only. Mirrors an imported CAD part whose XY is not plate-centred.
    use campanion_mesh::{Aabb, Mesh, Vec3};
    let mut tris = Vec::new();
    if let Ok(base) = Mesh::new(Aabb::from_corners(Vec3::new(135.0, 70.0, 0.0), Vec3::new(163.0, 96.0, 20.0)).face_triangles().to_vec()) {
        tris.extend_from_slice(base.triangles());
    }
    if let Ok(island) = Mesh::new(Aabb::from_corners(Vec3::new(150.0, 88.0, 28.0), Vec3::new(156.0, 94.0, 32.0)).face_triangles().to_vec()) {
        tris.extend_from_slice(island.triangles());
    }
    match Mesh::new(tris) {
        Ok(mesh) => mesh,
        Err(_) => screenshot_resin_part(),
    }
}

fn screenshot_resin_params_mesh() -> campanion_mesh::Mesh {
    use campanion_mesh::{Aabb, Mesh, Vec3};
    match Mesh::new(Aabb::from_corners(Vec3::new(0.0, 0.0, 0.0), Vec3::new(2.0, 2.0, 1.0)).face_triangles().to_vec()) {
        Ok(mesh) => mesh,
        Err(_) => match Mesh::new(Vec::new()) {
            Ok(mesh) => mesh,
            Err(_) => screenshot_resin_part(),
        },
    }
}

fn fill_screenshot_support_fields(state: &mut GuiState) {
    // Screenshot-only typed values, not shipped defaults.
    let set = |field: &mut UserField, value: &str| field.value = value.to_string();
    set(&mut state.support.layer_height_mm, "0.50");
    set(&mut state.support.detect_cell_mm, "0.50");
    set(&mut state.support.support_spacing_mm, "4.00");
    set(&mut state.support.overhang_angle_deg, "45");
    set(&mut state.support.tip_diameter_mm, "0.60");
    set(&mut state.support.tip_length_mm, "1.20");
    set(&mut state.support.pillar_diameter_mm, "1.20");
    set(&mut state.support.foot_diameter_mm, "3.00");
    set(&mut state.support.foot_height_mm, "0.80");
    set(&mut state.lift_mm, "5.00");
    set(&mut state.support.raft_thickness_mm, "1.50");
    set(&mut state.support.raft_chamfer_angle_deg, "30");
    set(&mut state.support.raft_margin_mm, "3.00");
    set(&mut state.support.raft_corner_relief_mm, "0");
}

fn screenshot_part_path(name: &str) -> Option<PathBuf> {
    let mut candidates = Vec::new();
    if let Ok(cwd) = std::env::current_dir() {
        candidates.push(cwd.join("examples").join(name));
    }
    candidates.push(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples").join(name));
    candidates.into_iter().find(|path| path.is_file())
}

fn save_screenshot(path: &Path, image: &egui::ColorImage) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|err| format!("{}: {err}", parent.display()))?;
    }
    let width = u32::try_from(image.width()).map_err(|_| "screenshot is too wide".to_string())?;
    let height = u32::try_from(image.height()).map_err(|_| "screenshot is too tall".to_string())?;
    let mut rgba = Vec::with_capacity(image.pixels.len().saturating_mul(4));
    for pixel in &image.pixels {
        rgba.extend_from_slice(&pixel.to_array());
    }
    let buffer = image::RgbaImage::from_raw(width, height, rgba).ok_or_else(|| "could not pack screenshot pixels".to_string())?;
    buffer.save(path).map_err(|err| format!("{}: {err}", path.display()))
}

#[allow(dead_code)]
fn screenshot_job_candidates() -> Vec<PathBuf> {
    let mut out = Vec::new();
    if let Ok(cwd) = std::env::current_dir() {
        out.push(cwd.join("examples/laser_rect.job.json"));
    }
    out.push(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/laser_rect.job.json"));
    out
}

fn is_part_ext(ext: &str) -> bool {
    ext.eq_ignore_ascii_case("dxf")
        || ext.eq_ignore_ascii_case("svg")
        || ext.eq_ignore_ascii_case("step")
        || ext.eq_ignore_ascii_case("stp")
        || ext.eq_ignore_ascii_case("stl")
}

fn path_looks_like_job(path: &Path) -> bool {
    path.file_name().and_then(|name| name.to_str()).is_some_and(|name| name.ends_with(".job.json"))
}

fn default_tool_kind(process: Option<SubProcess>, workspace: Workspace) -> ToolKind {
    fields::fields_for(process, workspace).tool_kinds.first().copied().unwrap_or(ToolKind::Diameter)
}

fn tool_kind_label(kind: ToolKind) -> &'static str {
    match kind {
        ToolKind::Kerf => "kerf",
        ToolKind::Diameter => "diameter",
        ToolKind::Wire => "wire",
    }
}

#[allow(dead_code)]
fn screenshot_ir_candidates() -> Vec<PathBuf> {
    let mut out = Vec::new();
    if let Ok(cwd) = std::env::current_dir() {
        out.push(cwd.join("crates/cli/tests/golden/sample.ir.json"));
        out.push(cwd.join("cli/tests/golden/sample.ir.json"));
    }
    out.push(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../cli/tests/golden/sample.ir.json"));
    out
}

fn ribbon_command(ui: &mut egui::Ui, label: &str, selected: bool) -> egui::Response {
    ui.add(ribbon_command_widget(label, selected))
}

fn ribbon_command_widget(label: &str, selected: bool) -> egui::Button<'static> {
    let text =
        if selected { RichText::new(label.to_owned()).strong().size(12.0).color(Color32::WHITE) } else { RichText::new(label.to_owned()).size(12.0) };
    let button = if selected { egui::Button::new(text).fill(theme::ACCENT) } else { egui::Button::new(text) };
    button.min_size(Vec2::new(72.0, 32.0))
}

fn ribbon_group(ui: &mut egui::Ui, title: &str, add_contents: impl FnOnce(&mut egui::Ui)) {
    ui.vertical(|ui| {
        ui.horizontal(|ui| {
            add_contents(ui);
        });
        ui.add_space(2.0);
        ui.label(RichText::new(title).color(theme::MUTED).size(11.0));
    });
}

fn ribbon_group_separator(ui: &mut egui::Ui) {
    ui.add_space(8.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(1.0, RIBBON_GROUP_ROW - 10.0), egui::Sense::hover());
    ui.painter().rect_filled(rect, 0.0, theme::BORDER);
    ui.add_space(8.0);
}

fn jog_pad_button(ui: &mut egui::Ui, label: &str, enabled: bool) -> egui::Response {
    let text = if enabled { RichText::new(label) } else { RichText::new(label).color(theme::MUTED) };
    let mut button = egui::Button::new(text);
    if !enabled {
        button = button.fill(theme::PANEL).stroke(egui::Stroke::new(1.0, theme::MUTED));
    }
    ui.add(button)
}

fn draw_wordmark(ui: &mut egui::Ui) {
    let (rect, _) = ui.allocate_exact_size(Vec2::new(22.0, 22.0), egui::Sense::hover());
    let painter = ui.painter();
    painter.rect_filled(rect, CornerRadius::same(4), Color32::from_rgb(234, 122, 36));
    painter.rect_stroke(rect.shrink(3.0), CornerRadius::same(2), Stroke::new(1.4, Color32::from_rgb(20, 24, 30)), egui::StrokeKind::Inside);
    ui.add_space(6.0);
    ui.label(RichText::new("CAMpanion").strong().size(16.0));
}

fn hotend_signature(tools: &crate::tool_rows::ToolTableState) -> Option<crate::presets::HardwareSignature> {
    let row = tools.visible().into_iter().find(|row| row.editor.kind == Some(crate::tool_editor::ToolKind::Hotend))?;
    let crate::tool_editor::ToolBody::Hotend(fields) = row.editor.body.as_ref()? else {
        return None;
    };
    Some(crate::presets::HardwareSignature {
        nozzle_diameter: fields.nozzle_diameter,
        filament_diameter: fields.filament_diameter,
        hotend_type: fields.hotend_type.clone(),
        nozzle_material: fields.nozzle_material.clone(),
        high_flow: fields.high_flow,
    })
}

fn setup_json(record: &crate::tool_table::MachineRecord) -> serde_json::Map<String, serde_json::Value> {
    let mut body = serde_json::Map::new();
    body.insert("footprint".to_string(), serde_json::Value::String(record.setup.footprint.clone()));
    body.insert("build_area".to_string(), serde_json::Value::String(record.setup.build_area.clone()));
    body.insert("post_processor".to_string(), serde_json::Value::String(record.setup.post_processor.clone()));
    body.insert("firmware".to_string(), serde_json::Value::String(record.setup.firmware.clone()));
    body
}

fn set_default_tool_table(record: &mut crate::tool_table::MachineRecord, name: &str) -> String {
    let copied = record.profiles.get(crate::presets::ProfileKind::ToolPreset, name).map(|source| (source.body.clone(), source.revision));
    let Some((body, revision)) = copied else {
        return format!("no profile named {name}");
    };
    match record.profiles.save(crate::presets::ProfileKind::ToolPreset, crate::machine_ui::default_tool_table_name(), body) {
        Ok(()) => {
            let unchanged = record
                .profiles
                .get(crate::presets::ProfileKind::ToolPreset, name)
                .is_some_and(|profile| profile.revision == revision || name == crate::machine_ui::default_tool_table_name());
            if unchanged {
                format!("{name} is unchanged. {} was updated.", crate::machine_ui::default_tool_table_name())
            } else {
                "The original profile changed, which it should not.".to_string()
            }
        }
        Err(err) => err,
    }
}

fn bar_frame() -> egui::Frame {
    egui::Frame::new().fill(theme::PANEL).inner_margin(egui::Margin::symmetric(6, 2)).stroke(Stroke::new(1.0, theme::BORDER))
}

fn panel_frame() -> egui::Frame {
    egui::Frame::new().fill(theme::PANEL).inner_margin(egui::Margin::same(10)).stroke(Stroke::new(1.0, theme::BORDER))
}

fn tree_line(ui: &mut egui::Ui, label: &str, value: &str) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(format!("{label}:")).color(theme::MUTED).size(12.0));
        ui.label(RichText::new(value).size(12.0));
    });
}

fn expand_bounds(existing: Option<([f64; 2], [f64; 2])>, extra: Option<[f64; 4]>) -> Option<([f64; 2], [f64; 2])> {
    match (existing, extra) {
        (None, None) => None,
        (Some(bounds), None) => Some(bounds),
        (None, Some([x0, y0, x1, y1])) => Some(([x0, y0], [x1, y1])),
        (Some((min, max)), Some([x0, y0, x1, y1])) => Some(([min[0].min(x0), min[1].min(y0)], [max[0].max(x1), max[1].max(y1)])),
    }
}

fn placeholder_pane(ui: &mut egui::Ui, message: &str) {
    let (rect, _) = ui.allocate_exact_size(ui.available_size(), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0, theme::VIEWPORT);
    painter.rect_stroke(rect, 4.0, Stroke::new(1.0, theme::BORDER), egui::StrokeKind::Inside);
    painter.text(rect.center(), egui::Align2::CENTER_CENTER, message, egui::FontId::proportional(13.0), theme::MUTED);
}

fn plane_xy_at_z(camera: campanion_view::Camera, px: f64, py: f64, width: f64, height: f64, z: f64) -> Option<(f64, f64)> {
    let ray = camera.ray_through(px, py, width, height)?;
    if !ray.direction.z.is_finite() {
        return None;
    }
    if ray.direction.z.abs() < 1e-12 {
        return Some((ray.origin.x, ray.origin.y));
    }
    let t = (z - ray.origin.z) / ray.direction.z;
    let point = ray.origin.add(ray.direction.scale(t));
    if !point.x.is_finite() || !point.y.is_finite() {
        return None;
    }
    Some((point.x, point.y))
}

fn field_row(ui: &mut egui::Ui, label: &str, field: &mut UserField, dark: bool) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(label).size(12.0));
        let overridden = field.is_overridden();
        let mut edit = egui::TextEdit::singleline(&mut field.value).desired_width(90.0);
        if overridden {
            edit = edit.text_color(theme::OVERRIDE).background_color(theme::override_fill(dark));
        }
        ui.add(edit);
        if overridden {
            if ui.small_button("Reset").clicked() {
                field.reset();
            }
            if ui.small_button("Save to library").clicked() {
                field.save_to_library();
            }
        }
    });
}

fn show_placeholder_window(ctx: &egui::Context, title: &str, open: &mut bool, body: impl FnOnce(&mut egui::Ui)) {
    if !*open {
        return;
    }
    egui::Window::new(title).open(open).collapsible(false).resizable(false).show(ctx, body);
}

fn draw_timeline_segments(ui: &mut egui::Ui, scene: Option<&Scene>, position: f64, total: f64) {
    let (rect, _) = ui.allocate_exact_size(Vec2::new(ui.available_width(), 22.0), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 3.0, theme::WIDGET);
    let Some(scene) = scene else {
        return;
    };
    if !(total > 0.0) || rect.width() <= 1.0 {
        return;
    }
    let mut cursor = 0.0;
    let mut index = 0usize;
    for stroke in &scene.strokes {
        let start = cursor;
        cursor += stroke.length.max(0.0);
        let x0 = rect.left() + (start / total) as f32 * rect.width();
        let x1 = rect.left() + (cursor / total) as f32 * rect.width();
        let color = match stroke.kind {
            StrokeKind::Cut => {
                if index.is_multiple_of(2) {
                    theme::ACCENT
                } else {
                    Color32::from_rgb(14, 116, 144)
                }
            }
            StrokeKind::Rapid => Color32::from_rgb(80, 90, 104),
            StrokeKind::Plunge => theme::OVERRIDE,
        };
        if x1 > x0 {
            painter.rect_filled(
                egui::Rect::from_min_max(egui::Pos2::new(x0, rect.top() + 3.0), egui::Pos2::new(x1, rect.bottom() - 3.0)),
                2.0,
                color,
            );
        }
        if stroke.kind == StrokeKind::Cut {
            index = index.saturating_add(1);
        }
    }
    // Head changes: a tick and the head names where each change happens.
    for mark in &scene.head_changes {
        let hx = rect.left() + ((mark.position / total).clamp(0.0, 1.0) as f32) * rect.width();
        painter.line_segment([egui::Pos2::new(hx, rect.top()), egui::Pos2::new(hx, rect.bottom())], Stroke::new(2.0, theme::OVERRIDE));
        painter.text(
            egui::Pos2::new(hx + 3.0, rect.top() + 1.0),
            egui::Align2::LEFT_TOP,
            format!("head {}", mark.label()),
            egui::FontId::proportional(10.0),
            Color32::WHITE,
        );
    }
    let x = rect.left() + ((position / total).clamp(0.0, 1.0) as f32) * rect.width();
    painter.line_segment([egui::Pos2::new(x, rect.top()), egui::Pos2::new(x, rect.bottom())], Stroke::new(1.5, theme::TOOL));
}

fn field_name(field: usize) -> &'static str {
    match field {
        0 => "depth",
        1 => "step_down",
        2 => "cut_feed",
        3 => "plunge_feed",
        _ => "power",
    }
}

#[cfg(test)]
mod tests {
    use super::App;

    #[test]
    fn legacy_stage_tabs_start_hidden() {
        let app = App::new(false);
        assert!(!app.show_legacy_stage_tabs);
        assert_eq!(app.session.units, "mm");
    }

    #[test]
    fn export_and_run_stages_select_the_same_legacy_tabs() {
        use crate::ModeTab;
        use crate::stage_shell::DEFAULT_STAGE_SET;

        let mut app = App::new(false);
        let export = DEFAULT_STAGE_SET.stages.iter().position(|stage| stage.id == "export").unwrap_or(usize::MAX);
        let run = DEFAULT_STAGE_SET.stages.iter().position(|stage| stage.id == "run").unwrap_or(usize::MAX);
        assert!(app.stages.activate(export));
        app.mirror_stage_tab();
        assert_eq!(app.state.tab, ModeTab::Export);
        assert!(app.stages.activate(run));
        app.mirror_stage_tab();
        assert_eq!(app.state.tab, ModeTab::Run);
        assert!(app.stages.activate(0));
        app.mirror_stage_tab();
        assert_ne!(app.state.tab, ModeTab::Export);
        assert_ne!(app.state.tab, ModeTab::Run);
    }
}
