//! Forms for machine setup, the tool editor and the material tab.
//!
//! Values start blank. This module does not post or plan.

use eframe::egui::{self, RichText};

use crate::machine_model::{
    ChangerKind, HeadSet, MachineKind, MachineModel, MaterialSystem, NodeRole, PocketMode, SharedRail, SwapEntry, SwapMethod, SwapNode, ToolChanger,
    carriage_spacing_refusal, depth_refusal, nesting_depth,
};
use crate::material_job::{self, MILL_TURN_THICKNESS_TODO, MaterialJob, SlotMaterial};
use crate::presets::{self, ClashChoice, DEFAULT_TOOL_TABLE, HardwareSignature, ImportOutcome, MatchClass, ProfileKind, ProfileLibrary};
use crate::theme;
use crate::tool_editor::{self, ToolBody, ToolEditor, ToolKind};
use crate::tool_rows::ToolRow;

/// Edit the machine model. Numeric boxes start empty and stay empty until the user types.
pub fn model_form(ui: &mut egui::Ui, model: &mut MachineModel) {
    ui.label(RichText::new("Machine type").strong());
    let current = model.kind.map(MachineKind::label).unwrap_or("Not selected");
    egui::ComboBox::from_id_salt("machine-kind").selected_text(current).show_ui(ui, |ui| {
        for kind in MachineKind::all() {
            if ui.selectable_label(model.kind == Some(kind), kind.label()).clicked() {
                model.kind = Some(kind);
            }
        }
    });
    ui.label(
        RichText::new(format!("Axes: {}", if model.axes().is_empty() { "none yet".to_string() } else { model.axes().join(", ") }))
            .color(theme::MUTED)
            .size(11.0),
    );
    if model.kind == Some(MachineKind::Custom) {
        ui.label("Custom axes, including U and V. Hide an axis instead of deleting it.");
        let mut add = false;
        if ui.button("Add axis").clicked() {
            add = true;
        }
        if add {
            model.custom_axes.push(String::new());
        }
        for axis in &mut model.custom_axes {
            ui.horizontal(|ui| {
                ui.label("Axis");
                ui.add(egui::TextEdit::singleline(axis).desired_width(60.0));
            });
        }
    }
    ui.separator();
    ui.label(RichText::new("Heads").strong());
    ui.label(RichText::new("Any combination is allowed.").color(theme::MUTED).size(11.0));
    head_checks(ui, &mut model.heads);
    opt_f64(ui, "Hotend max temperature", &mut model.hotend_max_c);
    opt_f64(ui, "Laser rated power", &mut model.laser_rated_power);
    ui.separator();
    ui.label(RichText::new("Swap tree").strong());
    ui.checkbox(&mut model.tree.allow_deeper, "Allow deeper nesting");
    ui.label(
        RichText::new(format!("Nesting depth {} (cap {})", nesting_depth(&model.tree), crate::machine_model::depth_cap(&model.tree)))
            .color(theme::MUTED)
            .size(11.0),
    );
    if let Some(reason) = depth_refusal(&model.tree) {
        ui.label(RichText::new(reason).color(theme::OVERRIDE).size(11.0));
    }
    let mut add_carriage = false;
    if ui.button("Add carriage").clicked() {
        add_carriage = true;
    }
    if add_carriage {
        model.tree.roots.push(SwapNode::plain("Carriage", NodeRole::Carriage));
    }
    for node in &mut model.tree.roots {
        node_form(ui, node, 0);
    }
    ui.separator();
    ui.label(RichText::new("Shared rails").strong());
    let mut add_rail = false;
    if ui.button("Add rail").clicked() {
        add_rail = true;
    }
    if add_rail {
        model.rails.push(SharedRail { name: "Rail".to_string(), carriages: Vec::new(), min_spacing: None });
    }
    for rail in &mut model.rails {
        ui.horizontal(|ui| {
            ui.label("Rail");
            ui.add(egui::TextEdit::singleline(&mut rail.name).desired_width(80.0));
        });
        ui.label("Carriage names, separated by commas");
        let mut text = rail.carriages.join(", ");
        if ui.add(egui::TextEdit::singleline(&mut text).desired_width(220.0)).changed() {
            rail.carriages = text.split(',').map(|part| part.trim().to_string()).filter(|part| !part.is_empty()).collect();
        }
        opt_f64(ui, "Minimum spacing", &mut rail.min_spacing);
        if let Some(reason) = carriage_spacing_refusal(rail) {
            ui.label(RichText::new(reason).color(theme::OVERRIDE).size(11.0));
        }
    }
    ui.separator();
    ui.label(RichText::new("Material switching").strong());
    ui.label(RichText::new("Not counted as nesting.").color(theme::MUTED).size(11.0));
    material_system_form(ui, &mut model.material_system);
    ui.separator();
    ui.label(RichText::new("Tool changer").strong());
    changer_form(ui, &mut model.changer);
}

/// Material tab body. Returns a preset the user picked from the matcher, when a hotend is equipped.
pub fn material_form(
    ui: &mut egui::Ui,
    model: &MachineModel,
    job: &mut MaterialJob,
    library: &ProfileLibrary,
    equipped: Option<&HardwareSignature>,
    selected_preset: &str,
) -> Option<presets::PresetPick> {
    if material_job::show_primary_material(model.heads) {
        ui.label("Primary material");
        ui.add(egui::TextEdit::singleline(&mut job.primary_type).desired_width(180.0));
    } else {
        ui.label(RichText::new("Primary material is hidden until a subtractive head is checked.").color(theme::MUTED).size(11.0));
    }
    if material_job::show_thickness(model.heads) {
        opt_f64(ui, "Thickness", &mut job.thickness);
    } else if model.heads.spindle || model.heads.turning {
        ui.label(RichText::new(MILL_TURN_THICKNESS_TODO).color(theme::MUTED).size(11.0));
    }
    let mut picked = None;
    if model.heads.hotend {
        slot_list(ui, "Nozzles", &mut job.nozzles);
        match equipped {
            Some(equipped) => {
                let presets = material_signatures(library);
                picked = preset_match_combo(ui, "material-preset-match", selected_preset, equipped, &presets);
            }
            None => {
                ui.label(RichText::new("Equip a hotend tool to match presets to the nozzle.").color(theme::MUTED).size(11.0));
            }
        }
    }
    if model.material_system.enabled {
        slot_list(ui, "Material slots", &mut job.switch_slots);
    }
    if model.heads.resin {
        slot_list(ui, "Resin vats", &mut job.vats);
    }
    ui.separator();
    ui.label(RichText::new("Process settings").strong());
    ui.label(RichText::new("Temperature, kerf, amperage, pressure, feed and exposure start blank.").color(theme::MUTED).size(11.0));
    for setting in &mut job.process {
        ui.label(format!("Tool {}", setting.tool_number));
        ui.horizontal(|ui| {
            ui.label("Material");
            ui.add(egui::TextEdit::singleline(&mut setting.material).desired_width(100.0));
        });
        opt_f64(ui, "Temperature", &mut setting.temperature);
        opt_f64(ui, "Kerf", &mut setting.kerf);
        opt_f64(ui, "Amperage", &mut setting.amperage);
        opt_f64(ui, "Pressure", &mut setting.pressure);
        opt_f64(ui, "Feed", &mut setting.feed);
        opt_f64(ui, "Exposure", &mut setting.exposure);
        opt_f64(ui, "Laser power", &mut setting.laser_power);
        ui.separator();
    }
    if ui.button("Add process row").clicked() {
        job.process.push(crate::material_job::ProcessSetting::default());
    }
    picked
}

fn material_signatures(library: &ProfileLibrary) -> Vec<(String, HardwareSignature)> {
    library
        .profiles
        .iter()
        .filter(|profile| profile.kind == ProfileKind::MaterialProfile)
        .map(|profile| (profile.name.clone(), signature_from_body(&profile.body)))
        .collect()
}

/// Grouped preset dropdown. The same widget can match any hardware signature, not only hotends.
pub fn preset_match_combo(
    ui: &mut egui::Ui,
    id_salt: &'static str,
    selected: &str,
    hardware: &HardwareSignature,
    presets: &[(String, HardwareSignature)],
) -> Option<presets::PresetPick> {
    let (exact, other) = presets::visible_matches(hardware, presets);
    let shown = if selected.is_empty() { "Choose a preset".to_string() } else { selected.to_string() };
    let mut picked = None;
    egui::ComboBox::from_id_salt(id_salt).selected_text(shown).width(220.0).show_ui(ui, |ui| {
        ui.label(RichText::new("Exact match").strong());
        if exact.is_empty() {
            ui.label(RichText::new("None").color(theme::MUTED).size(11.0));
        }
        for name in &exact {
            if ui.selectable_label(selected == name, name).clicked() {
                picked = Some(presets::PresetPick { name: name.clone(), class: MatchClass::Exact });
            }
        }
        ui.separator();
        ui.label(RichText::new("Other setups").strong());
        if other.is_empty() {
            ui.label(RichText::new("None").color(theme::MUTED).size(11.0));
        }
        for (name, diffs) in &other {
            let label = format!("{name} ({})", diffs.join(", "));
            if ui.selectable_label(selected == name, label).clicked() {
                picked = Some(presets::PresetPick { name: name.clone(), class: MatchClass::Other { diffs: diffs.clone() } });
            }
        }
    });
    picked
}

/// Tool editor. Returns a type the user picked that still needs a confirmation before it replaces the current one.
pub fn tool_editor_form(ui: &mut egui::Ui, row: &mut ToolRow, allowed: &[ToolKind]) -> Option<ToolKind> {
    ui.label(row.label());
    ui.horizontal(|ui| {
        ui.label("Name");
        ui.add(egui::TextEdit::singleline(&mut row.editor.name).desired_width(160.0));
    });
    let mut pending = None;
    let current = row.editor.kind.map(ToolKind::label).unwrap_or("Not selected");
    egui::ComboBox::from_id_salt(("tool-kind", row.number)).selected_text(current).show_ui(ui, |ui| {
        for kind in allowed {
            if ui.selectable_label(row.editor.kind == Some(*kind), kind.label()).clicked() {
                pending = Some(*kind);
            }
        }
    });
    if let Some(body) = row.editor.body.as_mut() {
        body_form(ui, body);
    }
    if !row.editor.hidden.is_empty() {
        ui.label(RichText::new(format!("{} hidden type(s) kept", row.editor.hidden.len())).color(theme::MUTED).size(11.0));
    }
    pending
}

/// Apply a confirmed type change.
pub fn confirm_kind(editor: &mut ToolEditor, kind: ToolKind) -> Result<(), &'static str> {
    editor.set_kind(kind, true)
}

fn body_form(ui: &mut egui::Ui, body: &mut ToolBody) {
    match body {
        ToolBody::Spindle(fields) => {
            opt_f64(ui, "Cutting diameter", &mut fields.cutting_diameter);
            ui.label(
                RichText::new(match fields.cutting_radius() {
                    Some(radius) => format!("Cutting radius {radius}"),
                    None => "Cutting radius is blank".to_string(),
                })
                .color(theme::MUTED)
                .size(11.0),
            );
            opt_f64(ui, "Corner radius", &mut fields.corner_radius);
            opt_f64(ui, "Shoulder length", &mut fields.shoulder_length);
            opt_f64(ui, "Tip length", &mut fields.tip_length);
            opt_f64(ui, "Taper half-angle", &mut fields.taper_half_angle_deg);
            opt_f64(ui, "Thread profile angle", &mut fields.thread_profile_angle_deg);
            opt_u32(ui, "Thread teeth", &mut fields.thread_teeth);
            opt_f64(ui, "Holder gauge length", &mut fields.holder_gauge_length);
            text_row(ui, "Holder dimensions", &mut fields.holder_dimensions);
            ui.checkbox(&mut fields.live_tool, "Live tool");
            text_row(ui, "Probe type", &mut fields.probe_type);
            text_row(ui, "Supplier link", &mut fields.supplier_link);
            opt_u32(ui, "Pocket number", &mut fields.pocket_number);
        }
        ToolBody::Turning(fields) => {
            text_row(ui, "ISO insert code", &mut fields.iso_code);
            if ui.button("Autofill from code").clicked() {
                tool_editor::apply_iso(fields);
            }
            text_row(ui, "Shape", &mut fields.shape);
            opt_f64(ui, "Clearance angle", &mut fields.clearance_angle_deg);
            text_row(ui, "Size code", &mut fields.size_code);
            text_row(ui, "Thickness code", &mut fields.thickness_code);
            opt_f64(ui, "Corner radius", &mut fields.corner_radius_mm);
            text_row(ui, "Thread tip shape", &mut fields.thread_tip_shape);
            text_row(ui, "Thread tip size", &mut fields.thread_tip_size);
            ui.checkbox(&mut fields.internal_thread, "Internal thread");
            text_row(ui, "Compensation point", &mut fields.compensation_point);
        }
        ToolBody::Waterjet(fields) => opt_f64(ui, "Mixing-tube diameter", &mut fields.mixing_tube_diameter),
        ToolBody::Hotend(fields) => {
            opt_f64(ui, "Nozzle diameter", &mut fields.nozzle_diameter);
            opt_f64(ui, "Filament diameter", &mut fields.filament_diameter);
            text_row(ui, "Hotend type", &mut fields.hotend_type);
            text_row(ui, "Nozzle material", &mut fields.nozzle_material);
            ui.checkbox(&mut fields.high_flow, "High-flow");
            text_row(ui, "Nozzle volume", &mut fields.nozzle_volume);
            text_row(ui, "Reachable area", &mut fields.reachable_area);
        }
        ToolBody::Resin(fields) => {
            text_row(ui, "Build-area offset", &mut fields.build_area_offset);
            text_row(ui, "Mirror / flip", &mut fields.mirror_flip);
        }
        ToolBody::Laser(fields) => {
            opt_f64(ui, "Focal length", &mut fields.focal_length);
            text_row(ui, "Lens", &mut fields.lens);
            text_row(ui, "Nozzle type", &mut fields.nozzle_type);
        }
        ToolBody::Plasma(fields) => {
            text_row(ui, "Consumable type", &mut fields.consumable_type);
            opt_f64(ui, "Orifice diameter", &mut fields.orifice_diameter);
        }
        ToolBody::WireEdm(fields) => {
            opt_f64(ui, "Wire diameter", &mut fields.wire_diameter);
            text_row(ui, "Guide type", &mut fields.guide_type);
        }
    }
}

fn signature_from_body(body: &serde_json::Map<String, serde_json::Value>) -> HardwareSignature {
    HardwareSignature {
        nozzle_diameter: body.get("nozzle_diameter").and_then(serde_json::Value::as_f64),
        filament_diameter: body.get("filament_diameter").and_then(serde_json::Value::as_f64),
        hotend_type: body.get("hotend_type").and_then(serde_json::Value::as_str).unwrap_or("").to_string(),
        nozzle_material: body.get("nozzle_material").and_then(serde_json::Value::as_str).unwrap_or("").to_string(),
        high_flow: body.get("high_flow").and_then(serde_json::Value::as_bool).unwrap_or(false),
    }
}

/// Reminder so the default preset name stays available to the UI.
pub fn default_tool_table_name() -> &'static str {
    DEFAULT_TOOL_TABLE
}

fn slot_list(ui: &mut egui::Ui, title: &str, slots: &mut Vec<SlotMaterial>) {
    ui.label(RichText::new(title).strong().size(12.0));
    if ui.button(format!("Add {title} row")).clicked() {
        slots.push(SlotMaterial::default());
    }
    for slot in slots {
        ui.horizontal(|ui| {
            ui.label("Material");
            ui.add(egui::TextEdit::singleline(&mut slot.material).desired_width(100.0));
            ui.label("Color");
            ui.add(egui::TextEdit::singleline(&mut slot.color).desired_width(80.0));
        });
    }
}

fn material_system_form(ui: &mut egui::Ui, system: &mut MaterialSystem) {
    ui.checkbox(&mut system.enabled, "Material switching");
    if !system.enabled {
        return;
    }
    text_row(ui, "System type", &mut system.system_type);
    text_row(ui, "Feeds head", &mut system.feeds_head);
    opt_u32(ui, "Slot count", &mut system.slot_count);
    text_row(ui, "Unload", &mut system.unload);
    text_row(ui, "Cut", &mut system.cut);
    text_row(ui, "Load", &mut system.load);
    text_row(ui, "Purge", &mut system.purge);
    text_row(ui, "Triggers", &mut system.triggers);
    text_row(ui, "Checks", &mut system.checks);
}

fn changer_form(ui: &mut egui::Ui, changer: &mut ToolChanger) {
    ui.checkbox(&mut changer.enabled, "Tool changer");
    if !changer.enabled {
        return;
    }
    egui::ComboBox::from_id_salt("changer-kind").selected_text(changer.kind.label()).show_ui(ui, |ui| {
        for kind in ChangerKind::all() {
            if ui.selectable_label(changer.kind == kind, kind.label()).clicked() {
                changer.kind = kind;
            }
        }
    });
    if changer.kind == ChangerKind::Manual {
        opt_u32(ui, "Manual tool slots", &mut changer.manual_slots);
    } else {
        opt_u32(ui, "Capacity", &mut changer.capacity);
    }
    let fixed = changer.pocket_mode == PocketMode::Fixed;
    if ui.selectable_label(fixed, "Fixed pockets").clicked() {
        changer.pocket_mode = PocketMode::Fixed;
    }
    if ui.selectable_label(!fixed, "Random pockets").clicked() {
        changer.pocket_mode = PocketMode::Random;
    }
    opt_f64(ui, "Max diameter", &mut changer.max_diameter);
    opt_f64(ui, "Max length", &mut changer.max_length);
    opt_f64(ui, "Max weight", &mut changer.max_weight);
    opt_f64(ui, "Min clearance", &mut changer.min_clearance);
    opt_u32(ui, "Large-tool adjacent pockets", &mut changer.large_tool_adjacent);
    text_row(ui, "Change command", &mut changer.change_command);
    text_row(ui, "Before change", &mut changer.before_change);
    text_row(ui, "Triggers", &mut changer.triggers);
}

fn node_form(ui: &mut egui::Ui, node: &mut SwapNode, depth: usize) {
    let indent = 12.0 * depth as f32;
    ui.horizontal(|ui| {
        ui.add_space(indent);
        ui.label(node.role_label());
        ui.add(egui::TextEdit::singleline(&mut node.name).desired_width(100.0));
        ui.checkbox(&mut node.swappable, "Swappable");
        ui.checkbox(&mut node.inactive, "Hidden");
    });
    if node.swappable {
        let manual = matches!(node.method, SwapMethod::Manual);
        ui.horizontal(|ui| {
            ui.add_space(indent);
            if ui.selectable_label(manual, "Manual").clicked() {
                node.method = SwapMethod::Manual;
            }
            if ui.selectable_label(!manual, "Named changer").clicked() && manual {
                node.method = SwapMethod::Named(String::new());
            }
            if let SwapMethod::Named(name) = &mut node.method {
                ui.add(egui::TextEdit::singleline(name).desired_width(100.0));
            }
        });
        let mut add = false;
        ui.horizontal(|ui| {
            ui.add_space(indent);
            if ui.button("Add sub-entry").clicked() {
                add = true;
            }
        });
        if add {
            node.entries.push(SwapEntry { name: String::new(), offset_x: None, offset_y: None, offset_z: None, child: None, inactive: false });
        }
        for entry in &mut node.entries {
            ui.horizontal(|ui| {
                ui.add_space(indent + 8.0);
                ui.label("Entry");
                ui.add(egui::TextEdit::singleline(&mut entry.name).desired_width(80.0));
                ui.checkbox(&mut entry.inactive, "Hidden");
            });
            opt_f64(ui, "Offset X", &mut entry.offset_x);
            opt_f64(ui, "Offset Y", &mut entry.offset_y);
            opt_f64(ui, "Offset Z", &mut entry.offset_z);
            if let Some(child) = entry.child.as_mut() {
                node_form(ui, child, depth + 1);
            } else if ui.button("Mount child").clicked() {
                entry.child = Some(Box::new(SwapNode::plain("Child", NodeRole::Tool)));
            }
        }
    }
    for child in &mut node.fixed_children {
        node_form(ui, child, depth + 1);
    }
}

impl SwapNode {
    fn role_label(&self) -> &'static str {
        match self.role {
            NodeRole::Carriage => "Carriage",
            NodeRole::Head => "Head",
            NodeRole::Tool => "Tool",
        }
    }
}

fn head_checks(ui: &mut egui::Ui, heads: &mut HeadSet) {
    ui.checkbox(&mut heads.spindle, "Spindle");
    ui.checkbox(&mut heads.turning, "Turning tools");
    ui.checkbox(&mut heads.laser, "Laser");
    ui.checkbox(&mut heads.plasma, "Plasma");
    ui.checkbox(&mut heads.waterjet, "Waterjet");
    ui.checkbox(&mut heads.wire_edm, "Wire EDM");
    ui.checkbox(&mut heads.hotend, "Hotend");
    ui.checkbox(&mut heads.resin, "Resin");
}

fn text_row(ui: &mut egui::Ui, label: &str, value: &mut String) {
    ui.horizontal(|ui| {
        ui.label(label);
        ui.add(egui::TextEdit::singleline(value).desired_width(160.0));
    });
}

fn opt_f64(ui: &mut egui::Ui, label: &str, value: &mut Option<f64>) {
    ui.horizontal(|ui| {
        ui.label(label);
        // Keep the typed text while the box is focused. Rebuilding it from the number each
        // frame drops a trailing decimal point, so "0.4" cannot be entered.
        let id = ui.scope_id().with(("opt-f64", label));
        let focused = ui.ctx().memory(|mem| mem.has_focus(id));
        let mut text = if focused {
            ui.ctx().data(|data| data.get_temp::<String>(id)).unwrap_or_else(|| value.map(show_f64).unwrap_or_default())
        } else {
            value.map(show_f64).unwrap_or_default()
        };
        let response = ui.add(egui::TextEdit::singleline(&mut text).id(id).desired_width(90.0).hint_text("blank"));
        if response.changed() {
            *value = parse_f64(&text);
        }
        if response.lost_focus() {
            text = value.map(show_f64).unwrap_or_default();
        }
        if response.has_focus() {
            ui.ctx().data_mut(|data| data.insert_temp(id, text));
        }
    });
}

fn opt_u32(ui: &mut egui::Ui, label: &str, value: &mut Option<u32>) {
    let mut text = value.map(|number| number.to_string()).unwrap_or_default();
    ui.horizontal(|ui| {
        ui.label(label);
        if ui.add(egui::TextEdit::singleline(&mut text).desired_width(90.0).hint_text("blank")).changed() {
            *value = parse_u32(&text);
        }
    });
}

fn parse_f64(text: &str) -> Option<f64> {
    let text = text.trim();
    if text.is_empty() {
        return None;
    }
    text.parse::<f64>().ok().filter(|value| value.is_finite())
}

fn parse_u32(text: &str) -> Option<u32> {
    let text = text.trim();
    if text.is_empty() {
        return None;
    }
    text.parse::<u32>().ok()
}

/// Scroll and combo salts used by the shell. A duplicate here is the egui "First use / Second use" overlay.
pub const SHELL_WIDGET_SALTS: &[&str] = &[
    "stage-menu-scroll",
    "legacy-center-scroll",
    "props-scroll",
    "run-left-scroll",
    "cutting-gcode-scroll",
    "run-console-scroll",
    "resin-island-scroll",
    "job-machine-profile",
    "job-machine-head",
    "material-preset-match",
];

fn show_f64(value: f64) -> String {
    if !value.is_finite() {
        return String::new();
    }
    let mut text = format!("{value:.6}");
    while text.contains('.') && (text.ends_with('0') || text.ends_with('.')) {
        text.pop();
    }
    text
}

/// Re-export so the UI can report an import clash without duplicating the enum.
pub fn import_profile(library: &mut ProfileLibrary, text: &str, choice: ClashChoice) -> Result<ImportOutcome, String> {
    library.import_json(text, choice)
}

#[cfg(test)]
mod tests {
    use super::SHELL_WIDGET_SALTS;

    #[test]
    fn shell_widget_salts_are_unique() {
        let mut seen = std::collections::BTreeSet::new();
        for salt in SHELL_WIDGET_SALTS {
            assert!(seen.insert(*salt), "duplicate widget salt {salt}");
        }
    }
}
