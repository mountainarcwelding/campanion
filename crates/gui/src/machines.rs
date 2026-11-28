//! Machines manager: create, edit, duplicate, delete, import and export user profiles.
//!
//! Numeric fields stay empty until the user types them. This module does not ship limits or
//! material values.

use campanion_cli::{
    JobMachineRef, MachineFile, MachineHead, MachineKind, MaterialEntry, PowerValue, ProfileStore, WorkArea, effective_post, kind_from_process,
    load_path, profile_to_json, selected_head,
};
use eframe::egui::{self, RichText};

use crate::files::{self, DialogKind, DialogResult};
use crate::session::{JobSession, format_number};
use crate::theme;
use crate::{SubProcess, Workspace};

/// Editing state for the Machines manager window.
pub struct MachinesUi {
    store: ProfileStore,
    list: Vec<(String, String)>,
    selected: Option<String>,
    draft: Option<ProfileDraft>,
    status: String,
}

#[derive(Clone)]
struct ProfileDraft {
    id: String,
    name: String,
    units: String,
    controller: String,
    post: String,
    x_min: String,
    x_max: String,
    y_min: String,
    y_max: String,
    z_min: String,
    z_max: String,
    heads: Vec<HeadDraft>,
    head_index: usize,
    material_index: Option<usize>,
    kinematics: String,
    rx_buffer: String,
}

#[derive(Clone)]
struct HeadDraft {
    id: String,
    name: String,
    process: String,
    post: String,
    materials: Vec<MaterialDraft>,
    changer: Option<campanion_cli::HeadChanger>,
    /// Kept as loaded; not edited in the GUI yet.
    tool_change: Option<campanion_cli::HeadToolChange>,
}

#[derive(Clone)]
struct MaterialDraft {
    name: String,
    kerf: String,
    diameter: String,
    wire: String,
    depth: String,
    step_down: String,
    cut_feed: String,
    plunge_feed: String,
    power: String,
    pierce_delay: String,
    post_delay: String,
}

impl MachinesUi {
    /// Open the manager on the default user config directory.
    pub fn open_user() -> Result<Self, String> {
        let store = ProfileStore::from_env().map_err(|err| err.to_string())?;
        Ok(Self::open(store))
    }

    /// Open the manager on `store`.
    pub fn open(store: ProfileStore) -> Self {
        let mut ui = Self { store, list: Vec::new(), selected: None, draft: None, status: String::new() };
        ui.reload();
        ui
    }

    /// Reload the list from disk, keeping the current draft when its id still exists.
    pub fn reload(&mut self) {
        match self.store.list() {
            Ok(entries) => {
                let mut list = Vec::new();
                for (id, path) in entries {
                    let name = load_path(&path).ok().map(|profile| profile.name).unwrap_or_else(|| id.clone());
                    list.push((id, name));
                }
                self.list = list;
            }
            Err(err) => self.status = err.to_string(),
        }
        if let Some(id) = &self.selected
            && !self.list.iter().any(|(item, _)| item == id)
        {
            self.selected = None;
            self.draft = None;
        }
    }

    pub fn select_profile(&mut self, id: &str) {
        self.select(id);
    }

    fn select(&mut self, id: &str) {
        match self.store.load(id) {
            Ok(profile) => {
                self.selected = Some(id.to_string());
                let mut draft = ProfileDraft::from_file(id, &profile);
                if draft.heads.get(draft.head_index).is_some_and(|head| !head.materials.is_empty()) {
                    draft.material_index = Some(0);
                }
                self.draft = Some(draft);
                self.status.clear();
            }
            Err(err) => self.status = err.to_string(),
        }
    }

    fn create_new(&mut self) {
        let mut index = 1;
        let mut id = "machine1".to_string();
        while self.list.iter().any(|(item, _)| item == &id) {
            index += 1;
            id = format!("machine{index}");
        }
        let profile = MachineFile::blank("New machine", "laser");
        match self.store.save(&id, &profile) {
            Ok(_) => {
                self.reload();
                self.select(&id);
                self.status = "Created an empty machine profile. Enter its limits and materials yourself.".to_string();
            }
            Err(err) => self.status = err.to_string(),
        }
    }

    fn duplicate_selected(&mut self) {
        let Some(id) = self.selected.clone() else {
            self.status = "Select a machine to duplicate".to_string();
            return;
        };
        let Some(draft) = self.draft.as_ref() else {
            return;
        };
        match draft.to_file() {
            Ok(mut profile) => {
                profile.name = format!("{} copy", profile.name);
                let new_id = unique_id(&id, &self.list);
                match self.store.save(&new_id, &profile) {
                    Ok(_) => {
                        self.reload();
                        self.select(&new_id);
                        self.status = format!("Duplicated as `{new_id}`");
                    }
                    Err(err) => self.status = err.to_string(),
                }
            }
            Err(err) => self.status = err,
        }
    }

    fn delete_selected(&mut self) {
        let Some(id) = self.selected.clone() else {
            self.status = "Select a machine to delete".to_string();
            return;
        };
        match self.store.delete(&id) {
            Ok(()) => {
                self.selected = None;
                self.draft = None;
                self.reload();
                self.status = format!("Deleted `{id}`");
            }
            Err(err) => self.status = err.to_string(),
        }
    }

    fn save_draft(&mut self) {
        let Some(draft) = self.draft.as_ref() else {
            return;
        };
        match draft.to_file() {
            Ok(profile) => match self.store.save(&draft.id, &profile) {
                Ok(_) => {
                    if self.selected.as_deref() != Some(draft.id.as_str())
                        && let Some(old) = &self.selected
                        && old != &draft.id
                    {
                        let _ = self.store.delete(old);
                    }
                    self.selected = Some(draft.id.clone());
                    self.reload();
                    self.status = "Saved".to_string();
                }
                Err(err) => self.status = err.to_string(),
            },
            Err(err) => self.status = err,
        }
    }

    fn import_file(&mut self) {
        match files::pick_path(DialogKind::Open, None, Some("machine.json")) {
            DialogResult::Picked(path) => match load_path(&path) {
                Ok(profile) => {
                    let stem = path.file_stem().and_then(|stem| stem.to_str()).unwrap_or("imported");
                    let id = unique_id(stem, &self.list);
                    match self.store.save(&id, &profile) {
                        Ok(_) => {
                            self.reload();
                            self.select(&id);
                            self.status = format!("Imported `{id}`");
                        }
                        Err(err) => self.status = err.to_string(),
                    }
                }
                Err(err) => self.status = err.to_string(),
            },
            DialogResult::Cancelled => {}
            DialogResult::Unavailable => self.status = "No system file chooser was available".to_string(),
        }
    }

    fn export_selected(&mut self) {
        let Some(draft) = self.draft.as_ref() else {
            self.status = "Select a machine to export".to_string();
            return;
        };
        let name = format!("{}.json", draft.id);
        match files::pick_path(DialogKind::SaveJob, None, Some(&name)) {
            DialogResult::Picked(path) => match draft.to_file() {
                Ok(profile) => {
                    let text = match serde_json::to_string_pretty(&profile_to_json(&profile)) {
                        Ok(text) => text,
                        Err(err) => {
                            self.status = err.to_string();
                            return;
                        }
                    };
                    match std::fs::write(&path, format!("{text}\n")) {
                        Ok(()) => self.status = format!("Exported {}", path.display()),
                        Err(err) => self.status = err.to_string(),
                    }
                }
                Err(err) => self.status = err,
            },
            DialogResult::Cancelled => {}
            DialogResult::Unavailable => self.status = "No system file chooser was available".to_string(),
        }
    }

    /// Draw the manager into `window`.
    pub fn show(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Machine profiles are stored in the user config directory. Every limit and material value is entered by you; CAMpanion does not ship defaults.").color(theme::MUTED).size(11.0));
        ui.add_space(6.0);
        ui.horizontal(|ui| {
            if ui.button("New").clicked() {
                self.create_new();
            }
            if ui.button("Duplicate").clicked() {
                self.duplicate_selected();
            }
            if ui.button("Delete").clicked() {
                self.delete_selected();
            }
            if ui.button("Import…").clicked() {
                self.import_file();
            }
            if ui.button("Export…").clicked() {
                self.export_selected();
            }
            if ui.button("Save").clicked() {
                self.save_draft();
            }
        });
        ui.separator();
        ui.horizontal(|ui| {
            ui.vertical(|ui| {
                ui.set_min_width(180.0);
                ui.label(RichText::new("Machines").strong());
                if self.list.is_empty() {
                    ui.label(RichText::new("No profiles yet").color(theme::MUTED).size(12.0));
                }
                let list = self.list.clone();
                for (id, name) in list {
                    let selected = self.selected.as_deref() == Some(id.as_str());
                    let label = if name.is_empty() { id.clone() } else { format!("{name} ({id})") };
                    if ui.selectable_label(selected, label).clicked() {
                        self.select(&id);
                    }
                }
            });
            ui.separator();
            ui.vertical(|ui| {
                if self.draft.is_some() {
                    self.edit_form(ui);
                } else {
                    ui.label(RichText::new("Select a machine, or click New.").color(theme::MUTED));
                }
            });
        });
        if !self.status.is_empty() {
            ui.separator();
            ui.label(RichText::new(&self.status).size(12.0));
        }
    }

    fn edit_form(&mut self, ui: &mut egui::Ui) {
        let Some(draft) = self.draft.as_mut() else {
            return;
        };
        ui.label(RichText::new("Profile").strong());
        labeled_field(ui, "Id", &mut draft.id);
        labeled_field(ui, "Name", &mut draft.name);
        ui.horizontal(|ui| {
            ui.label("Units");
            for units in ["mm", "inch"] {
                if ui.selectable_label(draft.units == units, units).clicked() {
                    draft.units = units.to_string();
                }
            }
        });
        labeled_field(ui, "Controller", &mut draft.controller);
        labeled_field(ui, "Post", &mut draft.post);
        labeled_field(ui, "Kinematics file (optional path)", &mut draft.kinematics);
        labeled_field(ui, "Serial RX buffer (characters, for character-counting streaming)", &mut draft.rx_buffer);
        ui.label(egui::RichText::new("Leave blank if unset. Character-counting streaming needs a size you enter; send-response safe mode does not. Grbl documents 128, but that value is not assumed.").color(crate::theme::MUTED).size(11.0));
        ui.label(RichText::new("Work area (leave blank if you have not measured a limit)").color(theme::MUTED).size(11.0));
        ui.horizontal(|ui| {
            area_field(ui, "X min", &mut draft.x_min);
            area_field(ui, "X max", &mut draft.x_max);
        });
        ui.horizontal(|ui| {
            area_field(ui, "Y min", &mut draft.y_min);
            area_field(ui, "Y max", &mut draft.y_max);
        });
        ui.horizontal(|ui| {
            area_field(ui, "Z min", &mut draft.z_min);
            area_field(ui, "Z max", &mut draft.z_max);
        });
        ui.separator();
        ui.horizontal(|ui| {
            ui.label(RichText::new("Heads").strong());
            if ui.button("Add head").clicked() {
                let mut index = draft.heads.len() + 1;
                let mut id = format!("head{index}");
                while draft.heads.iter().any(|head| head.id == id) {
                    index += 1;
                    id = format!("head{index}");
                }
                draft.heads.push(HeadDraft::blank(id, "laser"));
                draft.head_index = draft.heads.len() - 1;
                draft.material_index = None;
            }
        });
        let head_labels: Vec<(usize, String)> = draft
            .heads
            .iter()
            .enumerate()
            .map(|(index, head)| {
                let label = if head.name.is_empty() { head.id.clone() } else { format!("{} ({})", head.name, head.id) };
                (index, label)
            })
            .collect();
        ui.horizontal(|ui| {
            for (index, label) in head_labels {
                if ui.selectable_label(draft.head_index == index, label).clicked() {
                    draft.head_index = index;
                    draft.material_index = None;
                }
            }
        });
        if draft.head_index >= draft.heads.len() {
            return;
        }
        {
            let head = &mut draft.heads[draft.head_index];
            labeled_field(ui, "Head id", &mut head.id);
            labeled_field(ui, "Head name", &mut head.name);
            ui.horizontal(|ui| {
                ui.label("Process");
                for process in campanion_cli::PROCESS_IDS {
                    if ui.selectable_label(head.process == *process, *process).clicked() {
                        head.process = (*process).to_string();
                    }
                }
            });
            labeled_field(ui, "Head post", &mut head.post);
            ui.horizontal(|ui| {
                ui.label(RichText::new("Materials").strong());
                if ui.button("Add material").clicked() {
                    head.materials.push(MaterialDraft::blank());
                    draft.material_index = Some(head.materials.len() - 1);
                }
            });
        }
        let material_names: Vec<String> = draft.heads[draft.head_index]
            .materials
            .iter()
            .map(|item| if item.name.is_empty() { "(unnamed)".to_string() } else { item.name.clone() })
            .collect();
        ui.horizontal(|ui| {
            for (index, name) in material_names.into_iter().enumerate() {
                if ui.selectable_label(draft.material_index == Some(index), name).clicked() {
                    draft.material_index = Some(index);
                }
            }
        });
        if let Some(index) = draft.material_index
            && index < draft.heads[draft.head_index].materials.len()
        {
            let material = &mut draft.heads[draft.head_index].materials[index];
            labeled_field(ui, "Material name", &mut material.name);
            labeled_field(ui, "Kerf (mm)", &mut material.kerf);
            labeled_field(ui, "Diameter (mm)", &mut material.diameter);
            labeled_field(ui, "Wire (mm)", &mut material.wire);
            labeled_field(ui, "Depth (mm)", &mut material.depth);
            labeled_field(ui, "Step down (mm)", &mut material.step_down);
            labeled_field(ui, "Cut feed", &mut material.cut_feed);
            labeled_field(ui, "Plunge feed", &mut material.plunge_feed);
            labeled_field(ui, "Power", &mut material.power);
            labeled_field(ui, "Pierce delay (s)", &mut material.pierce_delay);
            labeled_field(ui, "Post delay (s)", &mut material.post_delay);
            if ui.button("Remove material").clicked() {
                draft.heads[draft.head_index].materials.remove(index);
                draft.material_index = None;
            }
        }
        if ui.button("Remove head").clicked() && draft.heads.len() > 1 {
            draft.heads.remove(draft.head_index);
            draft.head_index = draft.head_index.min(draft.heads.len() - 1);
            draft.material_index = None;
        }
    }
}

fn labeled_field(ui: &mut egui::Ui, label: &str, value: &mut String) {
    ui.horizontal(|ui| {
        ui.label(label);
        ui.add(egui::TextEdit::singleline(value).desired_width(280.0).hint_text(""));
    });
}

fn area_field(ui: &mut egui::Ui, label: &str, value: &mut String) {
    ui.label(label);
    ui.add(egui::TextEdit::singleline(value).desired_width(70.0).hint_text(""));
}

fn unique_id(base: &str, list: &[(String, String)]) -> String {
    if !list.iter().any(|(id, _)| id == base) && campanion_cli::valid_profile_id(base) {
        return base.to_string();
    }
    let stem = if campanion_cli::valid_profile_id(base) { base.to_string() } else { "machine".to_string() };
    for index in 2..10_000 {
        let candidate = format!("{stem}-{index}");
        if !list.iter().any(|(id, _)| id == &candidate) {
            return candidate;
        }
    }
    format!("{stem}-copy")
}

impl ProfileDraft {
    fn from_file(id: &str, profile: &MachineFile) -> Self {
        let area = profile.work_area;
        let heads: Vec<HeadDraft> = profile.heads.iter().map(HeadDraft::from_head).collect();
        Self {
            id: id.to_string(),
            name: profile.name.clone(),
            units: profile.units.clone(),
            controller: profile.controller.clone().unwrap_or_default(),
            post: profile.post.clone().unwrap_or_default(),
            x_min: fmt_opt(area.and_then(|area| area.x_min)),
            x_max: fmt_opt(area.and_then(|area| area.x_max)),
            y_min: fmt_opt(area.and_then(|area| area.y_min)),
            y_max: fmt_opt(area.and_then(|area| area.y_max)),
            z_min: fmt_opt(area.and_then(|area| area.z_min)),
            z_max: fmt_opt(area.and_then(|area| area.z_max)),
            heads,
            head_index: 0,
            material_index: None,
            kinematics: profile.kinematics.clone().unwrap_or_default(),
            rx_buffer: profile.rx_buffer.map(|n| n.to_string()).unwrap_or_default(),
        }
    }

    fn to_file(&self) -> Result<MachineFile, String> {
        if !campanion_cli::valid_profile_id(&self.id) {
            return Err("profile id must start with a letter or digit and contain only letters, digits, '.', '_' or '-'".to_string());
        }
        if self.name.trim().is_empty() {
            return Err("enter a machine name".to_string());
        }
        if self.heads.is_empty() {
            return Err("a machine needs at least one head".to_string());
        }
        let work_area = parse_work_area(self)?;
        let heads: Result<Vec<_>, _> = self.heads.iter().map(HeadDraft::to_head).collect();
        let heads = heads?;
        Ok(MachineFile {
            name: self.name.trim().to_string(),
            units: if self.units == "inch" { "inch".to_string() } else { "mm".to_string() },
            kind: MachineKind::Gantry,
            bed: work_area.and_then(bed_from_draft_area),
            screen: None,
            work_area,
            controller: nonempty(&self.controller),
            post: nonempty(&self.post),
            heads,
            kinematics: nonempty(&self.kinematics),
            rx_buffer: parse_rx_buffer_field(&self.rx_buffer)?,
        })
    }
}

fn parse_rx_buffer_field(text: &str) -> Result<Option<usize>, String> {
    let trimmed = text.trim();
    if trimmed.is_empty() {
        return Ok(None);
    }
    let value: usize = trimmed.parse().map_err(|_| "serial RX buffer must be a positive integer number of characters".to_string())?;
    if value == 0 {
        return Err("serial RX buffer must be a positive integer number of characters".to_string());
    }
    Ok(Some(value))
}

fn parse_work_area(draft: &ProfileDraft) -> Result<Option<WorkArea>, String> {
    let area = WorkArea {
        x_min: parse_opt(&draft.x_min, "X min")?,
        x_max: parse_opt(&draft.x_max, "X max")?,
        y_min: parse_opt(&draft.y_min, "Y min")?,
        y_max: parse_opt(&draft.y_max, "Y max")?,
        z_min: parse_opt(&draft.z_min, "Z min")?,
        z_max: parse_opt(&draft.z_max, "Z max")?,
    };
    if area.x_min.is_none() && area.x_max.is_none() && area.y_min.is_none() && area.y_max.is_none() && area.z_min.is_none() && area.z_max.is_none() {
        return Ok(None);
    }
    Ok(Some(area))
}

impl HeadDraft {
    fn blank(id: String, process: &str) -> Self {
        Self { id, name: String::new(), process: process.to_string(), post: String::new(), materials: Vec::new(), changer: None, tool_change: None }
    }

    fn from_head(head: &MachineHead) -> Self {
        Self {
            id: head.id.clone(),
            name: head.name.clone(),
            process: head.process.clone(),
            post: head.post.clone().unwrap_or_default(),
            materials: head.materials.iter().map(MaterialDraft::from_entry).collect(),
            changer: head.changer.clone(),
            tool_change: head.tool_change.clone(),
        }
    }

    fn to_head(&self) -> Result<MachineHead, String> {
        if self.id.trim().is_empty() {
            return Err("head id is empty".to_string());
        }
        if !campanion_cli::PROCESS_IDS.contains(&self.process.as_str()) {
            return Err(format!("unknown process `{}`", self.process));
        }
        let materials: Result<Vec<_>, _> = self.materials.iter().map(MaterialDraft::to_entry).collect();
        Ok(MachineHead {
            id: self.id.trim().to_string(),
            name: self.name.trim().to_string(),
            kind: kind_from_process(&self.process),
            process: self.process.clone(),
            post: nonempty(&self.post),
            offset: None,
            safe_z: None,
            max_power: None,
            materials: materials?,
            changer: self.changer.clone(),
            tool_change: self.tool_change.clone(),
        })
    }
}

impl MaterialDraft {
    fn blank() -> Self {
        Self {
            name: String::new(),
            kerf: String::new(),
            diameter: String::new(),
            wire: String::new(),
            depth: String::new(),
            step_down: String::new(),
            cut_feed: String::new(),
            plunge_feed: String::new(),
            power: String::new(),
            pierce_delay: String::new(),
            post_delay: String::new(),
        }
    }

    fn from_entry(entry: &MaterialEntry) -> Self {
        Self {
            name: entry.name.clone(),
            kerf: fmt_opt(entry.kerf),
            diameter: fmt_opt(entry.diameter),
            wire: fmt_opt(entry.wire),
            depth: fmt_opt(entry.depth),
            step_down: fmt_opt(entry.step_down),
            cut_feed: fmt_opt(entry.cut_feed),
            plunge_feed: fmt_opt(entry.plunge_feed),
            power: entry.power.map(|power| format_number(power.value)).unwrap_or_default(),
            pierce_delay: fmt_opt(entry.pierce_delay),
            post_delay: fmt_opt(entry.post_delay),
        }
    }

    fn to_entry(&self) -> Result<MaterialEntry, String> {
        if self.name.trim().is_empty() {
            return Err("material name is empty".to_string());
        }
        Ok(MaterialEntry {
            name: self.name.trim().to_string(),
            kerf: parse_opt(&self.kerf, "kerf")?,
            diameter: parse_opt(&self.diameter, "diameter")?,
            wire: parse_opt(&self.wire, "wire")?,
            depth: parse_opt(&self.depth, "depth")?,
            step_down: parse_opt(&self.step_down, "step_down")?,
            cut_feed: parse_opt(&self.cut_feed, "cut_feed")?,
            plunge_feed: parse_opt(&self.plunge_feed, "plunge_feed")?,
            power: parse_draft_power(&self.power)?,
            passes: None,
            pierce_delay: parse_opt(&self.pierce_delay, "pierce_delay")?,
            post_delay: parse_opt(&self.post_delay, "post_delay")?,
        })
    }
}

fn parse_draft_power(text: &str) -> Result<Option<PowerValue>, String> {
    let Some(value) = parse_opt(text, "power")? else {
        return Ok(None);
    };
    // The current manager still types a single number. Values in 0..=1 are the v1 fraction
    // and are stored as percent; values above 1 are already percent.
    if (0.0..=1.0).contains(&value) { Ok(Some(PowerValue::from_v1_fraction(value))) } else { Ok(Some(PowerValue::percent(value))) }
}

fn bed_from_draft_area(area: WorkArea) -> Option<campanion_cli::BedSize> {
    let (Some(x_min), Some(x_max), Some(y_min), Some(y_max)) = (area.x_min, area.x_max, area.y_min, area.y_max) else {
        return None;
    };
    Some(campanion_cli::BedSize { x: x_max - x_min, y: y_max - y_min, z: None })
}

fn fmt_opt(value: Option<f64>) -> String {
    value.map(format_number).unwrap_or_default()
}

fn parse_opt(text: &str, what: &str) -> Result<Option<f64>, String> {
    let trimmed = text.trim();
    if trimmed.is_empty() {
        return Ok(None);
    }
    let value: f64 = trimmed.parse().map_err(|_| format!("{what} is not a number"))?;
    if !value.is_finite() {
        return Err(format!("{what} is not finite"));
    }
    Ok(Some(value))
}

fn nonempty(text: &str) -> Option<String> {
    let trimmed = text.trim();
    if trimmed.is_empty() { None } else { Some(trimmed.to_string()) }
}

/// Map a profile process id to the GUI process and workspace.
#[must_use]
pub fn process_from_id(process: &str) -> Option<(Workspace, SubProcess)> {
    match process {
        "milling" => Some((Workspace::MillRoute, SubProcess::Milling)),
        "routing" => Some((Workspace::MillRoute, SubProcess::Routing)),
        "turning" => Some((Workspace::Turning, SubProcess::Turning)),
        "laser" => Some((Workspace::ThermalJet, SubProcess::Laser)),
        "plasma" => Some((Workspace::ThermalJet, SubProcess::Plasma)),
        "waterjet" => Some((Workspace::ThermalJet, SubProcess::Waterjet)),
        "oxyfuel" => Some((Workspace::ThermalJet, SubProcess::OxyFuel)),
        "wire_edm" => Some((Workspace::WireCutting, SubProcess::WireEdm)),
        "sla" => Some((Workspace::Resin, SubProcess::Sla)),
        "fdm" => Some((Workspace::Fdm, SubProcess::Fdm)),
        _ => None,
    }
}

/// Copy user-entered material fields into the selected operation and its tool.
pub fn apply_material(session: &mut JobSession, entry: &MaterialEntry) -> Result<String, String> {
    let Some(crate::session::TreeSelection::Operation(index)) = session.selected else {
        return Err("select an operation before applying a material".to_string());
    };
    let op = session.operations.get_mut(index).ok_or_else(|| "no operation is selected".to_string())?;
    if let Some(value) = entry.depth {
        op.depth = format_number(value);
    }
    if let Some(value) = entry.step_down {
        op.step_down = format_number(value);
    }
    if let Some(value) = entry.cut_feed {
        op.cut_feed = format_number(value);
    }
    if let Some(value) = entry.plunge_feed {
        op.plunge_feed = format_number(value);
    }
    if let Some(power) = entry.power {
        // Session power is still the planner fraction until the job format lands in this work.
        op.power = format_number(power.to_fraction(None)?);
    }
    if let Some(value) = entry.pierce_delay {
        op.pierce_delay = format_number(value);
    }
    if let Some(value) = entry.post_delay {
        op.post_delay = format_number(value);
    }
    let tool_id = op.tool_id;
    if let Some(tool) = session.tools.iter_mut().find(|tool| tool.id == tool_id) {
        if let Some(value) = entry.kerf {
            tool.kind = crate::session::ToolKind::Kerf;
            tool.size = format_number(value);
        } else if let Some(value) = entry.diameter {
            tool.kind = crate::session::ToolKind::Diameter;
            tool.size = format_number(value);
        } else if let Some(value) = entry.wire {
            tool.kind = crate::session::ToolKind::Wire;
            tool.size = format_number(value);
        }
    }
    op.material_name = entry.name.clone();
    op.override_fields.clear();
    session.dirty = true;
    Ok(format!("Applied material `{}`", entry.name))
}

/// Build a library entry from the selected operation's entered values only.
pub fn material_from_selected_operation(session: &JobSession, name: &str) -> Result<MaterialEntry, String> {
    let Some(crate::session::TreeSelection::Operation(index)) = session.selected else {
        return Err("select an operation before saving a material".to_string());
    };
    let op = session.operations.get(index).ok_or_else(|| "no operation is selected".to_string())?;
    let name = name.trim();
    if name.is_empty() {
        return Err("enter a name before saving a material to the library".to_string());
    }
    let mut entry = MaterialEntry { name: name.to_string(), ..MaterialEntry::default() };
    entry.depth = parse_opt_field(&op.depth)?;
    entry.step_down = parse_opt_field(&op.step_down)?;
    entry.cut_feed = parse_opt_field(&op.cut_feed)?;
    entry.plunge_feed = parse_opt_field(&op.plunge_feed)?;
    if let Some(fraction) = parse_opt_field(&op.power)? {
        entry.power = Some(PowerValue::from_v1_fraction(fraction));
    }
    entry.pierce_delay = parse_opt_field(&op.pierce_delay)?;
    entry.post_delay = parse_opt_field(&op.post_delay)?;
    if let Some(tool) = session.tools.iter().find(|tool| tool.id == op.tool_id)
        && let Some(size) = parse_opt_field(&tool.size)?
    {
        match tool.kind {
            crate::session::ToolKind::Kerf => entry.kerf = Some(size),
            crate::session::ToolKind::Diameter => entry.diameter = Some(size),
            crate::session::ToolKind::Wire => entry.wire = Some(size),
        }
    }
    Ok(entry)
}

fn parse_opt_field(text: &str) -> Result<Option<f64>, String> {
    let trimmed = text.trim();
    if trimmed.is_empty() {
        return Ok(None);
    }
    let value: f64 = trimmed.parse().map_err(|_| "a material field is not a number".to_string())?;
    if !value.is_finite() {
        return Err("a material field is not finite".to_string());
    }
    Ok(Some(value))
}

/// Append or replace a material on the selected machine profile.
pub fn save_material(store: &ProfileStore, session: &JobSession, entry: MaterialEntry) -> Result<String, String> {
    let Some((mut profile, head)) = session_profile(store, session)? else {
        return Err("select a machine before saving a material to the library".to_string());
    };
    let head_id = head.id.clone();
    let Some(head) = profile.heads.iter_mut().find(|item| item.id == head_id) else {
        return Err("the selected head was not found on the machine profile".to_string());
    };
    if let Some(existing) = head.materials.iter_mut().find(|item| item.name == entry.name) {
        *existing = entry.clone();
    } else {
        head.materials.push(entry.clone());
    }
    let id = if session.machine_profile.is_empty() {
        return Err("select a machine profile before saving a material".to_string());
    } else {
        session.machine_profile.clone()
    };
    store.save(&id, &profile).map_err(|err| err.to_string())?;
    Ok(format!("Saved material `{}` to the machine library", entry.name))
}

/// Load the machine a job session currently names, including resin profiles with no heads.
pub fn session_machine(store: &ProfileStore, session: &JobSession) -> Result<Option<MachineFile>, String> {
    if session.machine_profile.is_empty() && session.machine_path.is_empty() {
        return Ok(None);
    }
    let reference = JobMachineRef {
        profile: if session.machine_profile.is_empty() { None } else { Some(session.machine_profile.clone()) },
        path: if session.machine_path.is_empty() { None } else { Some(std::path::PathBuf::from(&session.machine_path)) },
        head: if session.machine_head.is_empty() { None } else { Some(session.machine_head.clone()) },
    };
    let profile = campanion_cli::load_job_ref(&reference, store).map_err(|err| err.to_string())?;
    Ok(Some(profile))
}

/// Load the profile a job session currently names, if any.
pub fn session_profile(store: &ProfileStore, session: &JobSession) -> Result<Option<(MachineFile, MachineHead)>, String> {
    if session.machine_profile.is_empty() && session.machine_path.is_empty() {
        return Ok(None);
    }
    let reference = JobMachineRef {
        profile: if session.machine_profile.is_empty() { None } else { Some(session.machine_profile.clone()) },
        path: if session.machine_path.is_empty() { None } else { Some(std::path::PathBuf::from(&session.machine_path)) },
        head: if session.machine_head.is_empty() { None } else { Some(session.machine_head.clone()) },
    };
    let profile = campanion_cli::load_job_ref(&reference, store).map_err(|err| err.to_string())?;
    let head = selected_head(&profile, &reference).map_err(|err| err.to_string())?.clone();
    Ok(Some((profile, head)))
}

/// Post suggested by the selected head, when the user has entered one.
pub fn session_post(store: &ProfileStore, session: &JobSession) -> Option<String> {
    let (profile, head) = session_profile(store, session).ok().flatten()?;
    effective_post(&profile, &head)
}

/// A profile used only to populate a screenshot of the manager. It is not a shipped default.
pub fn screenshot_example(name: &str) -> MachineFile {
    // Screenshot-only sample. Not a shipped default; values are clearly labelled as examples.

    MachineFile {
        name: name.to_string(),
        units: "mm".to_string(),
        work_area: Some(WorkArea { x_min: Some(0.0), x_max: Some(600.0), y_min: Some(0.0), y_max: Some(400.0), z_min: None, z_max: None }),
        controller: Some("grbl".to_string()),
        post: Some("grbl_laser".to_string()),
        kind: MachineKind::Gantry,
        bed: Some(campanion_cli::BedSize { x: 600.0, y: 400.0, z: None }),
        screen: None,
        kinematics: None,
        rx_buffer: None,
        heads: vec![MachineHead {
            id: "laser".to_string(),
            name: "CO2".to_string(),
            kind: "laser".to_string(),
            process: "laser".to_string(),
            post: Some("grbl_laser".to_string()),
            offset: None,
            safe_z: None,
            max_power: None,
            materials: vec![MaterialEntry {
                name: "Example: 3 mm acrylic (example values)".to_string(),
                kerf: Some(0.15),
                diameter: None,
                wire: None,
                depth: Some(3.0),
                step_down: Some(3.0),
                cut_feed: Some(300.0),
                plunge_feed: None,
                power: Some(PowerValue::percent(80.0)),
                passes: None,
                pierce_delay: None,
                post_delay: None,
            }],
            changer: None,
            tool_change: None,
        }],
    }
}

/// A laser profile filled with values a first-time user might type.
///
/// This is not a shipped default. Tests and the G3 screenshot harness write it into an empty
/// config directory the same way the Machines manager would after the user clicked New and
/// entered a bed, a post, and a material.
pub fn first_user_laser_profile() -> MachineFile {
    MachineFile {
        name: "My laser".to_string(),
        units: "mm".to_string(),
        work_area: Some(WorkArea { x_min: Some(0.0), x_max: Some(600.0), y_min: Some(0.0), y_max: Some(400.0), z_min: None, z_max: None }),
        controller: Some("grbl".to_string()),
        post: Some("grbl_laser".to_string()),
        kind: MachineKind::Gantry,
        bed: Some(campanion_cli::BedSize { x: 600.0, y: 400.0, z: None }),
        screen: None,
        kinematics: None,
        rx_buffer: None,
        heads: vec![MachineHead {
            id: "laser".to_string(),
            name: "CO2".to_string(),
            kind: "laser".to_string(),
            process: "laser".to_string(),
            post: Some("grbl_laser".to_string()),
            offset: None,
            safe_z: None,
            max_power: None,
            materials: vec![MaterialEntry {
                name: "3 mm plywood".to_string(),
                kerf: Some(0.15),
                diameter: None,
                wire: None,
                depth: Some(3.0),
                step_down: Some(3.0),
                cut_feed: Some(300.0),
                plunge_feed: None,
                power: Some(PowerValue::percent(80.0)),
                passes: None,
                pierce_delay: None,
                post_delay: None,
            }],
            changer: None,
            tool_change: None,
        }],
    }
}

/// A profile used only to populate a resin screenshot. It is not a shipped default.
///
/// No bed or screen size is filled in: those are machine limits and are not invented.
pub fn screenshot_example_resin(name: &str) -> MachineFile {
    MachineFile {
        name: name.to_string(),
        units: "mm".to_string(),
        work_area: None,
        controller: None,
        post: None,
        kind: MachineKind::Resin,
        bed: None,
        screen: None,
        kinematics: None,
        rx_buffer: None,
        heads: Vec::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::session::{OpDraft, ToolDraft, ToolKind, TreeSelection};

    #[test]
    fn apply_material_fills_only_entered_fields() {
        let mut session = JobSession::new();
        session.tools.push(ToolDraft { id: 1, name: String::new(), kind: ToolKind::Kerf, size: String::new() });
        session.operations.push(OpDraft::new_profile("outline", 1));
        session.selected = Some(TreeSelection::Operation(0));
        let entry = MaterialEntry {
            name: "acrylic".to_string(),
            kerf: Some(0.2),
            cut_feed: Some(250.0),
            power: Some(PowerValue::percent(50.0)),
            ..MaterialEntry::default()
        };
        apply_material(&mut session, &entry).expect("apply");
        assert_eq!(session.operations[0].cut_feed, "250");
        assert_eq!(session.operations[0].power, "0.5");
        assert!(session.operations[0].depth.is_empty());
        assert!(session.operations[0].pierce_delay.is_empty());
        assert_eq!(session.tools[0].size, "0.2");
        assert_eq!(session.tools[0].kind, ToolKind::Kerf);
    }

    #[test]
    fn process_from_id_maps_laser_and_rejects_unknown() {
        assert_eq!(process_from_id("laser"), Some((Workspace::ThermalJet, SubProcess::Laser)));
        assert_eq!(process_from_id("spark"), None);
    }

    #[test]
    fn screenshot_example_is_labelled_as_example_values() {
        let profile = screenshot_example("Example shop laser (example values)");
        assert!(profile.name.contains("example values"), "{}", profile.name);
        assert!(profile.heads[0].materials[0].name.contains("example values"));
    }
}
