//! Per-machine tool table and machine setup records.
//!
//! Rows come from the machine settings. Reset blanks fields after a confirmation. Numbers are
//! retired instead of deleted. File text is validated by [`crate::presets`].

pub use crate::tool_rows::{RENUMBER_CONFIRM, RESET_CONFIRM, ToolRow, ToolTableState};

/// One-time machine setup. Every field starts empty. Nothing here is a guessed default.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct MachineSetup {
    /// Footprint text. Empty until the user types it.
    pub footprint: String,
    /// Build area or workspace size text. Empty until the user types it.
    pub build_area: String,
    /// Post processor name. Empty until the user types it.
    pub post_processor: String,
    /// Firmware type text. Empty until the user types it.
    pub firmware: String,
}

impl MachineSetup {
    /// True when every required field has non-whitespace text.
    pub fn is_complete(&self) -> bool {
        [self.footprint.as_str(), self.build_area.as_str(), self.post_processor.as_str(), self.firmware.as_str()]
            .iter()
            .all(|value| !value.trim().is_empty())
    }

    /// Labels of required fields that are still blank.
    pub fn missing_fields(&self) -> Vec<&'static str> {
        let mut missing = Vec::new();
        if self.footprint.trim().is_empty() {
            missing.push("Footprint");
        }
        if self.build_area.trim().is_empty() {
            missing.push("Build area");
        }
        if self.post_processor.trim().is_empty() {
            missing.push("Post processor");
        }
        if self.firmware.trim().is_empty() {
            missing.push("Firmware");
        }
        missing
    }
}

/// First refusal for this machine, if any. Not wired to planning or posting.
pub fn preflight_refusal(record: &MachineRecord) -> Option<String> {
    record.refusal()
}

/// File and preset actions on the tool table. Add Tool is not an action.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TableAction {
    /// Load a tool table from a file.
    Load,
    /// Open the saved-preset browser.
    ViewPresets,
    /// Save the current table as a named preset.
    SavePreset,
}

/// Backend for the file and preset actions. The shell's stub returns an error and writes nothing.
pub trait ToolTableBackend {
    /// Run `action` for `machine_id`. `Err` is a short notice for the UI.
    fn run(&mut self, action: TableAction, machine_id: &str) -> Result<(), &'static str>;
}

/// Placeholder backend. Every action reports that it is not implemented.
#[derive(Debug, Default, Clone, Copy)]
pub struct UnimplementedToolTables;

impl ToolTableBackend for UnimplementedToolTables {
    fn run(&mut self, _action: TableAction, _machine_id: &str) -> Result<(), &'static str> {
        Err("not implemented yet")
    }
}

/// UI record for one machine.
#[derive(Debug, Clone, PartialEq)]
pub struct MachineRecord {
    /// Footprint and related text.
    pub setup: MachineSetup,
    /// Heads, swap tree, changer and limits.
    pub model: crate::machine_model::MachineModel,
    /// Numbered tool rows.
    pub tools: ToolTableState,
    /// Saved profiles.
    pub profiles: crate::presets::ProfileLibrary,
    /// Applied tool-table copy, when one has been applied.
    pub applied_tools: Option<crate::presets::AppliedCopy>,
    /// Material tab.
    pub materials: crate::material_job::MaterialJob,
    /// True after the setup dialog has auto-opened once for this machine.
    pub prompted: bool,
}

impl Default for MachineRecord {
    fn default() -> Self {
        let mut profiles = crate::presets::ProfileLibrary::new();
        profiles.ensure_default_tool_table();
        Self {
            setup: MachineSetup::default(),
            model: crate::machine_model::MachineModel::default(),
            tools: ToolTableState::default(),
            profiles,
            applied_tools: None,
            materials: crate::material_job::MaterialJob::default(),
            prompted: false,
        }
    }
}

impl MachineRecord {
    /// Every current refusal, joined into one message.
    pub fn refusal(&self) -> Option<String> {
        let mut reasons = Vec::new();
        if !self.setup.is_complete() {
            reasons.push("required machine setup value is missing".to_string());
        }
        reasons.extend(crate::machine_model::model_refusals(&self.model));
        for row in self.tools.visible() {
            if let Some(reason) = crate::machine_model::override_refusal(&self.model.changer, &row_override(row)) {
                reasons.push(format!("tool {}: {reason}", row.number));
            }
        }
        let equipped: Vec<(u32, Option<crate::tool_editor::ToolKind>)> =
            self.tools.visible().iter().map(|row| (row.number, row.editor.kind)).collect();
        reasons.extend(crate::material_job::material_refusals(&self.model, &self.materials, &equipped));
        if let Some(applied) = &self.applied_tools
            && applied.needs_review
        {
            reasons.push("preset needs review".to_string());
        }
        if let Some(reason) = crate::machine_model::process_limit_refusal(&self.model, hotend_temp(&self.materials), laser_power(&self.materials)) {
            reasons.push(reason);
        }
        if reasons.is_empty() { None } else { Some(reasons.join("; ")) }
    }
}

fn row_override(row: &ToolRow) -> crate::machine_model::SwapOverride {
    use crate::tool_editor::ToolBody;
    let mut tool = crate::machine_model::SwapOverride::default();
    if let Some(ToolBody::Spindle(fields)) = &row.editor.body {
        tool.diameter = fields.cutting_diameter;
        tool.length = fields.shoulder_length;
    }
    tool
}

fn hotend_temp(job: &crate::material_job::MaterialJob) -> Option<f64> {
    job.process.iter().find_map(|row| row.temperature)
}

fn laser_power(job: &crate::material_job::MaterialJob) -> Option<f64> {
    job.process.iter().find_map(|row| row.laser_power)
}

/// Tool tables and setup keyed by the selected machine id. An empty id is the "no machine" key.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MachineLibrary {
    records: std::collections::BTreeMap<String, MachineRecord>,
}

impl MachineLibrary {
    /// No machines recorded yet.
    pub fn new() -> Self {
        Self::default()
    }

    /// Active rows for `machine_id`.
    pub fn visible_tools(&self, machine_id: &str) -> Vec<ToolRow> {
        self.records.get(machine_id).map(|record| record.tools.visible().into_iter().cloned().collect()).unwrap_or_default()
    }

    /// The record, creating an empty one when needed.
    pub fn record_mut(&mut self, machine_id: &str) -> &mut MachineRecord {
        self.records.entry(machine_id.to_string()).or_default()
    }

    /// Sync tool rows to the machine settings.
    pub fn sync_tools(&mut self, machine_id: &str) -> Result<(), String> {
        let record = self.record_mut(machine_id);
        record.tools.sync(&record.model)
    }

    /// Setup for `machine_id`. Missing machines are empty and incomplete.
    pub fn setup(&self, machine_id: &str) -> MachineSetup {
        self.records.get(machine_id).map(|record| record.setup.clone()).unwrap_or_default()
    }

    /// Mutable setup, creating an empty record when needed.
    pub fn setup_mut(&mut self, machine_id: &str) -> &mut MachineSetup {
        &mut self.record_mut(machine_id).setup
    }

    /// Type label, or an empty string when no type has been chosen.
    pub fn type_label(&self, machine_id: &str) -> String {
        self.records.get(machine_id).and_then(|record| record.model.kind).map(|kind| kind.label().to_string()).unwrap_or_default()
    }

    /// Machine-card subtitle from the GUI type and checked heads.
    pub fn card_detail(&self, machine_id: &str) -> String {
        let Some(record) = self.records.get(machine_id) else {
            return crate::machine_model::machine_card_detail("", &[]);
        };
        let heads = record.model.heads.checked_labels();
        let label = record.model.kind.map(crate::machine_model::MachineKind::label).unwrap_or("");
        crate::machine_model::machine_card_detail(label, &heads)
    }

    /// Blank active tool fields. Rows and retired numbers stay.
    pub fn reset_tools(&mut self, machine_id: &str) {
        self.record_mut(machine_id).tools.reset_fields();
    }

    /// Whether the setup dialog should open on its own for this selection.
    ///
    /// True only the first time an incomplete machine is selected. Later selections stay quiet.
    pub fn note_selected(&mut self, machine_id: &str) -> bool {
        let record = self.record_mut(machine_id);
        if record.setup.is_complete() || record.prompted {
            return false;
        }
        record.prompted = true;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record_with(setup: MachineSetup) -> MachineRecord {
        MachineRecord { setup, ..MachineRecord::default() }
    }

    #[test]
    fn tables_follow_the_selected_machine() {
        let mut library = MachineLibrary::new();
        library.sync_tools("alpha").unwrap_or_default();
        library.sync_tools("beta").unwrap_or_default();
        if let Some(row) = library.record_mut("alpha").tools.rows.iter_mut().find(|row| row.active) {
            row.editor.name = "Placeholder A".to_string();
        }
        if let Some(row) = library.record_mut("beta").tools.rows.iter_mut().find(|row| row.active) {
            row.editor.name = "Placeholder B".to_string();
        }
        assert_eq!(library.visible_tools("alpha").len(), 1);
        assert_eq!(library.visible_tools("alpha")[0].editor.name, "Placeholder A");
        assert_eq!(library.visible_tools("beta")[0].editor.name, "Placeholder B");
        library.reset_tools("beta");
        assert!(library.visible_tools("beta")[0].editor.name.is_empty());
        assert_eq!(library.visible_tools("alpha")[0].editor.name, "Placeholder A");
    }

    #[test]
    fn reset_confirm_copy_blanks_fields_and_keeps_the_row() {
        assert_eq!(RESET_CONFIRM, "Clear this machine's tool table?");
        let mut library = MachineLibrary::new();
        library.sync_tools("alpha").unwrap_or_default();
        library.reset_tools("alpha");
        assert_eq!(library.visible_tools("alpha").len(), 1);
        assert!(library.visible_tools("alpha")[0].editor.name.is_empty());
    }

    #[test]
    fn file_actions_do_not_include_add_tool() {
        let actions = [TableAction::Load, TableAction::ViewPresets, TableAction::SavePreset];
        assert_eq!(actions.len(), 3);
        let mut backend = UnimplementedToolTables;
        assert_eq!(backend.run(TableAction::Load, "alpha"), Err("not implemented yet"));
    }

    #[test]
    fn setup_starts_empty_and_preflight_refuses_until_every_field_is_typed() {
        let setup = MachineSetup::default();
        assert!(!setup.is_complete());
        assert_eq!(setup.missing_fields(), vec!["Footprint", "Build area", "Post processor", "Firmware"]);
        let partial = MachineSetup { footprint: "  ".to_string(), build_area: "100".to_string(), ..MachineSetup::default() };
        assert!(preflight_refusal(&record_with(partial)).unwrap_or_default().contains("required machine setup value is missing"));

        let full = MachineSetup {
            footprint: "typed".to_string(),
            build_area: "typed".to_string(),
            post_processor: "typed".to_string(),
            firmware: "typed".to_string(),
        };
        assert!(full.is_complete());
        assert!(full.missing_fields().is_empty());
        assert_eq!(preflight_refusal(&record_with(full)), None);
    }

    #[test]
    fn needs_review_blocks_the_job() {
        let mut record = MachineRecord {
            setup: MachineSetup {
                footprint: "a".to_string(),
                build_area: "b".to_string(),
                post_processor: "c".to_string(),
                firmware: "d".to_string(),
            },
            applied_tools: Some(crate::presets::AppliedCopy {
                source_name: "other".to_string(),
                source_revision: 1,
                out_of_date: false,
                needs_review: true,
                review_diffs: vec!["hotend type".to_string()],
                body: serde_json::Map::new(),
            }),
            ..MachineRecord::default()
        };
        assert!(preflight_refusal(&record).unwrap_or_default().contains("needs review"));
        if let Some(applied) = record.applied_tools.as_mut() {
            applied.needs_review = false;
        }
        assert_eq!(preflight_refusal(&record), None);
    }

    #[test]
    fn setup_prompt_happens_once_per_incomplete_machine() {
        let mut library = MachineLibrary::new();
        assert!(library.note_selected("alpha"));
        assert!(!library.note_selected("alpha"));
        assert!(library.note_selected("beta"));
        library.setup_mut("beta").footprint = "a".to_string();
        library.setup_mut("beta").build_area = "b".to_string();
        library.setup_mut("beta").post_processor = "c".to_string();
        library.setup_mut("beta").firmware = "d".to_string();
        assert!(library.setup("beta").is_complete());
        assert!(!library.note_selected("beta"));
        assert!(library.type_label("alpha").is_empty());
        assert!(library.setup("alpha").footprint.is_empty());
    }
}
