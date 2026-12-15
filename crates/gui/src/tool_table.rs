//! Per-machine tool table and one-time machine setup. UI state only.
//!
//! Nothing here reads or writes a file, a post, or a job. Load, save-preset and load-preset go
//! through [`ToolTableBackend`]. Reset and Add Tool change the in-memory table for the current
//! machine.

/// Confirm copy shown before Reset clears the current machine's table.
pub const RESET_CONFIRM: &str = "Clear this machine's tool table?";

/// A name-only row. There is no diameter, feed, or other tool schema yet.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ToolRow {
    /// Label the user typed, or a placeholder name. Not a tool definition.
    pub name: String,
}

/// In-memory rows for one machine. Starts empty.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct ToolTable {
    /// Rows in display order.
    pub rows: Vec<ToolRow>,
}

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

/// Stub a later pre-flight check can call. Not wired to planning or posting.
pub fn preflight_refusal(setup: &MachineSetup) -> Option<&'static str> {
    if setup.is_complete() { None } else { Some("required machine setup value is missing") }
}

/// File and preset actions. Reset and Add Tool are not here; they edit UI state directly.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TableAction {
    /// Load a tool table from a file.
    Load,
    /// Save the current table as a named preset.
    SavePreset,
    /// Load a saved preset.
    LoadPreset,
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

/// UI record for one machine: setup, tool table, and whether the setup dialog already auto-opened.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct MachineRecord {
    /// One-time setup. Empty until the user types values.
    pub setup: MachineSetup,
    /// Tool table for this machine only.
    pub tools: ToolTable,
    /// Placeholder machine-type choice. Empty until a definition supplies types.
    pub type_label: String,
    /// True after the setup dialog has auto-opened once for this machine.
    pub prompted: bool,
}

/// Tool tables and setup keyed by the selected machine id. An empty id is the "no machine" key.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct MachineLibrary {
    records: std::collections::BTreeMap<String, MachineRecord>,
}

impl MachineLibrary {
    /// No machines recorded yet.
    pub fn new() -> Self {
        Self::default()
    }

    /// Rows for `machine_id`. Missing machines have an empty table.
    pub fn tools(&self, machine_id: &str) -> &[ToolRow] {
        self.records.get(machine_id).map(|record| record.tools.rows.as_slice()).unwrap_or(&[])
    }

    /// Setup for `machine_id`. Missing machines are empty and incomplete.
    pub fn setup(&self, machine_id: &str) -> MachineSetup {
        self.records.get(machine_id).map(|record| record.setup.clone()).unwrap_or_default()
    }

    /// Mutable setup, creating an empty record when needed.
    pub fn setup_mut(&mut self, machine_id: &str) -> &mut MachineSetup {
        &mut self.record_mut(machine_id).setup
    }

    /// Placeholder type label. Empty when the machine has no record yet.
    pub fn type_label(&self, machine_id: &str) -> &str {
        self.records.get(machine_id).map(|record| record.type_label.as_str()).unwrap_or("")
    }

    /// Append a name-only row. Blank names are refused so the table does not gain invented data.
    pub fn add_tool(&mut self, machine_id: &str, name: &str) -> bool {
        let name = name.trim();
        if name.is_empty() {
            return false;
        }
        self.record_mut(machine_id).tools.rows.push(ToolRow { name: name.to_string() });
        true
    }

    /// Drop every row on this machine's table. Other machines are untouched.
    pub fn clear_tools(&mut self, machine_id: &str) {
        self.record_mut(machine_id).tools.rows.clear();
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

    fn record_mut(&mut self, machine_id: &str) -> &mut MachineRecord {
        self.records.entry(machine_id.to_string()).or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tables_follow_the_selected_machine() {
        let mut library = MachineLibrary::new();
        assert!(library.tools("alpha").is_empty());
        assert!(library.add_tool("alpha", "Placeholder A"));
        assert!(!library.add_tool("alpha", "   "));
        assert!(library.tools("beta").is_empty());
        assert!(library.add_tool("beta", "Placeholder B"));
        assert_eq!(library.tools("alpha").len(), 1);
        assert_eq!(library.tools("alpha")[0].name, "Placeholder A");
        assert_eq!(library.tools("beta")[0].name, "Placeholder B");
        library.clear_tools("beta");
        assert!(library.tools("beta").is_empty());
        assert_eq!(library.tools("alpha").len(), 1);
    }

    #[test]
    fn reset_confirm_copy_and_clear_are_local() {
        assert_eq!(RESET_CONFIRM, "Clear this machine's tool table?");
        let mut library = MachineLibrary::new();
        assert!(library.add_tool("alpha", "Placeholder A"));
        library.clear_tools("alpha");
        assert!(library.tools("alpha").is_empty());
    }

    #[test]
    fn file_actions_are_unimplemented_and_do_not_edit_rows() {
        let mut library = MachineLibrary::new();
        assert!(library.add_tool("alpha", "Placeholder A"));
        let mut backend = UnimplementedToolTables;
        for action in [TableAction::Load, TableAction::SavePreset, TableAction::LoadPreset] {
            let err = backend.run(action, "alpha");
            assert_eq!(err, Err("not implemented yet"));
        }
        assert_eq!(library.tools("alpha").len(), 1);
    }

    #[test]
    fn setup_starts_empty_and_preflight_refuses_until_every_field_is_typed() {
        let setup = MachineSetup::default();
        assert!(!setup.is_complete());
        assert_eq!(setup.missing_fields(), vec!["Footprint", "Build area", "Post processor", "Firmware"]);
        assert_eq!(preflight_refusal(&setup), Some("required machine setup value is missing"));

        let partial = MachineSetup { footprint: "  ".to_string(), build_area: "100".to_string(), ..MachineSetup::default() };
        assert!(!partial.is_complete());
        assert!(preflight_refusal(&partial).is_some());

        let full = MachineSetup {
            footprint: "typed".to_string(),
            build_area: "typed".to_string(),
            post_processor: "typed".to_string(),
            firmware: "typed".to_string(),
        };
        assert!(full.is_complete());
        assert!(full.missing_fields().is_empty());
        assert_eq!(preflight_refusal(&full), None);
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
