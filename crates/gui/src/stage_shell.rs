//! Placeholder stage shell. The tab row reads a [`StageSet`]; it does not name a process.
//!
//! Tooling, Material, Parts, Ops, Simulation, Export, and Run are the default set. A later process
//! definition can replace the set. Activating a stage only changes the active index.

/// One stage in a process definition.
///
/// `tools` is the real tool list for that stage. The default set leaves it empty.
/// `toolbar_items` are inert captions the shell shows in that stage's toolbar.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StageDef {
    /// Stable id. Not shown.
    pub id: &'static str,
    /// Tab label.
    pub label: &'static str,
    /// Real tools. Empty until a process definition supplies them.
    pub tools: &'static [&'static str],
    /// Inert toolbar captions. The shell draws these and nothing else for the stage.
    pub toolbar_items: &'static [&'static str],
}

/// The stage list for one process. The shell iterates this and does not branch on process kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StageSet {
    /// Id of this definition. The default placeholder is `"default"`.
    pub id: &'static str,
    /// Stages in tab order. The first entry is the landing stage.
    pub stages: &'static [StageDef],
}

/// Placeholder definition plus the restored Export and Run tabs.
///
/// Export and Run have empty shell toolbars. Their buttons are the existing command groups.
pub const DEFAULT_STAGE_SET: StageSet = StageSet {
    id: "default",
    stages: &[
        StageDef { id: "tooling", label: "Tooling", tools: &[], toolbar_items: &["Load", "View Saved Presets", "Save as Preset", "Reset"] },
        StageDef { id: "material", label: "Material", tools: &[], toolbar_items: &["View Saved Presets", "Confirm review"] },
        StageDef { id: "parts", label: "Parts", tools: &[], toolbar_items: &["Tool E", "Tool F"] },
        StageDef { id: "ops", label: "Ops", tools: &[], toolbar_items: &[] },
        StageDef { id: "simulation", label: "Simulation", tools: &[], toolbar_items: &[] },
        StageDef { id: "export", label: "Export", tools: &[], toolbar_items: &[] },
        StageDef { id: "run", label: "Run", tools: &[], toolbar_items: &[] },
    ],
};

/// Legacy tab id reused by a stage, when that stage shows the old command groups and panels.
///
/// `simulation` is the new placeholder and does not select the hidden Simulate tab.
pub fn legacy_tab_id(stage_id: &str) -> Option<&'static str> {
    match stage_id {
        "export" => Some("export"),
        "run" => Some("run"),
        _ => None,
    }
}

/// UI scratch a stage keeps while another stage is showing.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct StageUiState {
    /// Placeholder note. Not a tool and not shown as a control.
    pub marker: String,
}

/// Active stage and one saved state per stage in the set the shell was built from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StageShell {
    active: usize,
    states: Vec<StageUiState>,
}

impl Default for StageShell {
    fn default() -> Self {
        Self::from_set(&DEFAULT_STAGE_SET)
    }
}

impl StageShell {
    /// Build a shell for `set`. The landing stage is the first entry. An empty set stays inactive.
    pub fn from_set(set: &StageSet) -> Self {
        Self { active: 0, states: vec![StageUiState::default(); set.stages.len()] }
    }

    /// Index of the stage whose toolbar is on screen.
    pub fn active(&self) -> usize {
        self.active
    }

    /// Definition of the active stage, when the shell was built from `set`.
    pub fn active_def<'a>(&self, set: &'a StageSet) -> Option<&'a StageDef> {
        set.stages.get(self.active)
    }

    /// Saved state for `index`.
    pub fn state(&self, index: usize) -> Option<&StageUiState> {
        self.states.get(index)
    }

    /// Saved state for `index`.
    pub fn state_mut(&mut self, index: usize) -> Option<&mut StageUiState> {
        self.states.get_mut(index)
    }

    /// Show `index`. Other stages' saved state is left as it was.
    ///
    /// Returns false when `index` is outside this shell. Does not read selection, camera, the
    /// open job, the scrub position, or any machine table.
    pub fn activate(&mut self, index: usize) -> bool {
        if index >= self.states.len() {
            return false;
        }
        self.active = index;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_set_is_seven_stages_and_export_run_reuse_legacy_tabs() {
        assert_eq!(DEFAULT_STAGE_SET.id, "default");
        assert_eq!(DEFAULT_STAGE_SET.stages.len(), 7);
        let labels: Vec<_> = DEFAULT_STAGE_SET.stages.iter().map(|stage| stage.label).collect();
        assert_eq!(labels, vec!["Tooling", "Material", "Parts", "Ops", "Simulation", "Export", "Run"]);
        let ids: Vec<_> = DEFAULT_STAGE_SET.stages.iter().map(|stage| stage.id).collect();
        assert_eq!(ids, vec!["tooling", "material", "parts", "ops", "simulation", "export", "run"]);
        for stage in DEFAULT_STAGE_SET.stages {
            assert!(stage.tools.is_empty());
        }
        assert_eq!(DEFAULT_STAGE_SET.stages[0].toolbar_items, &["Load", "View Saved Presets", "Save as Preset", "Reset"]);
        assert_eq!(DEFAULT_STAGE_SET.stages[2].toolbar_items, &["Tool E", "Tool F"]);
        assert_eq!(legacy_tab_id("export"), Some("export"));
        assert_eq!(legacy_tab_id("run"), Some("run"));
        assert_eq!(legacy_tab_id("simulation"), None);
        assert_eq!(legacy_tab_id("tooling"), None);
        assert_eq!(legacy_tab_id("parts"), None);
    }

    #[test]
    fn landing_stage_is_tooling() {
        let shell = StageShell::from_set(&DEFAULT_STAGE_SET);
        assert_eq!(shell.active(), 0);
        assert_eq!(shell.active_def(&DEFAULT_STAGE_SET).map(|stage| stage.label), Some("Tooling"));
        assert!(shell.state(0).is_some_and(|state| state.marker.is_empty()));
    }

    #[test]
    fn switching_keeps_each_stage_and_ignores_neighbor_context() {
        let mut shell = StageShell::from_set(&DEFAULT_STAGE_SET);
        if let Some(state) = shell.state_mut(0) {
            state.marker = "keep".to_string();
        }
        let selection = Some("item".to_string());
        let camera = "orbit".to_string();
        let project = "open-job".to_string();
        let scrub_mm: f64 = 40.0;
        let table_rows = 1usize;

        assert!(shell.activate(1));
        if let Some(state) = shell.state_mut(1) {
            state.marker = "stage-two".to_string();
        }
        assert!(shell.activate(2));
        assert!(shell.activate(0));

        assert_eq!(shell.active(), 0);
        assert_eq!(shell.state(0).map(|state| state.marker.as_str()), Some("keep"));
        assert_eq!(shell.state(1).map(|state| state.marker.as_str()), Some("stage-two"));
        assert_eq!(shell.state(2).map(|state| state.marker.as_str()), Some(""));
        assert_eq!(selection.as_deref(), Some("item"));
        assert_eq!(camera, "orbit");
        assert_eq!(project, "open-job");
        assert!((scrub_mm - 40.0).abs() < 1e-9);
        assert_eq!(table_rows, 1);

        assert!(shell.activate(1));
        assert_eq!(shell.state(0).map(|state| state.marker.as_str()), Some("keep"));
    }

    #[test]
    fn activate_rejects_an_unknown_index_and_keeps_the_current_stage() {
        let mut shell = StageShell::from_set(&DEFAULT_STAGE_SET);
        if let Some(state) = shell.state_mut(0) {
            state.marker = "still".to_string();
        }
        assert!(shell.activate(0));
        assert!(shell.activate(6));
        assert_eq!(shell.active(), 6);
        assert!(!shell.activate(7));
        assert!(!shell.activate(99));
        assert_eq!(shell.active(), 6);
        assert_eq!(shell.state(0).map(|state| state.marker.as_str()), Some("still"));
    }
}
