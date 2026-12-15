//! In-memory presets and profile import. Files are JSON text. Nothing here posts G-code.

use serde_json::{Map, Value};

/// Name of the tool-table preset each machine starts with.
pub const DEFAULT_TOOL_TABLE: &str = "Default tool table";

/// Hardware fields used to match a preset to a hotend. Blank diameters do not match a filled one.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct HardwareSignature {
    /// Nozzle diameter, millimetres.
    pub nozzle_diameter: Option<f64>,
    /// Filament diameter, millimetres.
    pub filament_diameter: Option<f64>,
    /// Hotend type text.
    pub hotend_type: String,
    /// Nozzle material text.
    pub nozzle_material: String,
    /// High-flow nozzle.
    pub high_flow: bool,
}

/// Where a preset sits relative to the equipped hardware.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MatchClass {
    /// Nozzle, filament, type, material and high-flow all match. Ready to run.
    Exact,
    /// Nozzle and filament match. The listed fields differ.
    Other { diffs: Vec<String> },
    /// Nozzle or filament diameter differs. Do not offer this preset.
    Hidden,
}

/// One preset the user can pick from a grouped matcher.
#[derive(Debug, Clone, PartialEq)]
pub struct PresetPick {
    /// Preset name.
    pub name: String,
    /// Exact or other. Hidden presets are not picks.
    pub class: MatchClass,
}

/// Split presets into Exact match and Other setups. Different diameters are omitted.
pub fn visible_matches(hardware: &HardwareSignature, presets: &[(String, HardwareSignature)]) -> (Vec<String>, Vec<(String, Vec<String>)>) {
    let mut exact = Vec::new();
    let mut other = Vec::new();
    for (name, signature) in presets {
        match match_preset(hardware, signature) {
            MatchClass::Exact => exact.push(name.clone()),
            MatchClass::Other { diffs } => other.push((name.clone(), diffs)),
            MatchClass::Hidden => {}
        }
    }
    (exact, other)
}

/// Whether picking `class` must block the job until the user confirms the review.
pub fn review_state(class: &MatchClass) -> (bool, Vec<String>) {
    match class {
        MatchClass::Other { diffs } => (true, diffs.clone()),
        MatchClass::Exact | MatchClass::Hidden => (false, Vec::new()),
    }
}

/// Classify `preset` against the equipped hardware.
pub fn match_preset(hardware: &HardwareSignature, preset: &HardwareSignature) -> MatchClass {
    if !same_diameter(hardware.nozzle_diameter, preset.nozzle_diameter) || !same_diameter(hardware.filament_diameter, preset.filament_diameter) {
        return MatchClass::Hidden;
    }
    let mut diffs = Vec::new();
    if hardware.hotend_type.trim() != preset.hotend_type.trim() {
        diffs.push("hotend type".to_string());
    }
    if hardware.nozzle_material.trim() != preset.nozzle_material.trim() {
        diffs.push("nozzle material".to_string());
    }
    if hardware.high_flow != preset.high_flow {
        diffs.push("high-flow".to_string());
    }
    if diffs.is_empty() { MatchClass::Exact } else { MatchClass::Other { diffs } }
}

fn same_diameter(left: Option<f64>, right: Option<f64>) -> bool {
    match (left, right) {
        (Some(a), Some(b)) => (a - b).abs() < 1e-9,
        (None, None) => true,
        _ => false,
    }
}

/// What kind of profile a JSON file holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProfileKind {
    /// Machine setup.
    MachineSetup,
    /// Tool preset.
    ToolPreset,
    /// Material or process profile.
    MaterialProfile,
    /// Post notes kept in the GUI. This is not a post processor.
    Post,
}

impl ProfileKind {
    /// JSON `kind` string.
    pub const fn tag(self) -> &'static str {
        match self {
            ProfileKind::MachineSetup => "machine-setup",
            ProfileKind::ToolPreset => "tool-preset",
            ProfileKind::MaterialProfile => "material-profile",
            ProfileKind::Post => "post",
        }
    }

    fn parse(tag: &str) -> Option<Self> {
        match tag {
            "machine-setup" => Some(ProfileKind::MachineSetup),
            "tool-preset" => Some(ProfileKind::ToolPreset),
            "material-profile" => Some(ProfileKind::MaterialProfile),
            "post" => Some(ProfileKind::Post),
            _ => None,
        }
    }
}

/// One saved profile. `body` is a JSON object the editor understands.
#[derive(Debug, Clone, PartialEq)]
pub struct Profile {
    /// Profile name.
    pub name: String,
    /// Which editor owns it.
    pub kind: ProfileKind,
    /// Profile body.
    pub body: Map<String, Value>,
    /// Bumped when the body changes.
    pub revision: u64,
}

/// A copy applied from a preset. `out_of_date` is set when the source revision moves.
#[derive(Debug, Clone, PartialEq)]
pub struct AppliedCopy {
    /// Preset name this was copied from.
    pub source_name: String,
    /// Source revision at apply time.
    pub source_revision: u64,
    /// True when the source has changed since the copy was applied.
    pub out_of_date: bool,
    /// True when the user picked a preset from Other setups and has not confirmed it.
    pub needs_review: bool,
    /// Fields that differed, when `needs_review` is set.
    pub review_diffs: Vec<String>,
    /// Copied body.
    pub body: Map<String, Value>,
}

impl AppliedCopy {
    /// Copy `profile` as it stands now.
    pub fn from_profile(profile: &Profile) -> Self {
        Self {
            source_name: profile.name.clone(),
            source_revision: profile.revision,
            out_of_date: false,
            needs_review: false,
            review_diffs: Vec::new(),
            body: profile.body.clone(),
        }
    }

    /// Mark the copy out of date when the source revision differs.
    pub fn refresh_flag(&mut self, source: &Profile) {
        self.out_of_date = self.source_name == source.name && self.source_revision != source.revision;
    }
}

/// How to resolve an import whose name is already used.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClashChoice {
    /// Do not import yet. The caller must ask.
    Ask,
    /// Overwrite the existing profile.
    Replace,
    /// Keep the existing profile and store the import under a new name.
    KeepBoth,
}

/// Result of reading a profile file.
#[derive(Debug, Clone, PartialEq)]
pub enum ImportOutcome {
    /// The profile was stored.
    Stored { name: String },
    /// The name is already used. Ask the user before calling again.
    Clash { name: String },
}

/// Profiles of every kind, for one machine.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ProfileLibrary {
    /// Saved profiles.
    pub profiles: Vec<Profile>,
}

impl ProfileLibrary {
    /// Empty library with no default tool table yet.
    pub fn new() -> Self {
        Self::default()
    }

    /// Ensure the default tool-table preset exists.
    pub fn ensure_default_tool_table(&mut self) {
        if !self.profiles.iter().any(|profile| profile.kind == ProfileKind::ToolPreset && profile.name == DEFAULT_TOOL_TABLE) {
            self.profiles.push(Profile { name: DEFAULT_TOOL_TABLE.to_string(), kind: ProfileKind::ToolPreset, body: Map::new(), revision: 1 });
        }
    }

    /// Find a profile.
    pub fn get(&self, kind: ProfileKind, name: &str) -> Option<&Profile> {
        self.profiles.iter().find(|profile| profile.kind == kind && profile.name == name)
    }

    /// Find a profile.
    pub fn get_mut(&mut self, kind: ProfileKind, name: &str) -> Option<&mut Profile> {
        self.profiles.iter_mut().find(|profile| profile.kind == kind && profile.name == name)
    }

    /// Store a new body under `name`, bumping the revision when it already exists.
    pub fn save(&mut self, kind: ProfileKind, name: &str, body: Map<String, Value>) -> Result<(), String> {
        let name = name.trim();
        if name.is_empty() {
            return Err("profile name is blank".to_string());
        }
        if let Some(profile) = self.get_mut(kind, name) {
            profile.body = body;
            profile.revision = profile.revision.saturating_add(1);
        } else {
            self.profiles.push(Profile { name: name.to_string(), kind, body, revision: 1 });
        }
        Ok(())
    }

    /// Copy `name` to `Copy of <name>`. The original body and revision stay as they were.
    pub fn duplicate(&mut self, kind: ProfileKind, name: &str) -> Result<String, String> {
        let original = self.get(kind, name).ok_or_else(|| format!("no profile named {name}"))?;
        let body = original.body.clone();
        let revision_before = original.revision;
        let new_name = unique_copy_name(&self.profiles, kind, name);
        self.profiles.push(Profile { name: new_name.clone(), kind, body, revision: 1 });
        let still = self.get(kind, name).map(|profile| profile.revision);
        if still != Some(revision_before) {
            return Err("duplicate changed the original".to_string());
        }
        Ok(new_name)
    }

    /// JSON text for one profile.
    pub fn export_json(&self, kind: ProfileKind, name: &str) -> Result<String, String> {
        let profile = self.get(kind, name).ok_or_else(|| format!("no profile named {name}"))?;
        let value = serde_json::json!({
            "name": profile.name,
            "kind": profile.kind.tag(),
            "body": profile.body,
        });
        serde_json::to_string_pretty(&value).map_err(|err| err.to_string())
    }

    /// Validate JSON and store it. A name clash follows `choice`.
    pub fn import_json(&mut self, text: &str, choice: ClashChoice) -> Result<ImportOutcome, String> {
        let value: Value = serde_json::from_str(text).map_err(|_| "import is not JSON".to_string())?;
        let object = value.as_object().ok_or_else(|| "import must be a JSON object".to_string())?;
        let name = object
            .get("name")
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|name| !name.is_empty())
            .ok_or_else(|| "import name is blank".to_string())?;
        let kind =
            object.get("kind").and_then(Value::as_str).and_then(ProfileKind::parse).ok_or_else(|| "import kind is missing or unknown".to_string())?;
        let body = object.get("body").and_then(Value::as_object).cloned().ok_or_else(|| "import body must be a JSON object".to_string())?;
        if self.get(kind, name).is_some() {
            match choice {
                ClashChoice::Ask => return Ok(ImportOutcome::Clash { name: name.to_string() }),
                ClashChoice::Replace => {
                    self.save(kind, name, body)?;
                    return Ok(ImportOutcome::Stored { name: name.to_string() });
                }
                ClashChoice::KeepBoth => {
                    let renamed = unique_suffix(self, kind, name);
                    self.save(kind, &renamed, body)?;
                    return Ok(ImportOutcome::Stored { name: renamed });
                }
            }
        }
        self.save(kind, name, body)?;
        Ok(ImportOutcome::Stored { name: name.to_string() })
    }
}

fn unique_copy_name(profiles: &[Profile], kind: ProfileKind, name: &str) -> String {
    let base = format!("Copy of {name}");
    if !profiles.iter().any(|profile| profile.kind == kind && profile.name == base) {
        return base;
    }
    let mut index = 2u32;
    loop {
        let candidate = format!("Copy of {name} ({index})");
        if !profiles.iter().any(|profile| profile.kind == kind && profile.name == candidate) {
            return candidate;
        }
        index = index.saturating_add(1);
        if index > 10_000 {
            return format!("Copy of {name} ({})", profiles.len());
        }
    }
}

fn unique_suffix(library: &ProfileLibrary, kind: ProfileKind, name: &str) -> String {
    let mut index = 2u32;
    loop {
        let candidate = format!("{name} ({index})");
        if library.get(kind, &candidate).is_none() {
            return candidate;
        }
        index = index.saturating_add(1);
        if index > 10_000 {
            return format!("{name} ({})", library.profiles.len());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hardware(nozzle: f64, filament: f64, high_flow: bool) -> HardwareSignature {
        HardwareSignature {
            nozzle_diameter: Some(nozzle),
            filament_diameter: Some(filament),
            hotend_type: "standard".to_string(),
            nozzle_material: "brass".to_string(),
            high_flow,
        }
    }

    #[test]
    fn preset_groups_hide_a_different_diameter_and_list_other_differences() {
        let equipped = hardware(0.4, 1.75, false);
        assert_eq!(match_preset(&equipped, &equipped), MatchClass::Exact);
        let mut other = equipped.clone();
        other.nozzle_material = "steel".to_string();
        other.high_flow = true;
        let class = match_preset(&equipped, &other);
        let diffs = match class {
            MatchClass::Other { diffs } => diffs,
            _ => Vec::new(),
        };
        assert!(diffs.contains(&"nozzle material".to_string()));
        assert!(diffs.contains(&"high-flow".to_string()));
        let mut hidden = equipped.clone();
        hidden.nozzle_diameter = Some(0.6);
        assert_eq!(match_preset(&equipped, &hidden), MatchClass::Hidden);
        hidden.nozzle_diameter = Some(0.4);
        hidden.filament_diameter = Some(2.85);
        assert_eq!(match_preset(&equipped, &hidden), MatchClass::Hidden);
        let presets = vec![("ready".to_string(), equipped.clone()), ("steel".to_string(), other.clone()), ("wide".to_string(), hidden.clone())];
        let (exact, other_group) = visible_matches(&equipped, &presets);
        assert_eq!(exact, vec!["ready".to_string()]);
        assert_eq!(other_group.len(), 1);
        assert_eq!(other_group[0].0, "steel");
        assert!(review_state(&MatchClass::Other { diffs: other_group[0].1.clone() }).0);
        assert!(!review_state(&MatchClass::Exact).0);
    }

    #[test]
    fn duplicate_leaves_the_original_untouched() {
        let mut library = ProfileLibrary::new();
        library.save(ProfileKind::ToolPreset, "Bits", Map::new()).unwrap_or_default();
        if let Some(profile) = library.get_mut(ProfileKind::ToolPreset, "Bits") {
            profile.revision = 4;
        }
        let copy = library.duplicate(ProfileKind::ToolPreset, "Bits").unwrap_or_default();
        assert_eq!(copy, "Copy of Bits");
        assert_eq!(library.get(ProfileKind::ToolPreset, "Bits").map(|profile| profile.revision), Some(4));
        assert!(library.get(ProfileKind::ToolPreset, "Copy of Bits").is_some());
        let again = library.duplicate(ProfileKind::ToolPreset, "Bits").unwrap_or_default();
        assert_eq!(again, "Copy of Bits (2)");
    }

    #[test]
    fn import_validates_and_a_name_clash_asks_before_replace_or_keep_both() {
        let mut library = ProfileLibrary::new();
        let err = library.import_json("not json", ClashChoice::Ask);
        assert!(err.is_err());
        let err = library.import_json(r#"{"name":"","kind":"post","body":{}}"#, ClashChoice::Ask);
        assert!(err.unwrap_err().contains("name"));
        let err = library.import_json(r#"{"name":"A","kind":"unknown","body":{}}"#, ClashChoice::Ask);
        assert!(err.is_err());
        let stored = library
            .import_json(r#"{"name":"A","kind":"post","body":{"note":"one"}}"#, ClashChoice::Ask)
            .unwrap_or(ImportOutcome::Clash { name: String::new() });
        assert_eq!(stored, ImportOutcome::Stored { name: "A".to_string() });
        let clash = library
            .import_json(r#"{"name":"A","kind":"post","body":{"note":"two"}}"#, ClashChoice::Ask)
            .unwrap_or(ImportOutcome::Stored { name: String::new() });
        assert_eq!(clash, ImportOutcome::Clash { name: "A".to_string() });
        assert_eq!(library.get(ProfileKind::Post, "A").and_then(|profile| profile.body.get("note")).and_then(Value::as_str), Some("one"));
        library
            .import_json(r#"{"name":"A","kind":"post","body":{"note":"two"}}"#, ClashChoice::KeepBoth)
            .unwrap_or(ImportOutcome::Clash { name: String::new() });
        assert!(library.get(ProfileKind::Post, "A (2)").is_some());
        library
            .import_json(r#"{"name":"A","kind":"post","body":{"note":"replaced"}}"#, ClashChoice::Replace)
            .unwrap_or(ImportOutcome::Clash { name: String::new() });
        assert_eq!(library.get(ProfileKind::Post, "A").and_then(|profile| profile.body.get("note")).and_then(Value::as_str), Some("replaced"));
    }

    #[test]
    fn applying_a_preset_marks_the_copy_out_of_date_when_the_source_changes() {
        let mut library = ProfileLibrary::new();
        library.ensure_default_tool_table();
        let source = library.get(ProfileKind::ToolPreset, DEFAULT_TOOL_TABLE).cloned().unwrap_or(Profile {
            name: String::new(),
            kind: ProfileKind::ToolPreset,
            body: Map::new(),
            revision: 0,
        });
        assert_eq!(source.name, DEFAULT_TOOL_TABLE);
        let mut copy = AppliedCopy::from_profile(&source);
        assert!(!copy.out_of_date);
        library.save(ProfileKind::ToolPreset, DEFAULT_TOOL_TABLE, Map::new()).unwrap_or_default();
        let source = library.get(ProfileKind::ToolPreset, DEFAULT_TOOL_TABLE).cloned().unwrap_or(Profile {
            name: String::new(),
            kind: ProfileKind::ToolPreset,
            body: Map::new(),
            revision: 0,
        });
        copy.refresh_flag(&source);
        assert!(copy.out_of_date);
        assert_eq!(copy.body, Map::new());
    }
}
