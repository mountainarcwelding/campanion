//! Material tab state. Process values live here, not on the tool, and they start blank.

use crate::machine_model::{HeadSet, MachineModel};
use crate::tool_editor::ToolKind;

/// Shown where mill and turn thickness will be read from job setup later.
pub const MILL_TURN_THICKNESS_TODO: &str = "TODO: mill and turn thickness comes from job setup, not from this tab.";

/// A material name and a color. Both start blank.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct SlotMaterial {
    /// Material name.
    pub material: String,
    /// Color name or text.
    pub color: String,
}

/// Process settings for one tool, one material, and one thickness when the cutter uses thickness.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ProcessSetting {
    /// Tool number this row belongs to.
    pub tool_number: u32,
    /// Material name.
    pub material: String,
    /// Thickness, millimetres, for cutters that ask for it. Blank until typed.
    pub thickness: Option<f64>,
    /// Temperature. Blank until typed.
    pub temperature: Option<f64>,
    /// Kerf, millimetres. Blank until typed.
    pub kerf: Option<f64>,
    /// Amperage. Blank until typed.
    pub amperage: Option<f64>,
    /// Pressure. Blank until typed.
    pub pressure: Option<f64>,
    /// Feed. Blank until typed.
    pub feed: Option<f64>,
    /// Exposure. Blank until typed.
    pub exposure: Option<f64>,
    /// Laser power used against the head limit. Blank until typed.
    pub laser_power: Option<f64>,
}

/// Materials for the job. Primary material is only meaningful for a subtractive head.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MaterialJob {
    /// Primary material type. Blank until typed.
    pub primary_type: String,
    /// Thickness for laser, plasma, waterjet and wire EDM. Blank until typed.
    pub thickness: Option<f64>,
    /// One entry per printing nozzle.
    pub nozzles: Vec<SlotMaterial>,
    /// One entry per material-switching slot.
    pub switch_slots: Vec<SlotMaterial>,
    /// One entry per resin vat.
    pub vats: Vec<SlotMaterial>,
    /// Process rows.
    pub process: Vec<ProcessSetting>,
}

/// Names of process fields that are required for `kind` and still blank.
pub fn missing_process_fields(kind: ToolKind, setting: &ProcessSetting) -> Vec<&'static str> {
    let mut missing = Vec::new();
    match kind {
        ToolKind::Spindle | ToolKind::Turning | ToolKind::WireEdm => {
            if setting.feed.is_none() {
                missing.push("feed");
            }
        }
        ToolKind::Laser => {
            if setting.kerf.is_none() {
                missing.push("kerf");
            }
            if setting.feed.is_none() {
                missing.push("feed");
            }
            if setting.laser_power.is_none() {
                missing.push("laser power");
            }
        }
        ToolKind::Plasma => {
            if setting.amperage.is_none() {
                missing.push("amperage");
            }
            if setting.kerf.is_none() {
                missing.push("kerf");
            }
            if setting.feed.is_none() {
                missing.push("feed");
            }
        }
        ToolKind::Waterjet => {
            if setting.pressure.is_none() {
                missing.push("pressure");
            }
            if setting.kerf.is_none() {
                missing.push("kerf");
            }
            if setting.feed.is_none() {
                missing.push("feed");
            }
        }
        ToolKind::Hotend => {
            if setting.temperature.is_none() {
                missing.push("temperature");
            }
            if setting.feed.is_none() {
                missing.push("feed");
            }
        }
        ToolKind::Resin => {
            if setting.exposure.is_none() {
                missing.push("exposure");
            }
        }
    }
    missing
}

/// True when the material tab should show the primary material type.
pub fn show_primary_material(heads: HeadSet) -> bool {
    heads.subtractive()
}

/// True when the material tab should ask for thickness.
pub fn show_thickness(heads: HeadSet) -> bool {
    heads.thickness_on_material()
}

/// Refusals from blank materials and process values. Mill and turn thickness is not required here.
pub fn material_refusals(model: &MachineModel, job: &MaterialJob, tools: &[(u32, Option<ToolKind>)]) -> Vec<String> {
    let mut reasons = Vec::new();
    if show_primary_material(model.heads) && job.primary_type.trim().is_empty() {
        reasons.push("primary material is blank".to_string());
    }
    if show_thickness(model.heads) && job.thickness.is_none() {
        reasons.push("thickness is blank".to_string());
    }
    if model.heads.hotend {
        for (index, slot) in job.nozzles.iter().enumerate() {
            if slot.material.trim().is_empty() {
                reasons.push(format!("nozzle {} material is blank", index + 1));
            }
        }
    }
    if model.material_system.enabled {
        for (index, slot) in job.switch_slots.iter().enumerate() {
            if slot.material.trim().is_empty() {
                reasons.push(format!("slot {} material is blank", index + 1));
            }
        }
    }
    if model.heads.resin {
        for (index, slot) in job.vats.iter().enumerate() {
            if slot.material.trim().is_empty() {
                reasons.push(format!("vat {} material is blank", index + 1));
            }
        }
    }
    for (number, kind) in tools {
        let Some(kind) = kind else {
            continue;
        };
        let setting = job.process.iter().find(|row| row.tool_number == *number);
        match setting {
            None => reasons.push(format!("tool {number} has no process settings")),
            Some(setting) => {
                for field in missing_process_fields(*kind, setting) {
                    reasons.push(format!("tool {number} {field} is blank"));
                }
            }
        }
    }
    reasons
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn missing_process_values_refuse_and_mill_thickness_is_not_required_here() {
        let mut model = MachineModel::default();
        model.heads.spindle = true;
        model.heads.laser = true;
        let job = MaterialJob { process: vec![ProcessSetting { tool_number: 1, ..ProcessSetting::default() }], ..MaterialJob::default() };
        assert!(show_primary_material(model.heads));
        assert!(show_thickness(model.heads));
        let reasons = material_refusals(&model, &job, &[(1, Some(ToolKind::Laser))]);
        assert!(reasons.iter().any(|reason| reason.contains("primary material")));
        assert!(reasons.iter().any(|reason| reason.contains("thickness")));
        assert!(reasons.iter().any(|reason| reason.contains("kerf")));
        let mut mill = MachineModel::default();
        mill.heads.spindle = true;
        assert!(!show_thickness(mill.heads));
        let mill_job = MaterialJob {
            primary_type: "plate".to_string(),
            process: vec![ProcessSetting { tool_number: 1, ..ProcessSetting::default() }],
            ..MaterialJob::default()
        };
        let reasons = material_refusals(&mill, &mill_job, &[(1, Some(ToolKind::Spindle))]);
        assert!(reasons.iter().all(|reason| !reason.contains("thickness")));
        assert!(reasons.iter().any(|reason| reason.contains("feed")));
    }
}
