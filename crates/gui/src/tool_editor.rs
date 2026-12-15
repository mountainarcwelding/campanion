//! Mechanical tool fields. Process values such as feeds and temperatures are not stored here.

use crate::machine_model::HeadSet;

/// Tool type shown in the editor. The list is filtered by the checked heads and the carriage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ToolKind {
    /// Spindle cutter. Diameter is stored; radius is derived.
    Spindle,
    /// Turning insert.
    Turning,
    /// Waterjet mixing tube.
    Waterjet,
    /// Extruder nozzle.
    Hotend,
    /// Resin vat.
    Resin,
    /// Laser head optics and nozzle.
    Laser,
    /// Plasma consumable.
    Plasma,
    /// Wire EDM guide and wire.
    WireEdm,
}

impl ToolKind {
    /// Dropdown label.
    pub const fn label(self) -> &'static str {
        match self {
            ToolKind::Spindle => "Spindle tool",
            ToolKind::Turning => "Turning insert",
            ToolKind::Waterjet => "Waterjet",
            ToolKind::Hotend => "Hotend",
            ToolKind::Resin => "Resin vat",
            ToolKind::Laser => "Laser",
            ToolKind::Plasma => "Plasma",
            ToolKind::WireEdm => "Wire EDM",
        }
    }

    /// Head that must be checked for this type to appear.
    pub const fn head(self) -> fn(&HeadSet) -> bool {
        match self {
            ToolKind::Spindle => |heads| heads.spindle,
            ToolKind::Turning => |heads| heads.turning,
            ToolKind::Waterjet => |heads| heads.waterjet,
            ToolKind::Hotend => |heads| heads.hotend,
            ToolKind::Resin => |heads| heads.resin,
            ToolKind::Laser => |heads| heads.laser,
            ToolKind::Plasma => |heads| heads.plasma,
            ToolKind::WireEdm => |heads| heads.wire_edm,
        }
    }

    /// Every type, in dropdown order.
    pub const fn all() -> [ToolKind; 8] {
        [
            ToolKind::Spindle,
            ToolKind::Turning,
            ToolKind::Waterjet,
            ToolKind::Hotend,
            ToolKind::Resin,
            ToolKind::Laser,
            ToolKind::Plasma,
            ToolKind::WireEdm,
        ]
    }
}

/// Kinds the machine and this carriage both allow.
///
/// `carriage` empty means the carriage does not narrow the machine list.
pub fn allowed_kinds(machine: HeadSet, carriage: HeadSet) -> Vec<ToolKind> {
    let heads = if carriage.is_empty() { machine } else { machine.intersect(carriage) };
    ToolKind::all().into_iter().filter(|kind| (kind.head())(&heads)).collect()
}

/// Spindle geometry. Every measurement starts blank. Radius is not stored.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SpindleFields {
    /// Cutting diameter, millimetres.
    pub cutting_diameter: Option<f64>,
    /// Corner radius, millimetres.
    pub corner_radius: Option<f64>,
    /// Shoulder length, millimetres.
    pub shoulder_length: Option<f64>,
    /// Tip length, millimetres.
    pub tip_length: Option<f64>,
    /// Taper half-angle, degrees. This is half the included angle.
    pub taper_half_angle_deg: Option<f64>,
    /// Thread-mill profile angle, degrees.
    pub thread_profile_angle_deg: Option<f64>,
    /// Thread-mill tooth count.
    pub thread_teeth: Option<u32>,
    /// Holder gauge length, millimetres.
    pub holder_gauge_length: Option<f64>,
    /// Holder dimensions text.
    pub holder_dimensions: String,
    /// The tool is driven in a lathe turret.
    pub live_tool: bool,
    /// Probe type text, when this spindle tool is a probe.
    pub probe_type: String,
    /// Supplier link text.
    pub supplier_link: String,
    /// Pocket number, separate from the table row number.
    pub pocket_number: Option<u32>,
}

impl SpindleFields {
    /// Cutting radius derived from [`Self::cutting_diameter`]. None when the diameter is blank.
    pub fn cutting_radius(&self) -> Option<f64> {
        self.cutting_diameter.map(|diameter| diameter * 0.5)
    }
}

/// Turning geometry. ISO autofill writes only the fields the code encodes.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct TurningFields {
    /// ISO insert code the user typed.
    pub iso_code: String,
    /// Shape letter from the code.
    pub shape: String,
    /// Clearance angle, degrees, from the code letter.
    pub clearance_angle_deg: Option<f64>,
    /// Size code from the designation. Not converted to a cutting recommendation.
    pub size_code: String,
    /// Thickness code from the designation.
    pub thickness_code: String,
    /// Corner radius, millimetres, from the last two digits of a full code.
    pub corner_radius_mm: Option<f64>,
    /// Thread tip shape text.
    pub thread_tip_shape: String,
    /// Thread tip size text.
    pub thread_tip_size: String,
    /// The insert cuts an internal thread.
    pub internal_thread: bool,
    /// Compensation point text.
    pub compensation_point: String,
}

/// Waterjet mixing tube.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct WaterjetFields {
    /// Mixing-tube diameter, millimetres.
    pub mixing_tube_diameter: Option<f64>,
}

/// Hotend nozzle. No temperature is stored here.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct HotendFields {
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
    /// Nozzle volume text.
    pub nozzle_volume: String,
    /// Reachable area text for this extruder.
    pub reachable_area: String,
}

/// Resin vat placement.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ResinFields {
    /// Build-area offset text.
    pub build_area_offset: String,
    /// Mirror or flip text.
    pub mirror_flip: String,
}

/// Laser optics. No power is stored here.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct LaserFields {
    /// Focal length, millimetres.
    pub focal_length: Option<f64>,
    /// Lens description.
    pub lens: String,
    /// Nozzle type text.
    pub nozzle_type: String,
}

/// Plasma consumable. No amperage is stored here.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PlasmaFields {
    /// Consumable or nozzle type text.
    pub consumable_type: String,
    /// Orifice diameter, millimetres.
    pub orifice_diameter: Option<f64>,
}

/// Wire EDM guide. No feed is stored here.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct WireFields {
    /// Wire diameter, millimetres.
    pub wire_diameter: Option<f64>,
    /// Guide type text.
    pub guide_type: String,
}

/// Mechanical fields for one type.
#[derive(Debug, Clone, PartialEq)]
pub enum ToolBody {
    /// Spindle tool.
    Spindle(SpindleFields),
    /// Turning insert.
    Turning(TurningFields),
    /// Waterjet.
    Waterjet(WaterjetFields),
    /// Hotend.
    Hotend(HotendFields),
    /// Resin vat.
    Resin(ResinFields),
    /// Laser.
    Laser(LaserFields),
    /// Plasma.
    Plasma(PlasmaFields),
    /// Wire EDM.
    WireEdm(WireFields),
}

impl ToolBody {
    /// Blank fields for `kind`.
    pub fn blank(kind: ToolKind) -> Self {
        match kind {
            ToolKind::Spindle => ToolBody::Spindle(SpindleFields::default()),
            ToolKind::Turning => ToolBody::Turning(TurningFields::default()),
            ToolKind::Waterjet => ToolBody::Waterjet(WaterjetFields::default()),
            ToolKind::Hotend => ToolBody::Hotend(HotendFields::default()),
            ToolKind::Resin => ToolBody::Resin(ResinFields::default()),
            ToolKind::Laser => ToolBody::Laser(LaserFields::default()),
            ToolKind::Plasma => ToolBody::Plasma(PlasmaFields::default()),
            ToolKind::WireEdm => ToolBody::WireEdm(WireFields::default()),
        }
    }

    /// Type of these fields.
    pub fn kind(&self) -> ToolKind {
        match self {
            ToolBody::Spindle(_) => ToolKind::Spindle,
            ToolBody::Turning(_) => ToolKind::Turning,
            ToolBody::Waterjet(_) => ToolKind::Waterjet,
            ToolBody::Hotend(_) => ToolKind::Hotend,
            ToolBody::Resin(_) => ToolKind::Resin,
            ToolBody::Laser(_) => ToolKind::Laser,
            ToolBody::Plasma(_) => ToolKind::Plasma,
            ToolBody::WireEdm(_) => ToolKind::WireEdm,
        }
    }
}

/// A previous type kept after a confirmed type change. Values stay here and are not erased.
#[derive(Debug, Clone, PartialEq)]
pub struct HiddenFields {
    /// The type these fields belonged to.
    pub kind: ToolKind,
    /// The fields.
    pub body: ToolBody,
}

/// Name plus the active mechanical fields.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ToolEditor {
    /// Tool name. Blank until typed.
    pub name: String,
    /// Active type. None until the user picks one.
    pub kind: Option<ToolKind>,
    /// Fields for `kind`.
    pub body: Option<ToolBody>,
    /// Fields hidden by a later type change.
    pub hidden: Vec<HiddenFields>,
}

impl ToolEditor {
    /// Switch type. The first pick needs no confirmation. A later change hides the old fields only when `confirmed` is true.
    pub fn set_kind(&mut self, kind: ToolKind, confirmed: bool) -> Result<(), &'static str> {
        if self.kind == Some(kind) {
            return Ok(());
        }
        if self.body.is_some() && !confirmed {
            return Err("confirm the type change; the current fields will be hidden, not erased");
        }
        if let (Some(old_kind), Some(old_body)) = (self.kind, self.body.take()) {
            self.hidden.push(HiddenFields { kind: old_kind, body: old_body });
        }
        self.kind = Some(kind);
        self.body = Some(ToolBody::blank(kind));
        Ok(())
    }
}

/// Fields an ISO insert code determines. Unknown letters stay blank.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct IsoFill {
    /// Shape letter.
    pub shape: String,
    /// Clearance angle, degrees.
    pub clearance_angle_deg: Option<f64>,
    /// Two-character size code.
    pub size_code: String,
    /// Two-character thickness code.
    pub thickness_code: String,
    /// Corner radius in millimetres when the last two characters are digits.
    pub corner_radius_mm: Option<f64>,
}

/// Fill turning fields from an ISO insert designation. Incomplete codes fill only the positions present.
pub fn autofill_iso(code: &str) -> IsoFill {
    let chars: Vec<char> = code.trim().to_ascii_uppercase().chars().collect();
    let mut fill = IsoFill::default();
    if let Some(shape) = chars.first().copied()
        && "CDRSTVW".contains(shape)
    {
        fill.shape = shape.to_string();
    }
    if let Some(letter) = chars.get(1).copied() {
        fill.clearance_angle_deg = clearance_angle(letter);
    }
    if chars.len() >= 6 {
        fill.size_code = chars[4..6].iter().collect();
    }
    if chars.len() >= 8 {
        fill.thickness_code = chars[6..8].iter().collect();
    }
    if chars.len() >= 10 {
        let radius: String = chars[8..10].iter().collect();
        if let Ok(value) = radius.parse::<f64>() {
            fill.corner_radius_mm = Some(value / 10.0);
        }
    }
    fill
}

/// Write [`autofill_iso`] into a turning body. Fields the code does not determine are left as they are.
pub fn apply_iso(fields: &mut TurningFields) {
    let fill = autofill_iso(&fields.iso_code);
    if !fill.shape.is_empty() {
        fields.shape = fill.shape;
    }
    if fill.clearance_angle_deg.is_some() {
        fields.clearance_angle_deg = fill.clearance_angle_deg;
    }
    if !fill.size_code.is_empty() {
        fields.size_code = fill.size_code;
    }
    if !fill.thickness_code.is_empty() {
        fields.thickness_code = fill.thickness_code;
    }
    if fill.corner_radius_mm.is_some() {
        fields.corner_radius_mm = fill.corner_radius_mm;
    }
}

fn clearance_angle(letter: char) -> Option<f64> {
    match letter {
        'A' => Some(3.0),
        'B' => Some(5.0),
        'C' => Some(7.0),
        'D' => Some(15.0),
        'E' => Some(20.0),
        'F' => Some(25.0),
        'G' => Some(30.0),
        'N' => Some(0.0),
        'P' => Some(11.0),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kinds_follow_checked_heads_and_the_carriage() {
        let machine = HeadSet { spindle: true, hotend: true, ..HeadSet::default() };
        let kinds = allowed_kinds(machine, HeadSet::default());
        assert_eq!(kinds, vec![ToolKind::Spindle, ToolKind::Hotend]);
        let carriage = HeadSet { hotend: true, ..HeadSet::default() };
        assert_eq!(allowed_kinds(machine, carriage), vec![ToolKind::Hotend]);
    }

    #[test]
    fn changing_type_hides_fields_instead_of_erasing_them() {
        let mut editor = ToolEditor::default();
        assert!(editor.set_kind(ToolKind::Spindle, false).is_ok());
        if let Some(ToolBody::Spindle(fields)) = editor.body.as_mut() {
            fields.cutting_diameter = Some(6.0);
        }
        assert!(editor.set_kind(ToolKind::Laser, false).is_err());
        assert_eq!(editor.kind, Some(ToolKind::Spindle));
        assert!(editor.set_kind(ToolKind::Laser, true).is_ok());
        assert_eq!(editor.kind, Some(ToolKind::Laser));
        assert!(matches!(editor.body, Some(ToolBody::Laser(_))));
        let hidden_diameter = editor.hidden.first().and_then(|item| match &item.body {
            ToolBody::Spindle(fields) => fields.cutting_diameter,
            _ => None,
        });
        assert_eq!(hidden_diameter, Some(6.0));
        assert_eq!(
            editor.body.as_ref().and_then(|body| match body {
                ToolBody::Spindle(fields) => fields.cutting_diameter,
                _ => None,
            }),
            None
        );
    }

    #[test]
    fn cutting_radius_is_half_the_stored_diameter() {
        let fields = SpindleFields { cutting_diameter: Some(10.0), ..SpindleFields::default() };
        assert_eq!(fields.cutting_radius(), Some(5.0));
        assert_eq!(SpindleFields::default().cutting_radius(), None);
    }

    #[test]
    fn iso_code_fills_only_the_fields_it_encodes() {
        let mut fields = TurningFields { iso_code: "CNMG120408".to_string(), thread_tip_shape: "keep".to_string(), ..TurningFields::default() };
        apply_iso(&mut fields);
        assert_eq!(fields.shape, "C");
        assert_eq!(fields.clearance_angle_deg, Some(0.0));
        assert_eq!(fields.size_code, "12");
        assert_eq!(fields.thickness_code, "04");
        assert_eq!(fields.corner_radius_mm, Some(0.8));
        assert_eq!(fields.thread_tip_shape, "keep");
        let partial = autofill_iso("VB");
        assert_eq!(partial.shape, "V");
        assert_eq!(partial.clearance_angle_deg, Some(5.0));
        assert!(partial.size_code.is_empty());
    }
}
