//! Per-extrusion-type process values.
//!
//! Each feature type has the same card: layer height, flow, speed, line width, fan and
//! retraction. Every field starts blank. A blank is never turned into 0 or any other number.
//! Nothing on one card is copied onto another unless the job asks, with `copy_from` or a
//! user-saved preset file. This crate ships no preset and no process number.
//!
//! `infill_wall_overlap_mm` is millimetres of extra overlap of infill into the inner wall.
//! It is required when a printing wall's line width differs from the infill line width.
//!
//! Bridge and overhang expose `layer_height_mm` because every card has the same fields. The
//! value must equal the host layer height (the finest layer height of the other printing
//! types). A different height is refused. Those two types are printed on the host layer; they
//! do not combine layers. Their flow, speed, fan and line width stay independent.
//!
//! Layer heights must be an integer multiple of the finest layer height in the job, within
//! [`LAYER_HEIGHT_TOLERANCE_MM`]. A height above that finest height combines layers. Combining
//! is refused when the machine profile's nozzle max layer height is blank, and when the height
//! is above that max. Only infill combining is emitted: infill is printed every N fine layers
//! at N times the height. Combining any other type (other than the first layer, which is
//! already its own layer) is validated and then refused before G-code, so a taller wall, skin
//! or support is not written as a fine-layer bead.

use crate::error::{Result, invalid};
use crate::plan::PathKind;
use crate::program::BridgeParams;
use crate::settings::{MAX_SKIN_LAYERS, Widths};

/// Absolute tolerance on layer-height multiples and on thickness / layer-height, millimetres.
pub const LAYER_HEIGHT_TOLERANCE_MM: f64 = 1e-4;

/// One extrusion type. New types are added here and to [`ExtrusionType::ALL`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ExtrusionType {
    /// Outermost wall.
    OuterWall,
    /// Inner walls.
    InnerWall,
    /// Sparse infill.
    Infill,
    /// Top skin.
    Top,
    /// Bottom skin.
    Bottom,
    /// Bridge and internal bridge.
    Bridge,
    /// A wall segment that is not fully supported by the layer below.
    Overhang,
    /// Support lines.
    Support,
    /// Dense support layers right under the part.
    SupportInterface,
    /// The part's own extrusions on layer 0. Skirt and brim are [`Self::SkirtBrim`].
    FirstLayer,
    /// Gap fill between walls.
    GapFill,
    /// Solid infill that is neither top nor bottom skin.
    InternalSolidInfill,
    /// Skirt and brim.
    SkirtBrim,
}

/// How many extrusion types there are. Matches [`ExtrusionType::ALL`].
pub const TYPE_COUNT: usize = ExtrusionType::ALL.len();

impl ExtrusionType {
    /// Every type, in job-file order.
    pub const ALL: [ExtrusionType; 13] = [
        Self::OuterWall,
        Self::InnerWall,
        Self::Infill,
        Self::Top,
        Self::Bottom,
        Self::Bridge,
        Self::Overhang,
        Self::Support,
        Self::SupportInterface,
        Self::FirstLayer,
        Self::GapFill,
        Self::InternalSolidInfill,
        Self::SkirtBrim,
    ];

    /// Job-file key.
    pub fn key(self) -> &'static str {
        match self {
            Self::OuterWall => "outer_wall",
            Self::InnerWall => "inner_wall",
            Self::Infill => "infill",
            Self::Top => "top",
            Self::Bottom => "bottom",
            Self::Bridge => "bridge",
            Self::Overhang => "overhang",
            Self::Support => "support",
            Self::SupportInterface => "support_interface",
            Self::FirstLayer => "first_layer",
            Self::GapFill => "gap_fill",
            Self::InternalSolidInfill => "internal_solid_infill",
            Self::SkirtBrim => "skirt_brim",
        }
    }

    /// Parse a job-file key.
    pub fn from_key(key: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|t| t.key() == key)
    }

    /// Index into [`ExtrusionType::ALL`].
    pub fn index(self) -> usize {
        match self {
            Self::OuterWall => 0,
            Self::InnerWall => 1,
            Self::Infill => 2,
            Self::Top => 3,
            Self::Bottom => 4,
            Self::Bridge => 5,
            Self::Overhang => 6,
            Self::Support => 7,
            Self::SupportInterface => 8,
            Self::FirstLayer => 9,
            Self::GapFill => 10,
            Self::InternalSolidInfill => 11,
            Self::SkirtBrim => 12,
        }
    }

    /// Bridge and overhang are printed on the host layer. Their layer height cannot differ.
    pub fn locks_to_host(self) -> bool {
        matches!(self, Self::Bridge | Self::Overhang)
    }

    /// Taller than the finest layer, and the slicer emits that taller bead.
    ///
    /// The first layer is already one layer of its own height. Skirt and brim are one pass on
    /// that same layer, at their own bead height. Infill is printed every N fine layers at N
    /// times the height. Other types are not emitted that way.
    pub fn combining_is_emitted(self) -> bool {
        matches!(self, Self::Infill | Self::FirstLayer | Self::SkirtBrim)
    }
}

/// Retraction for one type. Both fields start blank.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Retraction {
    /// Filament millimetres. Zero, when the user sets it, turns retraction off for this type.
    pub length_mm: Option<f64>,
    /// Millimetres of filament per second.
    pub speed_mm_s: Option<f64>,
}

impl Retraction {
    /// Both fields blank.
    pub const fn blank() -> Self {
        Self { length_mm: None, speed_mm_s: None }
    }
}

/// The settings card shared by every extrusion type. Every field starts blank.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TypeCard {
    /// Bead height, millimetres.
    pub layer_height_mm: Option<f64>,
    /// Extrusion multiplier, percent of the nominal bead. 100 is the nominal bead. The filament
    /// file's `flow_multiplier` still scales the result.
    pub flow_percent: Option<f64>,
    /// Print speed, millimetres per second.
    pub speed_mm_s: Option<f64>,
    /// Extrusion width, millimetres.
    pub line_width_mm: Option<f64>,
    /// Part-cooling fan, percent of full speed.
    pub fan_percent: Option<f64>,
    /// Retraction used when a path of this type finishes and the next travel is long enough.
    pub retraction: Retraction,
}

impl TypeCard {
    /// A card with nothing set.
    pub const fn blank() -> Self {
        Self { layer_height_mm: None, flow_percent: None, speed_mm_s: None, line_width_mm: None, fan_percent: None, retraction: Retraction::blank() }
    }

    /// Copy every field from `source`.
    pub fn copy_from(source: &TypeCard) -> Self {
        *source
    }

    /// Fields set on `over` replace the same fields. A blank on `over` leaves the current value.
    pub fn overlay(self, over: &TypeCard) -> Self {
        Self {
            layer_height_mm: over.layer_height_mm.or(self.layer_height_mm),
            flow_percent: over.flow_percent.or(self.flow_percent),
            speed_mm_s: over.speed_mm_s.or(self.speed_mm_s),
            line_width_mm: over.line_width_mm.or(self.line_width_mm),
            fan_percent: over.fan_percent.or(self.fan_percent),
            retraction: Retraction {
                length_mm: over.retraction.length_mm.or(self.retraction.length_mm),
                speed_mm_s: over.retraction.speed_mm_s.or(self.retraction.speed_mm_s),
            },
        }
    }

    fn require(&self, key: &str, bad: &mut Vec<String>) -> Option<TypeMotion> {
        let mut missing = false;
        let mut need = |v: Option<f64>, field: &str| -> Option<f64> {
            if v.is_none() {
                bad.push(format!("{key}.{field} is blank; a blank value is not used as 0 or any other number"));
                missing = true;
            }
            v
        };
        let layer_height_mm = need(self.layer_height_mm, "layer_height_mm");
        let flow_percent = need(self.flow_percent, "flow_percent");
        let speed_mm_s = need(self.speed_mm_s, "speed_mm_s");
        let line_width_mm = need(self.line_width_mm, "line_width_mm");
        let fan_percent = need(self.fan_percent, "fan_percent");
        let retract_length_mm = need(self.retraction.length_mm, "retraction.length_mm");
        let retract_speed_mm_s = need(self.retraction.speed_mm_s, "retraction.speed_mm_s");
        if missing {
            return None;
        }
        match (layer_height_mm, flow_percent, speed_mm_s, line_width_mm, fan_percent, retract_length_mm, retract_speed_mm_s) {
            (
                Some(layer_height_mm),
                Some(flow_percent),
                Some(speed_mm_s),
                Some(line_width_mm),
                Some(fan_percent),
                Some(retract_length_mm),
                Some(retract_speed_mm_s),
            ) => Some(TypeMotion {
                layer_height_mm,
                flow_ratio: flow_percent / 100.0,
                speed_mm_s,
                line_width_mm,
                fan: fan_percent / 100.0,
                retract_length_mm,
                retract_speed_mm_s,
            }),
            _ => None,
        }
    }
}

/// Which types this job will print. A type that is false is not required to be filled in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TypeUsage {
    /// One flag per [`ExtrusionType::ALL`] entry.
    pub prints: [bool; TYPE_COUNT],
}

impl TypeUsage {
    /// No type prints.
    pub const fn none() -> Self {
        Self { prints: [false; TYPE_COUNT] }
    }

    /// Whether `kind` prints.
    pub fn prints(self, kind: ExtrusionType) -> bool {
        self.prints[kind.index()]
    }

    /// Mark `kind` as printing.
    pub fn set(&mut self, kind: ExtrusionType, prints: bool) {
        self.prints[kind.index()] = prints;
    }
}

/// Predict which cards a job needs before the mesh is sliced.
///
/// A bridge card is required when bridges are enabled, a support card when supports are enabled,
/// and an overhang card when the job includes that card. The slice may still print none of them
/// if the geometry does not need them; the values have to be present before any path is emitted.
pub fn usage_for_job(
    perimeters: u32,
    infill: bool,
    top: bool,
    bottom: bool,
    bridge: bool,
    support: bool,
    overhang: bool,
    gap_fill: bool,
    internal_solid: bool,
    support_interface: bool,
    skirt_brim: bool,
) -> TypeUsage {
    let mut u = TypeUsage::none();
    u.set(ExtrusionType::OuterWall, perimeters >= 1);
    u.set(ExtrusionType::InnerWall, perimeters >= 2);
    u.set(ExtrusionType::Infill, infill);
    u.set(ExtrusionType::Top, top);
    u.set(ExtrusionType::Bottom, bottom);
    u.set(ExtrusionType::Bridge, bridge);
    u.set(ExtrusionType::Overhang, overhang);
    u.set(ExtrusionType::Support, support);
    u.set(ExtrusionType::SupportInterface, support_interface);
    u.set(ExtrusionType::FirstLayer, true);
    u.set(ExtrusionType::GapFill, gap_fill);
    u.set(ExtrusionType::InternalSolidInfill, internal_solid);
    u.set(ExtrusionType::SkirtBrim, skirt_brim);
    u
}

/// Every card, plus the thickness and overlap values that are not per type.
#[derive(Clone, Debug, PartialEq)]
pub struct ExtrusionTypeSet {
    cards: [TypeCard; TYPE_COUNT],
    /// Top skin thickness, millimetres. Layer count is this divided by the top card's layer height.
    pub top_thickness_mm: Option<f64>,
    /// Bottom skin thickness, millimetres.
    pub bottom_thickness_mm: Option<f64>,
    /// Extra infill overlap into the wall, millimetres. Blank when the widths match.
    pub infill_wall_overlap_mm: Option<f64>,
}

impl ExtrusionTypeSet {
    /// Every card blank, thicknesses and overlap blank.
    pub fn blank() -> Self {
        Self { cards: [TypeCard::blank(); TYPE_COUNT], top_thickness_mm: None, bottom_thickness_mm: None, infill_wall_overlap_mm: None }
    }

    /// The card for `kind`.
    pub fn card(&self, kind: ExtrusionType) -> &TypeCard {
        &self.cards[kind.index()]
    }

    /// The card for `kind`, to fill in.
    pub fn card_mut(&mut self, kind: ExtrusionType) -> &mut TypeCard {
        &mut self.cards[kind.index()]
    }
}

/// Where a card's values are copied from. Explicit fields on the card are applied after the copy.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CardSource {
    /// No copy. Explicit fields stand on their own (and on top of a legacy migration, when one ran).
    Own,
    /// Copy every field from another type in this job, then apply explicit fields.
    Type(ExtrusionType),
    /// Copy every field from a user-saved preset, then apply explicit fields.
    Preset(TypeCard),
}

/// Resolve `copy_from` links. A cycle is refused. A preset replaces that card; it is not merged
/// with a migration of the same card.
pub fn resolve_copies(base: &ExtrusionTypeSet, explicit: &[TypeCard; TYPE_COUNT], source: &[CardSource; TYPE_COUNT]) -> Result<ExtrusionTypeSet> {
    let mut out = base.clone();
    let mut done = [false; TYPE_COUNT];
    let mut stack = [false; TYPE_COUNT];
    for kind in ExtrusionType::ALL {
        resolve_one(kind, base, explicit, source, &mut out, &mut done, &mut stack)?;
    }
    Ok(out)
}

fn resolve_one(
    kind: ExtrusionType,
    base: &ExtrusionTypeSet,
    explicit: &[TypeCard; TYPE_COUNT],
    source: &[CardSource; TYPE_COUNT],
    out: &mut ExtrusionTypeSet,
    done: &mut [bool; TYPE_COUNT],
    stack: &mut [bool; TYPE_COUNT],
) -> Result<()> {
    let i = kind.index();
    if done[i] {
        return Ok(());
    }
    if stack[i] {
        return Err(invalid(format!("{} copy_from is a cycle", kind.key())));
    }
    stack[i] = true;
    let card = match source[i] {
        CardSource::Own => base.card(kind).overlay(&explicit[i]),
        CardSource::Preset(preset) => preset.overlay(&explicit[i]),
        CardSource::Type(src) => {
            resolve_one(src, base, explicit, source, out, done, stack)?;
            out.card(src).overlay(&explicit[i])
        }
    };
    *out.card_mut(kind) = card;
    stack[i] = false;
    done[i] = true;
    Ok(())
}

/// Concrete motion for one type after validation. Every number came from the card.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TypeMotion {
    /// Bead height, millimetres.
    pub layer_height_mm: f64,
    /// Flow as a ratio (percent / 100).
    pub flow_ratio: f64,
    /// Millimetres per second.
    pub speed_mm_s: f64,
    /// Millimetres.
    pub line_width_mm: f64,
    /// Fan as a fraction of full speed.
    pub fan: f64,
    /// Filament millimetres.
    pub retract_length_mm: f64,
    /// Filament millimetres per second.
    pub retract_speed_mm_s: f64,
}

/// Resolved cards for the program builder. Layer 0 uses the first-layer card for every path.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExtrusionProgram {
    /// One motion per [`ExtrusionType::ALL`] entry. Entries that are not enabled are not extruded.
    pub motion: [TypeMotion; TYPE_COUNT],
    /// Which cards the job filled in. A path whose card is off is refused.
    pub enabled: [bool; TYPE_COUNT],
}

impl ExtrusionProgram {
    /// Motion for a path.
    ///
    /// Skirt and brim use the skirt/brim card on layer 0. Every other extrusion on layer 0 uses
    /// the first-layer card: that is the part's own first layer, not a copy onto the feature
    /// cards. Above layer 0 each path uses its own card.
    ///
    /// Wave fronts are not a card. The wave block carries a volume per millimetre of front
    /// (independent of layer height), a nozzle temperature, a park retraction and a travel speed
    /// between fronts. Those are not fields of this card. Asking for a wave path here is refused.
    pub fn for_path(self, kind: PathKind, layer: usize) -> Result<TypeMotion> {
        if kind == PathKind::WaveOverhang {
            return Err(invalid(
                "wave overhang fronts use the wave block (volume per millimetre, nozzle temperature, park retraction and travel between fronts), not an extrusion-type card",
            ));
        }
        let ty = if matches!(kind, PathKind::Skirt | PathKind::Brim) {
            ExtrusionType::SkirtBrim
        } else if layer == 0 {
            ExtrusionType::FirstLayer
        } else {
            type_of_kind(kind)
        };
        if !self.enabled[ty.index()] {
            return Err(invalid(format!("{} printed but its card was not set; a missing card is not filled from another type", ty.key())));
        }
        Ok(self.motion[ty.index()])
    }

    /// Overhang card, when the job set one. Wall segments that are not fully supported use it.
    pub fn overhang(self) -> Option<TypeMotion> {
        self.enabled[ExtrusionType::Overhang.index()].then_some(self.motion[ExtrusionType::Overhang.index()])
    }
}

/// Values the legacy job and filament files actually contained. A missing field stays unused.
#[derive(Clone, Copy, Debug, Default)]
pub struct LegacySources {
    /// Shared layer height, millimetres.
    pub layer_height: Option<f64>,
    /// First layer height, millimetres.
    pub first_layer_height: Option<f64>,
    /// Outermost wall width.
    pub external_perimeter_width: Option<f64>,
    /// Inner wall width.
    pub perimeter_width: Option<f64>,
    /// Sparse infill width.
    pub infill_width: Option<f64>,
    /// Solid and bottom width. Bridges used this width.
    pub solid_width: Option<f64>,
    /// Top skin width.
    pub top_width: Option<f64>,
    /// First layer, skirt and brim width.
    pub first_layer_width: Option<f64>,
    /// Inner wall speed.
    pub perimeter_speed: Option<f64>,
    /// Outermost wall speed.
    pub external_perimeter_speed: Option<f64>,
    /// Sparse infill speed.
    pub infill_speed: Option<f64>,
    /// Solid and bottom speed.
    pub solid_speed: Option<f64>,
    /// Top skin speed.
    pub top_speed: Option<f64>,
    /// First layer speed.
    pub first_layer_speed: Option<f64>,
    /// Filament retraction length.
    pub retract_length: Option<f64>,
    /// Filament retraction speed.
    pub retract_speed: Option<f64>,
    /// Filament fan percent below `from_layer`.
    pub fan_first_layer_percent: Option<f64>,
    /// Filament fan percent from `from_layer` on. The `from_layer` index itself is not a per-type value and is not copied.
    pub fan_normal_percent: Option<f64>,
    /// Bridge block, when the file had one.
    pub bridge: Option<LegacyBridge>,
    /// Support line width, when the support block had one.
    pub support_line_width: Option<f64>,
    /// Support speed, when the support block had one.
    pub support_speed: Option<f64>,
    /// Support interface speed, when the support block had one.
    pub support_interface_speed: Option<f64>,
    /// Whole top skin layers.
    pub top_layers: Option<u32>,
    /// Whole bottom skin layers.
    pub bottom_layers: Option<u32>,
    /// The file had an overhang speed table. The table is not collapsed into one speed.
    pub has_overhang_table: bool,
    /// Gap fill speed, when the gap fill block had one.
    pub gap_fill_speed: Option<f64>,
    /// The job had a gap fill block.
    pub has_gap_fill: bool,
    /// The job had a skirt or a brim.
    pub has_skirt_or_brim: bool,
}

/// Bridge values present in a legacy job.
#[derive(Clone, Copy, Debug)]
pub struct LegacyBridge {
    /// Bridge flow, percent.
    pub flow_percent: f64,
    /// Bridge speed, millimetres per second.
    pub speed: f64,
    /// Bridge fan, percent.
    pub fan_percent: f64,
}

/// Copy each legacy value the files contained onto the card that used it.
///
/// Flow percent is not invented: the filament `flow_multiplier` is a separate scale and is not
/// written into a card. The overhang speed table is not collapsed into one speed. Fields with
/// no source stay blank.
pub fn migrate_legacy(src: &LegacySources) -> Result<ExtrusionTypeSet> {
    let mut set = ExtrusionTypeSet::blank();
    let retract = Retraction { length_mm: src.retract_length, speed_mm_s: src.retract_speed };
    let put = |card: &mut TypeCard, height: Option<f64>, width: Option<f64>, speed: Option<f64>, fan: Option<f64>| {
        if height.is_some() {
            card.layer_height_mm = height;
        }
        if width.is_some() {
            card.line_width_mm = width;
        }
        if speed.is_some() {
            card.speed_mm_s = speed;
        }
        if fan.is_some() {
            card.fan_percent = fan;
        }
        if src.retract_length.is_some() || src.retract_speed.is_some() {
            card.retraction = retract;
        }
    };
    put(set.card_mut(ExtrusionType::OuterWall), src.layer_height, src.external_perimeter_width, src.external_perimeter_speed, src.fan_normal_percent);
    put(set.card_mut(ExtrusionType::InnerWall), src.layer_height, src.perimeter_width, src.perimeter_speed, src.fan_normal_percent);
    put(set.card_mut(ExtrusionType::Infill), src.layer_height, src.infill_width, src.infill_speed, src.fan_normal_percent);
    put(set.card_mut(ExtrusionType::Top), src.layer_height, src.top_width, src.top_speed, src.fan_normal_percent);
    put(set.card_mut(ExtrusionType::Bottom), src.layer_height, src.solid_width, src.solid_speed, src.fan_normal_percent);
    // Legacy `line_width.solid` and `speeds.solid` are the internal solid infill values as well as
    // the bottom skin values: the file had one width and one speed for both.
    put(set.card_mut(ExtrusionType::InternalSolidInfill), src.layer_height, src.solid_width, src.solid_speed, src.fan_normal_percent);
    put(set.card_mut(ExtrusionType::FirstLayer), src.first_layer_height, src.first_layer_width, src.first_layer_speed, src.fan_first_layer_percent);
    if src.has_skirt_or_brim {
        // Skirt and brim were printed with the first-layer width, speed, height and fan.
        put(
            set.card_mut(ExtrusionType::SkirtBrim),
            src.first_layer_height,
            src.first_layer_width,
            src.first_layer_speed,
            src.fan_first_layer_percent,
        );
    }
    if src.has_gap_fill {
        // Gap fill has its own speed. Its bead width follows the gap and was capped at the solid
        // width, which belongs to another feature, so the width stays blank.
        put(set.card_mut(ExtrusionType::GapFill), src.layer_height, None, src.gap_fill_speed, src.fan_normal_percent);
    }
    if src.support_line_width.is_some() || src.support_speed.is_some() {
        put(set.card_mut(ExtrusionType::Support), src.layer_height, src.support_line_width, src.support_speed, src.fan_normal_percent);
    }
    if src.support_interface_speed.is_some() {
        // The support block's line width is the interface width as well. The interface speed is its own.
        put(
            set.card_mut(ExtrusionType::SupportInterface),
            src.layer_height,
            src.support_line_width,
            src.support_interface_speed,
            src.fan_normal_percent,
        );
    }
    if let Some(b) = src.bridge {
        let card = set.card_mut(ExtrusionType::Bridge);
        put(card, src.layer_height, src.solid_width, Some(b.speed), Some(b.fan_percent));
        card.flow_percent = Some(b.flow_percent);
    }
    if src.has_overhang_table {
        // The walls were printed at the shared layer height. The table has no single speed,
        // flow, width or fan, so those stay blank.
        set.card_mut(ExtrusionType::Overhang).layer_height_mm = src.layer_height;
    }
    if let (Some(layers), Some(h)) = (src.top_layers, src.layer_height) {
        set.top_thickness_mm = Some(f64::from(layers) * h);
    }
    if let (Some(layers), Some(h)) = (src.bottom_layers, src.layer_height) {
        set.bottom_thickness_mm = Some(f64::from(layers) * h);
    }
    Ok(set)
}

/// Slice and program values taken from cards that passed [`validate_cards`].
#[derive(Clone, Debug, PartialEq)]
pub struct AppliedExtrusion {
    /// Per-path motion.
    pub program: ExtrusionProgram,
    /// Fine layer height above layer 0.
    pub layer_height: f64,
    /// Layer 0 height.
    pub first_layer_height: f64,
    /// Widths. A type that does not print keeps the outer-wall width so a scan that builds no
    /// path still has a finite spacing. That stand-in is not extruded.
    pub widths: Widths,
    /// Top skins, derived from `top_thickness_mm`.
    pub top_layers: u32,
    /// Bottom skins, derived from `bottom_thickness_mm`.
    pub bottom_layers: u32,
    /// Sparse infill bead height when it is taller than the fine layer.
    pub infill_height: Option<f64>,
    /// Extra infill overlap, millimetres.
    pub infill_wall_overlap_mm: Option<f64>,
    /// Bridge width, when bridges are enabled.
    pub bridge_line_width: Option<f64>,
    /// Bridge motion for the legacy bridge fields, taken from the bridge card.
    pub bridge: Option<BridgeParams>,
    /// Support width, when supports are enabled.
    pub support_line_width: Option<f64>,
    /// Support speed, when support prints.
    pub support_speed: Option<f64>,
    /// Support interface speed, when interface prints.
    pub support_interface_speed: Option<f64>,
    /// Internal solid width, when that type prints.
    pub internal_solid_width: Option<f64>,
    /// Gap fill width, when gap fill prints.
    pub gap_fill_width: Option<f64>,
    /// Skirt and brim width, when they print.
    pub skirt_brim_width: Option<f64>,
    /// Support interface width, when interface prints.
    pub support_interface_width: Option<f64>,
    /// Feature speeds. Travel and Z are not on the cards.
    pub external_perimeter_speed: f64,
    /// Inner wall speed.
    pub perimeter_speed: f64,
    /// Sparse infill speed.
    pub infill_speed: f64,
    /// Bottom and internal solid speed.
    pub solid_speed: f64,
    /// Top skin speed.
    pub top_speed: f64,
    /// Layer 0 speed.
    pub first_layer_speed: f64,
}

/// Check cards, thicknesses, the multiple rule, the bridge/overhang lock and overlap.
///
/// `nozzle_max_layer_height_mm` is the machine profile value. `None` means the profile left it
/// blank: any layer height above the finest is then refused.
pub fn validate_cards(set: &ExtrusionTypeSet, usage: &TypeUsage, nozzle_max_layer_height_mm: Option<f64>) -> Result<()> {
    let mut bad = Vec::new();
    check_ranges(set, &mut bad);
    let motions = require_printing(set, usage, &mut bad);
    check_heights(set, nozzle_max_layer_height_mm, &mut bad);
    check_thickness(set, usage, &mut bad);
    check_overlap(set, usage, &mut bad);
    if bad.is_empty() && motions.iter().any(Option::is_some) {
        // Range and geometry checks already passed for the numbers that are set.
    }
    if bad.is_empty() { Ok(()) } else { Err(invalid(bad.join("; "))) }
}

/// Refuse to emit a taller bead for a type this slicer does not combine.
///
/// Infill and the first layer are emitted. Bridge and overhang are already locked to the host
/// height. Any other printing type above the finest layer height is refused here, after
/// [`validate_cards`] has accepted the multiple, so G-code is not written with the wrong height.
pub fn refuse_unwired_combining(set: &ExtrusionTypeSet, usage: &TypeUsage) -> Result<()> {
    let Some(fine) = finest_height(set, true) else { return Ok(()) };
    let mut bad = Vec::new();
    for kind in ExtrusionType::ALL {
        if !usage.prints(kind) || kind.locks_to_host() || kind.combining_is_emitted() {
            continue;
        }
        if let Some(h) = set.card(kind).layer_height_mm
            && h > fine + LAYER_HEIGHT_TOLERANCE_MM
        {
            bad.push(format!(
                "not supported yet: combining layers for {} ({} mm is above the finest layer height {fine} mm). Infill may be a whole multiple; other types must equal the finest layer height. No G-code was written",
                kind.key(),
                h
            ));
        }
    }
    if bad.is_empty() { Ok(()) } else { Err(invalid(bad.join("; "))) }
}

/// Build slice and program values. Call after [`validate_cards`] and [`refuse_unwired_combining`].
pub fn apply_cards(set: &ExtrusionTypeSet, usage: &TypeUsage) -> Result<AppliedExtrusion> {
    validate_cards(set, usage, Some(f64::MAX))?;
    refuse_unwired_combining(set, usage)?;
    let mut motions = [None; TYPE_COUNT];
    let mut bad = Vec::new();
    for kind in ExtrusionType::ALL {
        if usage.prints(kind)
            && let Some(m) = set.card(kind).require(kind.key(), &mut bad)
        {
            motions[kind.index()] = Some(m);
        }
    }
    if !bad.is_empty() {
        return Err(invalid(bad.join("; ")));
    }
    let probe = motions[ExtrusionType::OuterWall.index()]
        .or(motions[ExtrusionType::FirstLayer.index()])
        .ok_or_else(|| invalid("outer_wall or first_layer must print"))?;
    let motion_or = |kind: ExtrusionType| motions[kind.index()].unwrap_or(probe);
    let fine = finest_height(set, true).unwrap_or(probe.layer_height_mm);
    let first = motion_or(ExtrusionType::FirstLayer);
    let infill = motion_or(ExtrusionType::Infill);
    let infill_height = if usage.prints(ExtrusionType::Infill) && infill.layer_height_mm > fine + LAYER_HEIGHT_TOLERANCE_MM {
        Some(infill.layer_height_mm)
    } else {
        None
    };
    let top_layers = if usage.prints(ExtrusionType::Top) {
        layer_count(set.top_thickness_mm.unwrap_or(0.0), motion_or(ExtrusionType::Top).layer_height_mm, "top")?
    } else {
        0
    };
    let bottom_layers = if usage.prints(ExtrusionType::Bottom) {
        layer_count(set.bottom_thickness_mm.unwrap_or(0.0), motion_or(ExtrusionType::Bottom).layer_height_mm, "bottom")?
    } else {
        0
    };
    let width = |kind: ExtrusionType| motion_or(kind).line_width_mm;
    let bridge = usage.prints(ExtrusionType::Bridge).then(|| {
        let m = motion_or(ExtrusionType::Bridge);
        BridgeParams { flow_ratio: m.flow_ratio, speed: m.speed_mm_s, fan: m.fan }
    });
    let mut motion = [probe; TYPE_COUNT];
    let mut enabled = [false; TYPE_COUNT];
    for kind in ExtrusionType::ALL {
        if let Some(m) = motions[kind.index()] {
            motion[kind.index()] = m;
            enabled[kind.index()] = true;
        }
    }
    Ok(AppliedExtrusion {
        program: ExtrusionProgram { motion, enabled },
        layer_height: fine,
        first_layer_height: first.layer_height_mm,
        widths: Widths {
            external_perimeter: width(ExtrusionType::OuterWall),
            perimeter: width(ExtrusionType::InnerWall),
            infill: width(ExtrusionType::Infill),
            solid: width(ExtrusionType::Bottom),
            top: width(ExtrusionType::Top),
            first_layer: width(ExtrusionType::FirstLayer),
        },
        top_layers,
        bottom_layers,
        infill_height,
        infill_wall_overlap_mm: set.infill_wall_overlap_mm,
        bridge_line_width: usage.prints(ExtrusionType::Bridge).then(|| width(ExtrusionType::Bridge)),
        bridge,
        support_line_width: usage.prints(ExtrusionType::Support).then(|| width(ExtrusionType::Support)),
        support_speed: usage.prints(ExtrusionType::Support).then(|| motion_or(ExtrusionType::Support).speed_mm_s),
        support_interface_speed: usage.prints(ExtrusionType::SupportInterface).then(|| motion_or(ExtrusionType::SupportInterface).speed_mm_s),
        internal_solid_width: usage.prints(ExtrusionType::InternalSolidInfill).then(|| width(ExtrusionType::InternalSolidInfill)),
        gap_fill_width: usage.prints(ExtrusionType::GapFill).then(|| width(ExtrusionType::GapFill)),
        skirt_brim_width: usage.prints(ExtrusionType::SkirtBrim).then(|| width(ExtrusionType::SkirtBrim)),
        support_interface_width: usage.prints(ExtrusionType::SupportInterface).then(|| width(ExtrusionType::SupportInterface)),
        external_perimeter_speed: motion_or(ExtrusionType::OuterWall).speed_mm_s,
        perimeter_speed: motion_or(ExtrusionType::InnerWall).speed_mm_s,
        infill_speed: motion_or(ExtrusionType::Infill).speed_mm_s,
        solid_speed: motion_or(ExtrusionType::Bottom).speed_mm_s,
        top_speed: motion_or(ExtrusionType::Top).speed_mm_s,
        first_layer_speed: first.speed_mm_s,
    })
}

fn require_printing(set: &ExtrusionTypeSet, usage: &TypeUsage, bad: &mut Vec<String>) -> [Option<TypeMotion>; TYPE_COUNT] {
    let mut out = [None; TYPE_COUNT];
    for kind in ExtrusionType::ALL {
        if usage.prints(kind) {
            out[kind.index()] = set.card(kind).require(kind.key(), bad);
        }
    }
    out
}

fn check_ranges(set: &ExtrusionTypeSet, bad: &mut Vec<String>) {
    let pos = |v: f64| v.is_finite() && v > 0.0;
    for kind in ExtrusionType::ALL {
        let c = set.card(kind);
        let key = kind.key();
        if let Some(v) = c.layer_height_mm
            && !pos(v)
        {
            bad.push(format!("{key}.layer_height_mm must be a positive number (got {v})"));
        }
        if let Some(v) = c.flow_percent
            && !pos(v)
        {
            bad.push(format!("{key}.flow_percent must be more than 0 (got {v})"));
        }
        if let Some(v) = c.speed_mm_s
            && !pos(v)
        {
            bad.push(format!("{key}.speed_mm_s must be more than 0 (got {v})"));
        }
        if let Some(v) = c.line_width_mm
            && !pos(v)
        {
            bad.push(format!("{key}.line_width_mm must be more than 0 (got {v})"));
        }
        if let Some(v) = c.fan_percent
            && !(v.is_finite() && (0.0..=100.0).contains(&v))
        {
            bad.push(format!("{key}.fan_percent must be between 0 and 100 (got {v})"));
        }
        if let Some(v) = c.retraction.length_mm
            && !(v.is_finite() && v >= 0.0)
        {
            bad.push(format!("{key}.retraction.length_mm must be zero or more (got {v})"));
        }
        if let Some(v) = c.retraction.speed_mm_s
            && !pos(v)
        {
            bad.push(format!("{key}.retraction.speed_mm_s must be more than 0 (got {v})"));
        }
        if let (Some(h), Some(w)) = (c.layer_height_mm, c.line_width_mm)
            && pos(h)
            && pos(w)
            && w < h
        {
            bad.push(format!("{key}.line_width_mm ({w} mm) is below {key}.layer_height_mm ({h} mm); the bead model needs width >= height"));
        }
    }
    for (v, name) in [(set.top_thickness_mm, "top_thickness_mm"), (set.bottom_thickness_mm, "bottom_thickness_mm")] {
        if let Some(v) = v
            && !(v.is_finite() && v >= 0.0)
        {
            bad.push(format!("{name} must be zero or more (got {v})"));
        }
    }
    if let Some(v) = set.infill_wall_overlap_mm
        && !(v.is_finite() && v >= 0.0)
    {
        bad.push(format!("infill_wall_overlap_mm must be zero or more (got {v})"));
    }
}

fn check_heights(set: &ExtrusionTypeSet, nozzle_max: Option<f64>, bad: &mut Vec<String>) {
    let Some(fine) = finest_height(set, false) else { return };
    if let Some(max) = nozzle_max
        && !(max.is_finite() && max > 0.0)
    {
        bad.push(format!("nozzle max layer height must be a positive number when set (got {max})"));
        return;
    }
    for kind in ExtrusionType::ALL {
        let Some(h) = set.card(kind).layer_height_mm else { continue };
        if !h.is_finite() || h <= 0.0 {
            continue;
        }
        if !is_integer_multiple(h, fine) {
            bad.push(format!("{}.layer_height_mm ({h} mm) is not an integer multiple of the finest layer height ({fine} mm)", kind.key()));
        } else if h > fine + LAYER_HEIGHT_TOLERANCE_MM {
            match nozzle_max {
                None => bad.push(format!(
                    "combining layers refused: nozzle max layer height is blank and {}.layer_height_mm ({h} mm) is above the finest layer height ({fine} mm)",
                    kind.key()
                )),
                Some(max) if h > max + LAYER_HEIGHT_TOLERANCE_MM => bad.push(format!(
                    "{}.layer_height_mm ({h} mm) is above the nozzle max layer height ({max} mm)",
                    kind.key()
                )),
                Some(_) => {}
            }
        } else if let Some(max) = nozzle_max
            && h > max + LAYER_HEIGHT_TOLERANCE_MM
        {
            bad.push(format!("{}.layer_height_mm ({h} mm) is above the nozzle max layer height ({max} mm)", kind.key()));
        }
    }
    if let Some(host) = finest_height(set, true) {
        for kind in [ExtrusionType::Bridge, ExtrusionType::Overhang] {
            if let Some(h) = set.card(kind).layer_height_mm
                && h.is_finite()
                && (h - host).abs() > LAYER_HEIGHT_TOLERANCE_MM
            {
                bad.push(format!(
                    "{}.layer_height_mm ({h} mm) must equal the host layer height ({host} mm); bridge and overhang cannot use a different layer height",
                    kind.key()
                ));
            }
        }
    }
}

/// Finest layer height among cards that have one.
///
/// `host` skips bridge and overhang, which have to match the other types. When `usage` marks a
/// type as not printing, its height is still included if it is set: the user put it in the job.
fn finest_height(set: &ExtrusionTypeSet, host: bool) -> Option<f64> {
    let mut fine: Option<f64> = None;
    for kind in ExtrusionType::ALL {
        if host && kind.locks_to_host() {
            continue;
        }
        if let Some(h) = set.card(kind).layer_height_mm
            && h.is_finite()
            && h > 0.0
        {
            fine = Some(fine.map_or(h, |f| f.min(h)));
        }
    }
    fine
}

fn is_integer_multiple(height: f64, finest: f64) -> bool {
    if !(height.is_finite() && finest.is_finite() && finest > 0.0) {
        return false;
    }
    let ratio = height / finest;
    let nearest = ratio.round();
    nearest >= 1.0 && (height - nearest * finest).abs() <= LAYER_HEIGHT_TOLERANCE_MM
}

fn check_thickness(set: &ExtrusionTypeSet, usage: &TypeUsage, bad: &mut Vec<String>) {
    let one = |kind: ExtrusionType, thickness: Option<f64>, bad: &mut Vec<String>| {
        if !usage.prints(kind) {
            return;
        }
        let Some(t) = thickness else {
            bad.push(format!("{}_thickness_mm is blank; a blank value is not used as 0 or any other number", kind.key()));
            return;
        };
        let Some(h) = set.card(kind).layer_height_mm else { return };
        if !(t.is_finite() && t >= 0.0 && h.is_finite() && h > 0.0) {
            return;
        }
        if layer_count(t, h, kind.key()).is_err() {
            bad.push(format!(
                "{}_thickness_mm ({t}) is not a whole number of {} layers at {key}.layer_height_mm ({h} mm)",
                kind.key(),
                kind.key(),
                key = kind.key()
            ));
        }
    };
    one(ExtrusionType::Top, set.top_thickness_mm, bad);
    one(ExtrusionType::Bottom, set.bottom_thickness_mm, bad);
}

/// Whole layers of `layer_height_mm` that add up to `thickness_mm`.
pub fn layer_count(thickness_mm: f64, layer_height_mm: f64, what: &str) -> Result<u32> {
    if !(thickness_mm.is_finite() && thickness_mm >= 0.0 && layer_height_mm.is_finite() && layer_height_mm > 0.0) {
        return Err(invalid(format!(
            "{what}_thickness_mm ({thickness_mm}) is not a whole number of {what} layers at {what}.layer_height_mm ({layer_height_mm} mm)"
        )));
    }
    let n = thickness_mm / layer_height_mm;
    let nearest = n.round();
    if (thickness_mm - nearest * layer_height_mm).abs() > LAYER_HEIGHT_TOLERANCE_MM || nearest < 0.0 || nearest > f64::from(MAX_SKIN_LAYERS) {
        return Err(invalid(format!(
            "{what}_thickness_mm ({thickness_mm}) is not a whole number of {what} layers at {what}.layer_height_mm ({layer_height_mm} mm)"
        )));
    }
    Ok(nearest as u32)
}

fn check_overlap(set: &ExtrusionTypeSet, usage: &TypeUsage, bad: &mut Vec<String>) {
    if !usage.prints(ExtrusionType::Infill) {
        return;
    }
    let Some(infill_w) = set.card(ExtrusionType::Infill).line_width_mm else { return };
    let mut differs = false;
    for kind in [ExtrusionType::OuterWall, ExtrusionType::InnerWall] {
        if !usage.prints(kind) {
            continue;
        }
        if let Some(w) = set.card(kind).line_width_mm
            && (w - infill_w).abs() > LAYER_HEIGHT_TOLERANCE_MM
        {
            differs = true;
        }
    }
    if differs && set.infill_wall_overlap_mm.is_none() {
        bad.push("infill_wall_overlap_mm is blank; it is required when wall and infill line widths differ (overlap is millimetres)".into());
    }
    if let Some(overlap) = set.infill_wall_overlap_mm
        && overlap.is_finite()
        && overlap >= 0.0
    {
        let mut narrow = infill_w;
        for kind in [ExtrusionType::OuterWall, ExtrusionType::InnerWall] {
            if usage.prints(kind)
                && let Some(w) = set.card(kind).line_width_mm
            {
                narrow = narrow.min(w);
            }
        }
        if overlap >= narrow {
            bad.push(format!(
                "infill_wall_overlap_mm ({overlap} mm) must be less than the narrowest printing wall or infill line width ({narrow} mm)"
            ));
        }
    }
}

/// Map a path kind to its extrusion type above layer 0.
pub fn type_of_kind(kind: PathKind) -> ExtrusionType {
    match kind {
        PathKind::ExternalPerimeter => ExtrusionType::OuterWall,
        PathKind::Perimeter => ExtrusionType::InnerWall,
        PathKind::Infill => ExtrusionType::Infill,
        PathKind::Top => ExtrusionType::Top,
        PathKind::Bottom => ExtrusionType::Bottom,
        PathKind::Solid => ExtrusionType::InternalSolidInfill,
        PathKind::GapFill => ExtrusionType::GapFill,
        PathKind::Bridge | PathKind::InternalBridge => ExtrusionType::Bridge,
        PathKind::Support => ExtrusionType::Support,
        PathKind::SupportInterface => ExtrusionType::SupportInterface,
        PathKind::Skirt | PathKind::Brim => ExtrusionType::SkirtBrim,
        PathKind::WaveOverhang => ExtrusionType::Overhang,
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;

    fn filled(h: f64, flow: f64, speed: f64, width: f64, fan: f64) -> TypeCard {
        TypeCard {
            layer_height_mm: Some(h),
            flow_percent: Some(flow),
            speed_mm_s: Some(speed),
            line_width_mm: Some(width),
            fan_percent: Some(fan),
            retraction: Retraction { length_mm: Some(0.4), speed_mm_s: Some(30.0) },
        }
    }

    fn walls_and_infill() -> (ExtrusionTypeSet, TypeUsage) {
        let mut set = ExtrusionTypeSet::blank();
        for kind in [ExtrusionType::OuterWall, ExtrusionType::InnerWall, ExtrusionType::Top, ExtrusionType::Bottom, ExtrusionType::FirstLayer] {
            *set.card_mut(kind) = filled(0.2, 100.0, 40.0, 0.45, 50.0);
        }
        *set.card_mut(ExtrusionType::Infill) = filled(0.2, 100.0, 60.0, 0.45, 80.0);
        set.top_thickness_mm = Some(0.6);
        set.bottom_thickness_mm = Some(0.4);
        let usage = usage_for_job(2, true, true, true, false, false, false, false, false, false, false);
        (set, usage)
    }

    #[test]
    fn a_blank_printing_type_names_the_type_and_the_field() {
        let (mut set, usage) = walls_and_infill();
        set.card_mut(ExtrusionType::OuterWall).speed_mm_s = None;
        set.card_mut(ExtrusionType::Infill).flow_percent = None;
        let err = validate_cards(&set, &usage, Some(0.32)).unwrap_err().to_string();
        assert!(err.contains("outer_wall.speed_mm_s is blank"), "{err}");
        assert!(err.contains("infill.flow_percent is blank"), "{err}");
        assert!(err.contains("not used as 0"), "{err}");
    }

    #[test]
    fn every_printing_type_names_its_own_blank() {
        let usage = usage_for_job(2, true, true, true, true, true, true, true, true, true, true);
        let mut set = ExtrusionTypeSet::blank();
        set.top_thickness_mm = Some(0.2);
        set.bottom_thickness_mm = Some(0.2);
        let err = validate_cards(&set, &usage, Some(0.3)).unwrap_err().to_string();
        for kind in ExtrusionType::ALL {
            assert!(err.contains(&format!("{}.layer_height_mm is blank", kind.key())), "{kind:?} missing in {err}");
        }
    }

    #[test]
    fn a_double_layer_passes_when_the_nozzle_max_allows_it() {
        let (mut set, usage) = walls_and_infill();
        set.card_mut(ExtrusionType::Infill).layer_height_mm = Some(0.4);
        set.card_mut(ExtrusionType::Infill).line_width_mm = Some(0.5);
        set.infill_wall_overlap_mm = Some(0.05);
        validate_cards(&set, &usage, Some(0.48)).unwrap();
    }

    #[test]
    fn a_non_multiple_is_refused() {
        let (mut set, usage) = walls_and_infill();
        set.card_mut(ExtrusionType::Infill).layer_height_mm = Some(0.3);
        let err = validate_cards(&set, &usage, Some(0.48)).unwrap_err().to_string();
        assert!(err.contains("infill.layer_height_mm (0.3 mm) is not an integer multiple of the finest layer height (0.2 mm)"), "{err}");
    }

    #[test]
    fn a_blank_nozzle_max_refuses_combining() {
        let (mut set, usage) = walls_and_infill();
        set.card_mut(ExtrusionType::Infill).layer_height_mm = Some(0.4);
        set.card_mut(ExtrusionType::Infill).line_width_mm = Some(0.5);
        set.infill_wall_overlap_mm = Some(0.05);
        let err = validate_cards(&set, &usage, None).unwrap_err().to_string();
        assert!(err.contains("combining layers refused"), "{err}");
        assert!(err.contains("nozzle max layer height is blank"), "{err}");
        assert!(err.contains("infill.layer_height_mm"), "{err}");
    }

    #[test]
    fn a_height_above_the_nozzle_max_is_refused() {
        let (mut set, usage) = walls_and_infill();
        set.card_mut(ExtrusionType::Infill).layer_height_mm = Some(0.4);
        set.card_mut(ExtrusionType::Infill).line_width_mm = Some(0.5);
        set.infill_wall_overlap_mm = Some(0.05);
        let err = validate_cards(&set, &usage, Some(0.3)).unwrap_err().to_string();
        assert!(err.contains("above the nozzle max layer height (0.3 mm)"), "{err}");
    }

    #[test]
    fn top_and_bottom_thickness_become_whole_layers() {
        let (set, usage) = walls_and_infill();
        let applied = apply_cards(&set, &usage).unwrap();
        assert_eq!(applied.top_layers, 3);
        assert_eq!(applied.bottom_layers, 2);
    }

    #[test]
    fn a_thickness_that_is_not_whole_layers_is_refused() {
        let (mut set, usage) = walls_and_infill();
        set.top_thickness_mm = Some(0.7);
        let err = validate_cards(&set, &usage, Some(0.32)).unwrap_err().to_string();
        assert!(err.contains("top_thickness_mm (0.7) is not a whole number of top layers"), "{err}");
    }

    #[test]
    fn overlap_is_required_only_when_widths_differ() {
        let (mut set, usage) = walls_and_infill();
        set.card_mut(ExtrusionType::Infill).line_width_mm = Some(0.5);
        let err = validate_cards(&set, &usage, Some(0.32)).unwrap_err().to_string();
        assert!(err.contains("infill_wall_overlap_mm is blank"), "{err}");
        assert!(err.contains("millimetres"), "{err}");
        set.infill_wall_overlap_mm = Some(0.08);
        validate_cards(&set, &usage, Some(0.32)).unwrap();
        set.card_mut(ExtrusionType::Infill).line_width_mm = Some(0.45);
        set.infill_wall_overlap_mm = None;
        validate_cards(&set, &usage, Some(0.32)).unwrap();
    }

    #[test]
    fn bridge_and_overhang_must_match_the_host_height() {
        let (mut set, mut usage) = walls_and_infill();
        usage.set(ExtrusionType::Bridge, true);
        usage.set(ExtrusionType::Overhang, true);
        *set.card_mut(ExtrusionType::Bridge) = filled(0.4, 90.0, 20.0, 0.45, 100.0);
        *set.card_mut(ExtrusionType::Overhang) = filled(0.2, 100.0, 15.0, 0.45, 100.0);
        let err = validate_cards(&set, &usage, Some(0.48)).unwrap_err().to_string();
        assert!(err.contains("bridge.layer_height_mm (0.4 mm) must equal the host layer height (0.2 mm)"), "{err}");
        assert!(!err.contains("overhang.layer_height_mm (0.2 mm) must equal"), "{err}");
        set.card_mut(ExtrusionType::Bridge).layer_height_mm = Some(0.2);
        validate_cards(&set, &usage, Some(0.48)).unwrap();
    }

    #[test]
    fn copy_from_another_type_copies_every_field() {
        let mut base = ExtrusionTypeSet::blank();
        let explicit = [TypeCard::blank(); TYPE_COUNT];
        let mut source = [CardSource::Own; TYPE_COUNT];
        *base.card_mut(ExtrusionType::OuterWall) = filled(0.2, 110.0, 25.0, 0.42, 40.0);
        source[ExtrusionType::InnerWall.index()] = CardSource::Type(ExtrusionType::OuterWall);
        let resolved = resolve_copies(&base, &explicit, &source).unwrap();
        assert_eq!(resolved.card(ExtrusionType::InnerWall), resolved.card(ExtrusionType::OuterWall));
    }

    #[test]
    fn copy_from_a_preset_then_overrides_one_field() {
        let preset = filled(0.28, 100.0, 50.0, 0.48, 70.0);
        let mut explicit = [TypeCard::blank(); TYPE_COUNT];
        explicit[ExtrusionType::Infill.index()].speed_mm_s = Some(90.0);
        let mut source = [CardSource::Own; TYPE_COUNT];
        source[ExtrusionType::Infill.index()] = CardSource::Preset(preset);
        let resolved = resolve_copies(&ExtrusionTypeSet::blank(), &explicit, &source).unwrap();
        let card = resolved.card(ExtrusionType::Infill);
        assert_eq!(card.layer_height_mm, Some(0.28));
        assert_eq!(card.speed_mm_s, Some(90.0));
        assert_eq!(card.flow_percent, Some(100.0));
        assert_eq!(card.line_width_mm, Some(0.48));
    }

    #[test]
    fn a_copy_cycle_is_refused() {
        let explicit = [TypeCard::blank(); TYPE_COUNT];
        let mut source = [CardSource::Own; TYPE_COUNT];
        source[ExtrusionType::OuterWall.index()] = CardSource::Type(ExtrusionType::InnerWall);
        source[ExtrusionType::InnerWall.index()] = CardSource::Type(ExtrusionType::OuterWall);
        let err = resolve_copies(&ExtrusionTypeSet::blank(), &explicit, &source).unwrap_err().to_string();
        assert!(err.contains("cycle"), "{err}");
    }

    #[test]
    fn migration_copies_only_values_the_file_had() {
        let src = LegacySources {
            layer_height: Some(0.2),
            first_layer_height: Some(0.28),
            external_perimeter_width: Some(0.45),
            external_perimeter_speed: Some(25.0),
            fan_normal_percent: Some(100.0),
            fan_first_layer_percent: Some(0.0),
            retract_length: Some(0.8),
            retract_speed: Some(35.0),
            top_layers: Some(4),
            bottom_layers: Some(3),
            bridge: Some(LegacyBridge { flow_percent: 80.0, speed: 20.0, fan_percent: 100.0 }),
            solid_width: Some(0.42),
            has_overhang_table: true,
            ..LegacySources::default()
        };
        let set = migrate_legacy(&src).unwrap();
        assert_eq!(set.card(ExtrusionType::OuterWall).layer_height_mm, Some(0.2));
        assert_eq!(set.card(ExtrusionType::OuterWall).line_width_mm, Some(0.45));
        assert_eq!(set.card(ExtrusionType::OuterWall).speed_mm_s, Some(25.0));
        assert_eq!(set.card(ExtrusionType::OuterWall).fan_percent, Some(100.0));
        assert_eq!(set.card(ExtrusionType::OuterWall).retraction.length_mm, Some(0.8));
        assert_eq!(set.card(ExtrusionType::OuterWall).flow_percent, None);
        assert_eq!(set.card(ExtrusionType::InnerWall).line_width_mm, None);
        assert_eq!(set.card(ExtrusionType::FirstLayer).layer_height_mm, Some(0.28));
        assert_eq!(set.card(ExtrusionType::FirstLayer).fan_percent, Some(0.0));
        assert_eq!(set.card(ExtrusionType::Bridge).flow_percent, Some(80.0));
        assert_eq!(set.card(ExtrusionType::Bridge).line_width_mm, Some(0.42));
        assert_eq!(set.card(ExtrusionType::Bridge).layer_height_mm, Some(0.2));
        assert_eq!(set.card(ExtrusionType::Overhang).layer_height_mm, Some(0.2));
        assert_eq!(set.card(ExtrusionType::Overhang).speed_mm_s, None);
        assert_eq!(set.top_thickness_mm, Some(0.8));
        let bottom = set.bottom_thickness_mm.expect("bottom thickness");
        assert!((bottom - 0.6).abs() < 1e-9, "{bottom}");
        assert_eq!(set.infill_wall_overlap_mm, None);
        assert_eq!(set.card(ExtrusionType::GapFill).speed_mm_s, None);
        assert_eq!(set.card(ExtrusionType::SkirtBrim).layer_height_mm, None);
        assert_eq!(set.card(ExtrusionType::InternalSolidInfill).line_width_mm, Some(0.42));
        assert_eq!(set.card(ExtrusionType::InternalSolidInfill).flow_percent, None);
        assert_eq!(set.card(ExtrusionType::SupportInterface).speed_mm_s, None);
        let usage = usage_for_job(1, false, true, false, false, false, false, false, false, false, false);
        let err = validate_cards(&set, &usage, Some(0.32)).unwrap_err().to_string();
        assert!(err.contains("outer_wall.flow_percent is blank"), "{err}");
    }

    #[test]
    fn combining_a_wall_is_refused_before_gcode() {
        let (mut set, usage) = walls_and_infill();
        set.card_mut(ExtrusionType::OuterWall).layer_height_mm = Some(0.4);
        set.card_mut(ExtrusionType::OuterWall).line_width_mm = Some(0.5);
        set.infill_wall_overlap_mm = Some(0.05);
        validate_cards(&set, &usage, Some(0.48)).unwrap();
        let err = refuse_unwired_combining(&set, &usage).unwrap_err().to_string();
        assert!(err.contains("not supported yet: combining layers for outer_wall"), "{err}");
    }
}
