//! Machine setup model for the GUI shell. Numeric limits start blank. Nothing here posts or plans.

/// Firm nesting cap. Deeper than this is always refused.
pub const FIRM_DEPTH_CAP: usize = 4;
/// Cap used until the user turns on deeper nesting.
pub const DEFAULT_DEPTH_CAP: usize = 2;

/// Machine type. The choice sets axis conventions, not numeric limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MachineKind {
    /// Three linear axes, X Y Z.
    GantryMill,
    /// Lathe axes Z X C.
    Lathe,
    /// Mill-turn axes X Y Z C.
    MillTurn,
    /// Printer axes X Y Z E.
    Printer,
    /// Resin axis Z.
    Resin,
    /// User-named axes, including U and V.
    Custom,
}

impl MachineKind {
    /// Label in the type dropdown.
    pub const fn label(self) -> &'static str {
        match self {
            MachineKind::GantryMill => "Gantry / mill",
            MachineKind::Lathe => "Lathe",
            MachineKind::MillTurn => "Mill-turn",
            MachineKind::Printer => "Printer",
            MachineKind::Resin => "Resin",
            MachineKind::Custom => "Custom",
        }
    }

    /// All dropdown entries, in order.
    pub const fn all() -> [MachineKind; 6] {
        [MachineKind::GantryMill, MachineKind::Lathe, MachineKind::MillTurn, MachineKind::Printer, MachineKind::Resin, MachineKind::Custom]
    }

    /// Axis names this type shows. Custom returns an empty list; the user names those axes.
    pub fn convention_axes(self) -> Vec<String> {
        match self {
            MachineKind::GantryMill => axes(&["X", "Y", "Z"]),
            MachineKind::Lathe => axes(&["Z", "X", "C"]),
            MachineKind::MillTurn => axes(&["X", "Y", "Z", "C"]),
            MachineKind::Printer => axes(&["X", "Y", "Z", "E"]),
            MachineKind::Resin => axes(&["Z"]),
            MachineKind::Custom => Vec::new(),
        }
    }
}

fn axes(names: &[&str]) -> Vec<String> {
    names.iter().map(|name| (*name).to_string()).collect()
}

/// Eight head classes. Any combination is allowed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HeadSet {
    /// Rotating cutter.
    pub spindle: bool,
    /// Lathe tooling.
    pub turning: bool,
    /// Laser head.
    pub laser: bool,
    /// Plasma torch.
    pub plasma: bool,
    /// Waterjet head.
    pub waterjet: bool,
    /// Wire EDM.
    pub wire_edm: bool,
    /// Extruder hotend.
    pub hotend: bool,
    /// Resin vat.
    pub resin: bool,
}

impl HeadSet {
    /// Heads that take a subtractive primary material.
    pub fn subtractive(self) -> bool {
        self.spindle || self.turning || self.laser || self.plasma || self.waterjet || self.wire_edm
    }

    /// Cutters that ask for stock thickness on the material tab.
    pub fn thickness_on_material(self) -> bool {
        self.laser || self.plasma || self.waterjet || self.wire_edm
    }

    /// Intersection. A carriage with no heads of its own does not narrow the machine set.
    pub fn intersect(self, other: Self) -> Self {
        Self {
            spindle: self.spindle && other.spindle,
            turning: self.turning && other.turning,
            laser: self.laser && other.laser,
            plasma: self.plasma && other.plasma,
            waterjet: self.waterjet && other.waterjet,
            wire_edm: self.wire_edm && other.wire_edm,
            hotend: self.hotend && other.hotend,
            resin: self.resin && other.resin,
        }
    }

    /// True when every checkbox is off.
    pub fn is_empty(self) -> bool {
        !self.spindle && !self.turning && !self.laser && !self.plasma && !self.waterjet && !self.wire_edm && !self.hotend && !self.resin
    }

    /// Checked heads, in setup-form order.
    pub fn checked_labels(self) -> Vec<&'static str> {
        let pairs = [
            (self.spindle, "Spindle"),
            (self.turning, "Turning"),
            (self.laser, "Laser"),
            (self.plasma, "Plasma"),
            (self.waterjet, "Waterjet"),
            (self.wire_edm, "Wire EDM"),
            (self.hotend, "Hotend"),
            (self.resin, "Resin"),
        ];
        pairs.into_iter().filter(|(on, _)| *on).map(|(_, name)| name).collect()
    }
}

/// Second line of the machine card. It follows the GUI type and the checked heads.
pub fn machine_card_detail(type_label: &str, heads: &[&str]) -> String {
    if type_label.is_empty() {
        return "Type not set".to_string();
    }
    if heads.is_empty() {
        return type_label.to_string();
    }
    format!("{type_label} · {}", heads.join(", "))
}

/// What a swap-tree node represents. Carriages, heads and tools share this shape.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NodeRole {
    /// A carriage on a rail.
    Carriage,
    /// A head mounted on a carriage or swap entry.
    Head,
    /// A tool mounted on a head or swap entry.
    Tool,
}

/// How a swappable node changes its sub-entry.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SwapMethod {
    /// The user changes it by hand.
    Manual,
    /// A named changer. The name starts empty.
    Named(String),
}

/// One allowed sub-entry under a swappable node. Offsets start blank.
#[derive(Debug, Clone, PartialEq)]
pub struct SwapEntry {
    /// Entry name.
    pub name: String,
    /// Offset X, millimetres. Blank until typed.
    pub offset_x: Option<f64>,
    /// Offset Y, millimetres. Blank until typed.
    pub offset_y: Option<f64>,
    /// Offset Z, millimetres. Blank until typed.
    pub offset_z: Option<f64>,
    /// Node mounted in this entry, when one has been added.
    pub child: Option<Box<SwapNode>>,
    /// Hidden after a confirmed remove. Not deleted.
    pub inactive: bool,
}

/// A carriage, head or tool in the swap tree.
#[derive(Debug, Clone, PartialEq)]
pub struct SwapNode {
    /// Display name.
    pub name: String,
    /// Carriage, head or tool.
    pub role: NodeRole,
    /// Heads this carriage can mount. Empty means the machine head set.
    pub carriage_heads: HeadSet,
    /// When true, this node is one nesting level and may hold sub-entries.
    pub swappable: bool,
    /// Swap method. Used only when `swappable` is true.
    pub method: SwapMethod,
    /// Allowed sub-entries. Only swappable nodes use these.
    pub entries: Vec<SwapEntry>,
    /// Children that are mounted directly, not through a swap entry.
    pub fixed_children: Vec<SwapNode>,
    /// Hidden after a confirmed remove. Not deleted.
    pub inactive: bool,
}

impl SwapNode {
    /// A node that is not swappable and has no children.
    pub fn plain(name: impl Into<String>, role: NodeRole) -> Self {
        Self {
            name: name.into(),
            role,
            carriage_heads: HeadSet::default(),
            swappable: false,
            method: SwapMethod::Manual,
            entries: Vec::new(),
            fixed_children: Vec::new(),
            inactive: false,
        }
    }
}

/// Sum of offsets along one branch, in millimetres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BranchOffset {
    /// X, millimetres.
    pub x: f64,
    /// Y, millimetres.
    pub y: f64,
    /// Z, millimetres.
    pub z: f64,
}

impl BranchOffset {
    /// Zero offset.
    pub const fn zero() -> Self {
        Self { x: 0.0, y: 0.0, z: 0.0 }
    }
}

/// The swap forest plus the nesting checkbox.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SwapTree {
    /// Top-level nodes, usually carriages.
    pub roots: Vec<SwapNode>,
    /// When true, nesting may pass 2, up to the firm cap of 4.
    pub allow_deeper: bool,
}

/// Carriages that share a rail. Spacing starts blank.
#[derive(Debug, Clone, PartialEq)]
pub struct SharedRail {
    /// Rail name.
    pub name: String,
    /// Carriage names on this rail.
    pub carriages: Vec<String>,
    /// Minimum spacing, millimetres. Blank until typed.
    pub min_spacing: Option<f64>,
}

/// Material switching. Not a nesting level.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct MaterialSystem {
    /// The section is in use.
    pub enabled: bool,
    /// System type text. Blank until typed.
    pub system_type: String,
    /// Head this system feeds. Blank until typed.
    pub feeds_head: String,
    /// Slot count. Blank until typed.
    pub slot_count: Option<u32>,
    /// Unload step. Blank until typed.
    pub unload: String,
    /// Cut step. Blank until typed.
    pub cut: String,
    /// Load step. Blank until typed.
    pub load: String,
    /// Purge step. Blank until typed.
    pub purge: String,
    /// Triggers. Blank until typed.
    pub triggers: String,
    /// Checks. Blank until typed.
    pub checks: String,
}

/// Generic tool changer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ChangerKind {
    /// Indexed turret.
    #[default]
    Turret,
    /// Carousel or umbrella.
    Carousel,
    /// Side-mount arm.
    SideMountArm,
    /// Rack.
    Rack,
    /// The whole head is exchanged.
    HeadSwap,
    /// The user changes the tool. Uses manual slot count.
    Manual,
    /// A user-described changer.
    Custom,
}

impl ChangerKind {
    /// Dropdown label.
    pub const fn label(self) -> &'static str {
        match self {
            ChangerKind::Turret => "Turret",
            ChangerKind::Carousel => "Carousel / umbrella",
            ChangerKind::SideMountArm => "Side-mount arm",
            ChangerKind::Rack => "Rack",
            ChangerKind::HeadSwap => "Head swap",
            ChangerKind::Manual => "Manual",
            ChangerKind::Custom => "Custom",
        }
    }

    /// All kinds, in dropdown order.
    pub const fn all() -> [ChangerKind; 7] {
        [
            ChangerKind::Turret,
            ChangerKind::Carousel,
            ChangerKind::SideMountArm,
            ChangerKind::Rack,
            ChangerKind::HeadSwap,
            ChangerKind::Manual,
            ChangerKind::Custom,
        ]
    }
}

/// Pocket numbering style.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PocketMode {
    /// The tool stays in one pocket.
    #[default]
    Fixed,
    /// The changer may store the tool in any pocket.
    Random,
}

/// Tool changer settings. Limits start blank.
#[derive(Debug, Clone, PartialEq)]
pub struct ToolChanger {
    /// A changer is configured.
    pub enabled: bool,
    /// Changer type.
    pub kind: ChangerKind,
    /// Capacity. Blank until typed. Unused for Manual, which uses `manual_slots`.
    pub capacity: Option<u32>,
    /// Fixed or random pockets.
    pub pocket_mode: PocketMode,
    /// Maximum tool diameter, millimetres. Blank until typed.
    pub max_diameter: Option<f64>,
    /// Maximum tool length, millimetres. Blank until typed.
    pub max_length: Option<f64>,
    /// Maximum tool weight. Blank until typed. The unit is whatever the user typed beside it.
    pub max_weight: Option<f64>,
    /// Minimum clearance the changer requires, millimetres. Blank until typed.
    pub min_clearance: Option<f64>,
    /// Adjacent pockets a large tool occupies. Blank until typed.
    pub large_tool_adjacent: Option<u32>,
    /// Change command style text. Blank until typed.
    pub change_command: String,
    /// Conditions that must be true before a change. Blank until typed.
    pub before_change: String,
    /// Triggers. Blank until typed.
    pub triggers: String,
    /// Manual tool slots. Blank until typed. Used when `kind` is Manual.
    pub manual_slots: Option<u32>,
}

impl Default for ToolChanger {
    fn default() -> Self {
        Self {
            enabled: false,
            kind: ChangerKind::Turret,
            capacity: None,
            pocket_mode: PocketMode::Fixed,
            max_diameter: None,
            max_length: None,
            max_weight: None,
            min_clearance: None,
            large_tool_adjacent: None,
            change_command: String::new(),
            before_change: String::new(),
            triggers: String::new(),
            manual_slots: None,
        }
    }
}

/// Per-tool swap notes. These may add caution. They cannot raise changer limits.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SwapOverride {
    /// Approach description. Blank until typed.
    pub approach: String,
    /// Orient description. Blank until typed.
    pub orient: String,
    /// Coolant note. Blank until typed.
    pub coolant: String,
    /// Speed note. This is caution text, not a limit increase.
    pub speed_note: String,
    /// Clearance, millimetres. Blank uses the changer minimum. A smaller value is refused.
    pub clearance: Option<f64>,
    /// Steps after the change. Blank until typed.
    pub after_change: String,
    /// The changer must not run this tool unattended.
    pub manual_only: bool,
    /// The tool needs the large-tool pocket rule. This does not raise the size limit.
    pub large_tool: bool,
    /// Tool diameter used against the changer maximum. Blank until typed.
    pub diameter: Option<f64>,
    /// Tool length used against the changer maximum. Blank until typed.
    pub length: Option<f64>,
    /// Tool weight used against the changer maximum. Blank until typed.
    pub weight: Option<f64>,
}

/// Full machine setup model. Every limit starts blank.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MachineModel {
    /// None until the user picks a type.
    pub kind: Option<MachineKind>,
    /// Axes named by the user. Shown for Custom. Hidden, not deleted, for other types.
    pub custom_axes: Vec<String>,
    /// Checked heads.
    pub heads: HeadSet,
    /// Hotend maximum temperature. Blank until typed.
    pub hotend_max_c: Option<f64>,
    /// Laser rated power. Blank until typed.
    pub laser_rated_power: Option<f64>,
    /// Swap tree.
    pub tree: SwapTree,
    /// Shared rails.
    pub rails: Vec<SharedRail>,
    /// Material switching section.
    pub material_system: MaterialSystem,
    /// Tool changer.
    pub changer: ToolChanger,
}

impl MachineModel {
    /// Axis names for the current type. Custom uses `custom_axes`, which starts empty.
    pub fn axes(&self) -> Vec<String> {
        match self.kind {
            Some(MachineKind::Custom) | None => self.custom_axes.iter().filter(|axis| !axis.trim().is_empty()).cloned().collect(),
            Some(kind) => kind.convention_axes(),
        }
    }

    /// True when any active node is swappable.
    pub fn any_swappable(&self) -> bool {
        self.tree.roots.iter().any(node_swappable)
    }

    /// Active carriages in the tree.
    pub fn carriage_count(&self) -> usize {
        self.tree.roots.iter().map(count_carriages).sum()
    }

    /// Active sub-entries on swappable nodes.
    pub fn swappable_entry_count(&self) -> usize {
        self.tree.roots.iter().map(count_entries).sum()
    }

    /// More than one tool is allowed.
    pub fn multi_tool(&self) -> bool {
        self.any_swappable() || self.carriage_count() >= 2 || self.material_system.enabled || self.changer.enabled
    }

    /// How many tool rows the machine settings describe.
    pub fn planned_row_count(&self) -> Result<usize, String> {
        if !self.multi_tool() {
            return Ok(1);
        }
        if self.changer.enabled {
            return self.changer_slots();
        }
        let mut count = 1usize;
        let carriages = self.carriage_count();
        if carriages >= 2 {
            count = carriages;
        }
        let entries = self.swappable_entry_count();
        if entries > count {
            count = entries;
        }
        if self.material_system.enabled && !self.any_swappable() && carriages < 2 {
            let slots = self.material_system.slot_count.ok_or_else(|| "material slot count is blank".to_string())?;
            if slots == 0 {
                return Err("material slot count is blank".to_string());
            }
            count = usize::try_from(slots).unwrap_or(usize::MAX);
        }
        if count == 0 {
            return Err("swappable node has no sub-entries".to_string());
        }
        Ok(count)
    }

    pub(crate) fn changer_slots(&self) -> Result<usize, String> {
        let slots = if self.changer.kind == ChangerKind::Manual { self.changer.manual_slots } else { self.changer.capacity };
        match slots {
            Some(value) if value > 0 => usize::try_from(value).map_err(|_| "changer capacity is blank".to_string()),
            _ => Err("changer capacity is blank".to_string()),
        }
    }
}

/// Deepest chain of active swappable nodes. Other nodes do not add a level.
pub fn nesting_depth(tree: &SwapTree) -> usize {
    tree.roots.iter().filter(|node| !node.inactive).map(node_depth).max().unwrap_or(0)
}

/// Cap for this tree: 2, or 4 when deeper nesting is allowed.
pub fn depth_cap(tree: &SwapTree) -> usize {
    if tree.allow_deeper { FIRM_DEPTH_CAP } else { DEFAULT_DEPTH_CAP }
}

/// Refuse when the tree is deeper than its cap, and always when it is deeper than 4.
pub fn depth_refusal(tree: &SwapTree) -> Option<String> {
    let depth = nesting_depth(tree);
    if depth > FIRM_DEPTH_CAP {
        return Some(format!("nesting depth {depth} is past the limit of {FIRM_DEPTH_CAP}"));
    }
    let cap = depth_cap(tree);
    if depth > cap {
        return Some(format!("nesting depth {depth} is past the cap of {cap}; turn on Allow deeper nesting"));
    }
    None
}

/// Add offsets along `entry_path`. Each index picks a sub-entry of the next swappable node.
///
/// A blank offset on that branch is a refusal. Non-swappable nodes add nothing and do not consume an index.
pub fn accumulate_offsets(node: &SwapNode, entry_path: &[usize]) -> Result<BranchOffset, String> {
    walk_offsets(node, entry_path, BranchOffset::zero())
}

/// Blank minimum spacing with two or more carriages refuses. A filled value is accepted by this stub.
pub fn carriage_spacing_refusal(rail: &SharedRail) -> Option<String> {
    if rail.carriages.len() >= 2 && rail.min_spacing.is_none() { Some(format!("minimum spacing on rail {} is blank", rail.name)) } else { None }
}

/// Refuse a tool that exceeds a changer limit or undercuts its clearance.
///
/// A large-tool flag or a manual-only flag does not raise those limits.
pub fn override_refusal(changer: &ToolChanger, tool: &SwapOverride) -> Option<String> {
    if !changer.enabled {
        return None;
    }
    if let (Some(limit), Some(value)) = (changer.max_diameter, tool.diameter)
        && value > limit
    {
        return Some("tool diameter is above the changer maximum".to_string());
    }
    if let (Some(limit), Some(value)) = (changer.max_length, tool.length)
        && value > limit
    {
        return Some("tool length is above the changer maximum".to_string());
    }
    if let (Some(limit), Some(value)) = (changer.max_weight, tool.weight)
        && value > limit
    {
        return Some("tool weight is above the changer maximum".to_string());
    }
    if let (Some(limit), Some(value)) = (changer.min_clearance, tool.clearance)
        && value < limit
    {
        return Some("tool clearance is below the changer minimum".to_string());
    }
    None
}

/// Reasons the machine model itself is not ready. Setup text fields are checked separately.
pub fn model_refusals(model: &MachineModel) -> Vec<String> {
    let mut reasons = Vec::new();
    if let Some(reason) = depth_refusal(&model.tree) {
        reasons.push(reason);
    }
    for rail in &model.rails {
        if let Some(reason) = carriage_spacing_refusal(rail) {
            reasons.push(reason);
        }
    }
    if model.heads.hotend && model.hotend_max_c.is_none() {
        reasons.push("hotend maximum temperature is blank".to_string());
    }
    if model.heads.laser && model.laser_rated_power.is_none() {
        reasons.push("laser rated power is blank".to_string());
    }
    if model.changer.enabled {
        if model.changer_slots().is_err() {
            reasons.push("changer capacity is blank".to_string());
        }
        if model.changer.max_diameter.is_none() {
            reasons.push("changer maximum diameter is blank".to_string());
        }
        if model.changer.max_length.is_none() {
            reasons.push("changer maximum length is blank".to_string());
        }
        if model.changer.max_weight.is_none() {
            reasons.push("changer maximum weight is blank".to_string());
        }
    }
    if model.material_system.enabled {
        if model.material_system.system_type.trim().is_empty() {
            reasons.push("material system type is blank".to_string());
        }
        if model.material_system.feeds_head.trim().is_empty() {
            reasons.push("material system head is blank".to_string());
        }
        if model.material_system.slot_count.is_none() {
            reasons.push("material slot count is blank".to_string());
        }
        for (label, value) in [
            ("unload", model.material_system.unload.as_str()),
            ("cut", model.material_system.cut.as_str()),
            ("load", model.material_system.load.as_str()),
            ("purge", model.material_system.purge.as_str()),
        ] {
            if value.trim().is_empty() {
                reasons.push(format!("material change {label} is blank"));
            }
        }
    }
    reasons
}

/// Compare a process temperature or laser power with the head limit.
pub fn process_limit_refusal(model: &MachineModel, hotend_temp_c: Option<f64>, laser_power: Option<f64>) -> Option<String> {
    if let Some(temp) = hotend_temp_c {
        match model.hotend_max_c {
            Some(limit) if temp > limit => return Some("hotend temperature is above the head limit".to_string()),
            None if model.heads.hotend => return Some("hotend maximum temperature is blank".to_string()),
            _ => {}
        }
    }
    if let Some(power) = laser_power {
        match model.laser_rated_power {
            Some(limit) if power > limit => return Some("laser power is above the rated limit".to_string()),
            None if model.heads.laser => return Some("laser rated power is blank".to_string()),
            _ => {}
        }
    }
    None
}

fn walk_offsets(node: &SwapNode, path: &[usize], acc: BranchOffset) -> Result<BranchOffset, String> {
    if node.inactive {
        return Err("that branch is inactive".to_string());
    }
    if node.swappable {
        let Some((index, rest)) = path.split_first() else {
            return Ok(acc);
        };
        let entry = node.entries.iter().filter(|entry| !entry.inactive).nth(*index).ok_or_else(|| "no such sub-entry".to_string())?;
        let x = entry.offset_x.ok_or_else(|| "offset X is blank".to_string())?;
        let y = entry.offset_y.ok_or_else(|| "offset Y is blank".to_string())?;
        let z = entry.offset_z.ok_or_else(|| "offset Z is blank".to_string())?;
        let next = BranchOffset { x: acc.x + x, y: acc.y + y, z: acc.z + z };
        if let Some(child) = &entry.child {
            return walk_offsets(child, rest, next);
        }
        if rest.is_empty() { Ok(next) } else { Err("path continues past a leaf".to_string()) }
    } else if let Some(child) = node.fixed_children.iter().find(|child| !child.inactive) {
        walk_offsets(child, path, acc)
    } else if path.is_empty() {
        Ok(acc)
    } else {
        Err("path continues past a leaf".to_string())
    }
}

fn node_depth(node: &SwapNode) -> usize {
    if node.inactive {
        return 0;
    }
    let here = usize::from(node.swappable);
    let nested = node
        .entries
        .iter()
        .filter(|entry| !entry.inactive)
        .filter_map(|entry| entry.child.as_deref())
        .chain(node.fixed_children.iter().filter(|child| !child.inactive))
        .map(node_depth)
        .max()
        .unwrap_or(0);
    here + nested
}

fn node_swappable(node: &SwapNode) -> bool {
    if node.inactive {
        return false;
    }
    if node.swappable {
        return true;
    }
    node.entries.iter().filter_map(|entry| entry.child.as_deref()).any(node_swappable) || node.fixed_children.iter().any(node_swappable)
}

fn count_carriages(node: &SwapNode) -> usize {
    if node.inactive {
        return 0;
    }
    let here = usize::from(node.role == NodeRole::Carriage);
    let nested = node
        .entries
        .iter()
        .filter(|entry| !entry.inactive)
        .filter_map(|entry| entry.child.as_deref())
        .chain(node.fixed_children.iter())
        .map(count_carriages)
        .sum::<usize>();
    here + nested
}

fn count_entries(node: &SwapNode) -> usize {
    if node.inactive {
        return 0;
    }
    let here = if node.swappable { node.entries.iter().filter(|entry| !entry.inactive).count() } else { 0 };
    let nested = node
        .entries
        .iter()
        .filter(|entry| !entry.inactive)
        .filter_map(|entry| entry.child.as_deref())
        .chain(node.fixed_children.iter())
        .map(count_entries)
        .sum::<usize>();
    here + nested
}

#[cfg(test)]
mod tests {
    use super::*;

    fn swappable(name: &str, role: NodeRole, entries: Vec<SwapEntry>) -> SwapNode {
        let mut node = SwapNode::plain(name, role);
        node.swappable = true;
        node.entries = entries;
        node
    }

    #[test]
    fn machine_card_follows_the_gui_type_and_checked_heads() {
        assert_eq!(machine_card_detail("", &[]), "Type not set");
        assert_eq!(machine_card_detail("Printer", &[]), "Printer");
        let heads = HeadSet { hotend: true, ..HeadSet::default() };
        assert_eq!(machine_card_detail("Printer", &heads.checked_labels()), "Printer · Hotend");
    }

    fn entry(name: &str, offset: Option<(f64, f64, f64)>, child: Option<SwapNode>) -> SwapEntry {
        SwapEntry {
            name: name.to_string(),
            offset_x: offset.map(|value| value.0),
            offset_y: offset.map(|value| value.1),
            offset_z: offset.map(|value| value.2),
            child: child.map(Box::new),
            inactive: false,
        }
    }

    #[test]
    fn type_sets_axis_conventions_and_custom_starts_empty() {
        assert_eq!(MachineKind::GantryMill.convention_axes(), vec!["X", "Y", "Z"]);
        assert_eq!(MachineKind::Lathe.convention_axes(), vec!["Z", "X", "C"]);
        assert_eq!(MachineKind::MillTurn.convention_axes(), vec!["X", "Y", "Z", "C"]);
        assert_eq!(MachineKind::Printer.convention_axes(), vec!["X", "Y", "Z", "E"]);
        assert_eq!(MachineKind::Resin.convention_axes(), vec!["Z"]);
        let mut model = MachineModel::default();
        assert!(model.axes().is_empty());
        model.kind = Some(MachineKind::Custom);
        model.custom_axes = vec!["U".to_string(), "V".to_string()];
        assert_eq!(model.axes(), vec!["U", "V"]);
        model.kind = Some(MachineKind::Lathe);
        assert_eq!(model.axes(), vec!["Z", "X", "C"]);
        assert_eq!(model.custom_axes, vec!["U", "V"]);
    }

    #[test]
    fn nesting_cap_ignores_non_swappable_nodes_and_stops_at_four() {
        let leaf = swappable("tool", NodeRole::Tool, vec![entry("a", Some((0.0, 0.0, 0.0)), None)]);
        let mid = swappable("head", NodeRole::Head, vec![entry("b", Some((0.0, 0.0, 0.0)), Some(leaf))]);
        let mut plain = SwapNode::plain("block", NodeRole::Head);
        plain.fixed_children = vec![mid];
        let root = swappable("carriage", NodeRole::Carriage, vec![entry("c", Some((0.0, 0.0, 0.0)), Some(plain))]);
        let mut tree = SwapTree { roots: vec![root], allow_deeper: false };
        assert_eq!(nesting_depth(&tree), 3);
        assert!(depth_refusal(&tree).is_some());
        tree.allow_deeper = true;
        assert_eq!(depth_cap(&tree), 4);
        assert!(depth_refusal(&tree).is_none());

        let mut deep = SwapNode::plain("n4", NodeRole::Tool);
        deep.swappable = true;
        for (name, role) in [("n3", NodeRole::Tool), ("n2", NodeRole::Head), ("n1", NodeRole::Carriage), ("n0", NodeRole::Carriage)] {
            let child = deep;
            deep = swappable(name, role, vec![entry("e", Some((0.0, 0.0, 0.0)), Some(child))]);
        }
        let too_deep = SwapTree { roots: vec![deep], allow_deeper: true };
        assert_eq!(nesting_depth(&too_deep), 5);
        let reason = depth_refusal(&too_deep).unwrap_or_default();
        assert!(reason.contains("4"));
    }

    #[test]
    fn offsets_add_along_the_branch_and_blank_offsets_refuse() {
        let tool = swappable("tool", NodeRole::Tool, vec![entry("bit", Some((0.0, 0.0, 3.0)), None)]);
        let head = swappable("head", NodeRole::Head, vec![entry("mount", Some((0.0, 2.0, 0.0)), Some(tool))]);
        let mut fixed = SwapNode::plain("plate", NodeRole::Head);
        fixed.fixed_children = vec![head];
        let carriage = swappable("carriage", NodeRole::Carriage, vec![entry("slot", Some((1.0, 0.0, 0.0)), Some(fixed))]);
        let offset = accumulate_offsets(&carriage, &[0, 0, 0]).unwrap_or(BranchOffset { x: -1.0, y: -1.0, z: -1.0 });
        assert!((offset.x - 1.0).abs() < 1e-9);
        assert!((offset.y - 2.0).abs() < 1e-9);
        assert!((offset.z - 3.0).abs() < 1e-9);

        let blank = swappable("carriage", NodeRole::Carriage, vec![entry("slot", None, None)]);
        let err = accumulate_offsets(&blank, &[0]);
        assert!(err.is_err());
    }

    #[test]
    fn shared_rail_without_spacing_refuses_when_two_carriages_share_it() {
        let one = SharedRail { name: "rail".to_string(), carriages: vec!["a".to_string()], min_spacing: None };
        assert!(carriage_spacing_refusal(&one).is_none());
        let two = SharedRail { name: "rail".to_string(), carriages: vec!["a".to_string(), "b".to_string()], min_spacing: None };
        assert!(carriage_spacing_refusal(&two).is_some());
        let filled = SharedRail { name: "rail".to_string(), carriages: vec!["a".to_string(), "b".to_string()], min_spacing: Some(20.0) };
        assert!(carriage_spacing_refusal(&filled).is_none());
    }

    #[test]
    fn single_tool_until_a_multi_tool_system_is_on() {
        let mut model = MachineModel::default();
        assert!(!model.multi_tool());
        assert_eq!(model.planned_row_count().unwrap_or(0), 1);
        model.changer.enabled = true;
        model.changer.kind = ChangerKind::Manual;
        assert!(model.planned_row_count().is_err());
        model.changer.manual_slots = Some(6);
        assert_eq!(model.planned_row_count().unwrap_or(0), 6);
        model.changer.enabled = false;
        model.material_system.enabled = true;
        assert!(model.planned_row_count().is_err());
        model.material_system.slot_count = Some(4);
        assert_eq!(model.planned_row_count().unwrap_or(0), 4);
    }

    #[test]
    fn overrides_cannot_relax_changer_limits() {
        let changer = ToolChanger {
            enabled: true,
            max_diameter: Some(8.0),
            max_length: Some(50.0),
            max_weight: Some(2.0),
            min_clearance: Some(5.0),
            ..ToolChanger::default()
        };
        let mut tool = SwapOverride {
            diameter: Some(8.0),
            length: Some(50.0),
            weight: Some(2.0),
            clearance: Some(5.0),
            large_tool: true,
            ..SwapOverride::default()
        };
        assert!(override_refusal(&changer, &tool).is_none());
        tool.diameter = Some(8.1);
        assert!(override_refusal(&changer, &tool).unwrap_or_default().contains("diameter"));
        tool.diameter = Some(8.0);
        tool.clearance = Some(4.0);
        assert!(override_refusal(&changer, &tool).unwrap_or_default().contains("clearance"));
    }

    #[test]
    fn a_process_value_above_a_head_limit_refuses() {
        let mut model = MachineModel::default();
        model.heads.hotend = true;
        model.heads.laser = true;
        assert!(process_limit_refusal(&model, Some(200.0), None).unwrap_or_default().contains("blank"));
        model.hotend_max_c = Some(180.0);
        model.laser_rated_power = Some(10.0);
        assert!(process_limit_refusal(&model, Some(200.0), Some(5.0)).unwrap_or_default().contains("temperature"));
        assert!(process_limit_refusal(&model, Some(170.0), Some(11.0)).unwrap_or_default().contains("laser"));
        assert!(process_limit_refusal(&model, Some(170.0), Some(10.0)).is_none());
    }
}
