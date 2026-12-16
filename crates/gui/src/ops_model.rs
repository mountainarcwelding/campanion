//! Ops tab model. It lists work for the equipped heads and refuses blank required fields.
//!
//! Nothing here plans or posts. Required numbers, including FDM roughing flow, start blank.

use crate::machine_model::HeadSet;

/// Hint beside the FDM roughing flow field. The value itself is never filled in.
pub const FDM_ROUGHING_FLOW_HINT: &str = "Set by you; dial in with test prints on your machine.";

/// A process the Tooling head checkboxes can equip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeadProcess {
    /// Spindle milling.
    Mill,
    /// Turning.
    Lathe,
    /// Laser.
    Laser,
    /// Plasma.
    Plasma,
    /// Waterjet.
    Waterjet,
    /// Wire EDM.
    Wire,
    /// Hotend printing.
    Fdm,
}

impl HeadProcess {
    /// Label in Add op and on a timeline block.
    pub const fn label(self) -> &'static str {
        match self {
            HeadProcess::Mill => "Mill",
            HeadProcess::Lathe => "Lathe",
            HeadProcess::Laser => "Laser",
            HeadProcess::Plasma => "Plasma",
            HeadProcess::Waterjet => "Waterjet",
            HeadProcess::Wire => "Wire EDM",
            HeadProcess::Fdm => "FDM",
        }
    }

    /// Op types the existing job file already accepts for this process.
    pub fn kinds(self) -> &'static [(&'static str, &'static str)] {
        match self {
            HeadProcess::Mill => &[("face", "Face"), ("profile", "Profile"), ("pocket", "Pocket"), ("drill", "Drill")],
            HeadProcess::Lathe => &[("profile", "Profile")],
            HeadProcess::Laser => &[("profile", "Cut (profile)"), ("engrave", "Score (engrave)")],
            HeadProcess::Plasma | HeadProcess::Waterjet => &[("profile", "Profile")],
            HeadProcess::Wire => &[("profile", "Profile")],
            HeadProcess::Fdm => &[("print", "Print")],
        }
    }

    /// Layers for FDM, passes for cutting.
    pub const fn count_word(self) -> &'static str {
        if matches!(self, HeadProcess::Fdm) { "layers" } else { "passes" }
    }
}

/// Processes offered by the checked heads, in a stable order.
#[must_use]
pub fn processes_for_heads(heads: HeadSet) -> Vec<HeadProcess> {
    let mut out = Vec::new();
    if heads.spindle {
        out.push(HeadProcess::Mill);
    }
    if heads.turning {
        out.push(HeadProcess::Lathe);
    }
    if heads.laser {
        out.push(HeadProcess::Laser);
    }
    if heads.plasma {
        out.push(HeadProcess::Plasma);
    }
    if heads.waterjet {
        out.push(HeadProcess::Waterjet);
    }
    if heads.wire_edm {
        out.push(HeadProcess::Wire);
    }
    if heads.hotend {
        out.push(HeadProcess::Fdm);
    }
    out
}

/// One operation on the Ops list. Required numbers start empty.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OpsOp {
    /// Display name.
    pub name: String,
    /// Equipped process.
    pub process: HeadProcess,
    /// Job type id.
    pub kind: String,
    /// Part this op belongs to. Empty until a part is chosen.
    pub part_label: String,
    /// Cutting feed. Blank until typed.
    pub cut_feed: String,
    /// Depth or stock thickness text. Blank until typed.
    pub depth: String,
    /// Wall stock to leave. Blank until typed.
    pub stock_wall: String,
    /// Floor stock to leave. Blank until typed.
    pub stock_floor: String,
    /// FDM base layer height. Blank until typed.
    pub layer_height: String,
    /// FDM roughing flow percent. Blank until typed.
    pub flow_percent: String,
}

impl OpsOp {
    /// A new op. Every number, including FDM roughing flow, stays blank.
    #[must_use]
    pub fn new(process: HeadProcess, kind: &str, part_label: &str) -> Self {
        Self {
            name: format!("{} {}", process.label(), kind),
            process,
            kind: kind.to_string(),
            part_label: part_label.to_string(),
            cut_feed: String::new(),
            depth: String::new(),
            stock_wall: String::new(),
            stock_floor: String::new(),
            layer_height: String::new(),
            flow_percent: String::new(),
        }
    }
}

/// One timeline block. `count` is layers or passes and starts blank.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OpsBlock {
    /// Index into [`OpsJob::ops`].
    pub op_index: usize,
    /// Layer or pass count text. Blank until typed.
    pub count: String,
}

/// Op list, blocks, and whether a plan is current.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct OpsJob {
    /// Run order.
    pub ops: Vec<OpsOp>,
    /// Timeline blocks. One per op until the user adds another.
    pub blocks: Vec<OpsBlock>,
    /// Selected op.
    pub selected: Option<usize>,
    /// Process chosen in Add op when the machine has more than one.
    pub picked: Option<HeadProcess>,
    /// True after Plan succeeds.
    pub plan_ready: bool,
    /// True when Parts or Ops changed after Plan.
    pub plan_stale: bool,
}

impl OpsJob {
    /// Append an op and a blank-count block.
    pub fn add_op(&mut self, op: OpsOp) {
        let index = self.ops.len();
        self.ops.push(op);
        self.blocks.push(OpsBlock { op_index: index, count: String::new() });
        self.selected = Some(index);
        self.note_edit();
    }

    /// Move an op. Blocks that point at it move with the index.
    pub fn reorder_op(&mut self, from: usize, to: usize) -> bool {
        if from >= self.ops.len() || to >= self.ops.len() || from == to {
            return false;
        }
        let op = self.ops.remove(from);
        self.ops.insert(to, op);
        for block in &mut self.blocks {
            block.op_index = remap_index(block.op_index, from, to);
        }
        self.selected = Some(to);
        self.note_edit();
        true
    }

    /// Another block for an existing op, so processes can alternate.
    pub fn add_block(&mut self, op_index: usize) -> bool {
        if op_index >= self.ops.len() {
            return false;
        }
        self.blocks.push(OpsBlock { op_index, count: String::new() });
        self.note_edit();
        true
    }

    /// Move a block. A mill block cannot jump ahead of every FDM block.
    pub fn reorder_block(&mut self, from: usize, to: usize) -> Result<(), String> {
        if from >= self.blocks.len() || to >= self.blocks.len() || from == to {
            return Ok(());
        }
        let mut next = self.blocks.clone();
        let block = next.remove(from);
        next.insert(to, block);
        if mill_before_all_fdm(&self.ops, &next) {
            return Err("a mill block cannot move ahead of the layers it finishes".to_string());
        }
        self.blocks = next;
        self.note_edit();
        Ok(())
    }

    /// Mark an existing plan out of date.
    pub fn note_edit(&mut self) {
        if self.plan_ready {
            self.plan_stale = true;
        }
    }

    /// Plan succeeds only when no required field is blank.
    pub fn plan(&mut self) -> Result<(), Vec<String>> {
        let reasons = self.refusals();
        if !reasons.is_empty() {
            return Err(reasons);
        }
        self.plan_ready = true;
        self.plan_stale = false;
        Ok(())
    }

    /// Why Export must refuse this job.
    #[must_use]
    pub fn refusals(&self) -> Vec<String> {
        let mut reasons = Vec::new();
        for (index, op) in self.ops.iter().enumerate() {
            let label = format!("op {} ({})", index + 1, op.name);
            if op.process == HeadProcess::Fdm {
                if op.layer_height.trim().is_empty() {
                    reasons.push(format!("{label}: layer height is blank"));
                }
                if op.flow_percent.trim().is_empty() {
                    reasons.push(format!("{label}: Roughing flow % is not set"));
                }
            } else if op.cut_feed.trim().is_empty() {
                reasons.push(format!("{label}: feed is blank"));
            }
            if op.part_label.trim().is_empty() {
                reasons.push(format!("{label}: no part is selected"));
            }
        }
        for (index, block) in self.blocks.iter().enumerate() {
            if block.count.trim().is_empty() {
                let word = self.ops.get(block.op_index).map(|op| op.process.count_word()).unwrap_or("count");
                reasons.push(format!("block {}: {word} count is blank", index + 1));
            }
        }
        reasons
    }

    /// Export and Run stay closed while a plan is stale.
    #[must_use]
    pub fn blocks_export(&self) -> bool {
        self.plan_ready && self.plan_stale
    }
}

fn remap_index(index: usize, from: usize, to: usize) -> usize {
    if index == from {
        return to;
    }
    if from < to && index > from && index <= to {
        return index - 1;
    }
    if to < from && index >= to && index < from {
        return index + 1;
    }
    index
}

fn mill_before_all_fdm(ops: &[OpsOp], blocks: &[OpsBlock]) -> bool {
    let Some(first_fdm) = blocks.iter().position(|block| ops.get(block.op_index).is_some_and(|op| op.process == HeadProcess::Fdm)) else {
        return false;
    };
    blocks.iter().take(first_fdm).any(|block| ops.get(block.op_index).is_some_and(|op| op.process == HeadProcess::Mill))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn heads(spindle: bool, hotend: bool) -> HeadSet {
        HeadSet { spindle, hotend, ..HeadSet::default() }
    }

    #[test]
    fn add_op_follows_equipped_heads_and_a_single_head_is_one_process() {
        assert!(processes_for_heads(HeadSet::default()).is_empty());
        let only = processes_for_heads(heads(true, false));
        assert_eq!(only, vec![HeadProcess::Mill]);
        let both = processes_for_heads(heads(true, true));
        assert_eq!(both, vec![HeadProcess::Mill, HeadProcess::Fdm]);
    }

    #[test]
    fn fdm_roughing_flow_starts_blank_and_a_typed_value_is_accepted() {
        let op = OpsOp::new(HeadProcess::Fdm, "print", "plate");
        assert!(op.flow_percent.is_empty());
        assert!(op.layer_height.is_empty());
        let mut job = OpsJob::default();
        job.add_op(op);
        job.blocks[0].count = "4".to_string();
        job.ops[0].layer_height = "0.2".to_string();
        let reasons = job.plan().expect_err("blank flow");
        assert!(reasons.iter().any(|line| line.contains("Roughing flow % is not set")), "{reasons:?}");
        assert!(job.ops[0].flow_percent.is_empty());
        assert_ne!(job.ops[0].flow_percent, "0");
        assert_ne!(job.ops[0].flow_percent, "100");
        job.ops[0].flow_percent = "120".to_string();
        assert!(job.plan().is_ok());
        assert_eq!(job.ops[0].flow_percent, "120");
    }

    #[test]
    fn blank_feed_and_blank_block_count_refuse_and_are_not_zero() {
        let mut job = OpsJob::default();
        job.add_op(OpsOp::new(HeadProcess::Mill, "profile", "plate"));
        let reasons = job.plan().expect_err("refuse");
        assert!(reasons.iter().any(|line| line.contains("feed is blank")));
        assert!(reasons.iter().any(|line| line.contains("count is blank")));
        assert!(!reasons.iter().any(|line| line.contains('0')));
        job.ops[0].cut_feed = "100".to_string();
        job.blocks[0].count = "2".to_string();
        assert!(job.plan().is_ok());
        assert!(job.plan_ready);
        assert!(!job.plan_stale);
    }

    #[test]
    fn reorder_and_an_extra_block_can_alternate_until_a_mill_jumps_the_print() {
        let mut job = OpsJob::default();
        job.add_op(OpsOp::new(HeadProcess::Fdm, "print", "plate"));
        job.add_op(OpsOp::new(HeadProcess::Mill, "profile", "plate"));
        let err = job.reorder_block(1, 0).expect_err("order");
        assert!(err.contains("mill block"), "{err}");
        assert_eq!(job.blocks[0].op_index, 0);
        assert!(job.reorder_op(1, 0));
        assert_eq!(job.ops[0].process, HeadProcess::Mill);
        assert!(job.add_block(1));
        assert_eq!(job.blocks.len(), 3);
    }

    #[test]
    fn a_later_edit_makes_the_plan_stale() {
        let mut job = OpsJob::default();
        job.add_op(OpsOp::new(HeadProcess::Mill, "profile", "plate"));
        job.ops[0].cut_feed = "10".to_string();
        job.blocks[0].count = "1".to_string();
        assert!(job.plan().is_ok());
        job.note_edit();
        assert!(job.blocks_export());
    }
}
