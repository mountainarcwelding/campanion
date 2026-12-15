//! Tool-row numbers. Rows are computed from the machine. Numbers are retired, not reused, until an explicit renumber.

use std::collections::BTreeSet;

use crate::machine_model::MachineModel;
use crate::tool_editor::ToolEditor;

/// Confirm copy for Reset.
pub const RESET_CONFIRM: &str = "Clear this machine's tool table?";
/// Confirm copy for Renumber.
pub const RENUMBER_CONFIRM: &str = "Renumber the active tools? Retired numbers will be reused.";

/// One tool row. Inactive rows stay stored and are hidden.
#[derive(Debug, Clone, PartialEq)]
pub struct ToolRow {
    /// Stable number. On a changer this is the pocket number.
    pub number: u32,
    /// Editor for this row.
    pub editor: ToolEditor,
    /// False after retire or reset of a row that is no longer in the plan. The row is not deleted.
    pub active: bool,
}

impl ToolRow {
    /// `Tool N: Name`, or `Tool N` when the name is blank.
    pub fn label(&self) -> String {
        let name = self.editor.name.trim();
        if name.is_empty() { format!("Tool {}", self.number) } else { format!("Tool {}: {name}", self.number) }
    }
}

/// The table for one machine.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ToolTableState {
    /// Every row ever created, including hidden ones.
    pub rows: Vec<ToolRow>,
    /// Numbers that must not be assigned again until an explicit renumber.
    pub retired: BTreeSet<u32>,
}

impl ToolTableState {
    /// Active rows, in number order.
    pub fn visible(&self) -> Vec<&ToolRow> {
        let mut rows: Vec<&ToolRow> = self.rows.iter().filter(|row| row.active).collect();
        rows.sort_by_key(|row| row.number);
        rows
    }

    /// Rebuild active rows from `model`. Extra rows become inactive. Nothing is removed.
    pub fn sync(&mut self, model: &MachineModel) -> Result<(), String> {
        let numbers = planned_numbers(model, &self.retired)?;
        if numbers.iter().collect::<BTreeSet<_>>().len() != numbers.len() {
            return Err("duplicate tool numbers".to_string());
        }
        for number in &numbers {
            if self.retired.contains(number) {
                return Err(format!("tool number {number} is retired"));
            }
        }
        for row in &mut self.rows {
            if row.active && !numbers.contains(&row.number) {
                row.active = false;
                self.retired.insert(row.number);
            }
        }
        for number in numbers {
            if let Some(row) = self.rows.iter_mut().find(|row| row.number == number) {
                row.active = true;
                self.retired.remove(&number);
            } else {
                self.rows.push(ToolRow { number, editor: ToolEditor::default(), active: true });
            }
        }
        self.refuse_duplicate_active()
    }

    /// Assign `number` to the active row that currently has `from`. Refuses duplicates and retired numbers.
    pub fn assign_number(&mut self, from: u32, number: u32) -> Result<(), String> {
        if self.retired.contains(&number) && self.rows.iter().any(|row| row.active && row.number == from && from != number) {
            return Err(format!("tool number {number} is retired"));
        }
        if self.rows.iter().any(|row| row.active && row.number == number && row.number != from) {
            return Err(format!("tool number {number} is already used"));
        }
        let row = self.rows.iter_mut().find(|row| row.active && row.number == from).ok_or_else(|| format!("tool number {from} is not active"))?;
        row.number = number;
        self.refuse_duplicate_active()
    }

    /// Hide `number` and retire it. The row stays in the table.
    pub fn retire(&mut self, number: u32) -> Result<(), String> {
        let row = self.rows.iter_mut().find(|row| row.number == number).ok_or_else(|| format!("tool number {number} is not in the table"))?;
        row.active = false;
        self.retired.insert(number);
        Ok(())
    }

    /// Blank names and fields of active rows. Rows and numbers stay.
    pub fn reset_fields(&mut self) {
        for row in &mut self.rows {
            if row.active {
                row.editor = ToolEditor::default();
            }
        }
    }

    /// Give active rows the numbers 1..n and clear the retired set.
    ///
    /// Refused unless `confirmed` is true. Refused on a changer, whose numbers are pocket numbers.
    pub fn renumber(&mut self, model: &MachineModel, confirmed: bool) -> Result<(), String> {
        if !confirmed {
            return Err("confirmation required".to_string());
        }
        if model.changer.enabled {
            return Err("pocket numbers are fixed and are not renumbered".to_string());
        }
        let mut active: Vec<&mut ToolRow> = self.rows.iter_mut().filter(|row| row.active).collect();
        active.sort_by_key(|row| row.number);
        for (index, row) in active.into_iter().enumerate() {
            let number = u32::try_from(index.saturating_add(1)).unwrap_or(u32::MAX);
            row.number = number;
        }
        self.retired.clear();
        self.refuse_duplicate_active()
    }

    fn refuse_duplicate_active(&self) -> Result<(), String> {
        let mut seen = BTreeSet::new();
        for row in self.rows.iter().filter(|row| row.active) {
            if !seen.insert(row.number) {
                return Err(format!("tool number {} is already used", row.number));
            }
        }
        Ok(())
    }
}

/// Numbers the machine wants, skipping retired numbers except changer pockets that are still in range.
///
/// Changer rows use pocket numbers. A retired pocket is left out. Other tables take the next free numbers.
pub fn planned_numbers(model: &MachineModel, retired: &BTreeSet<u32>) -> Result<Vec<u32>, String> {
    if model.changer.enabled {
        let slots = model.changer_slots()?;
        let mut numbers = Vec::new();
        for pocket in 1..=slots {
            let number = u32::try_from(pocket).unwrap_or(u32::MAX);
            if !retired.contains(&number) {
                numbers.push(number);
            }
        }
        return Ok(numbers);
    }
    let count = model.planned_row_count()?;
    let mut numbers = Vec::new();
    let mut candidate = 1u32;
    while numbers.len() < count {
        if !retired.contains(&candidate) {
            numbers.push(candidate);
        }
        candidate = candidate.saturating_add(1);
        if candidate > 10_000 {
            return Err("tool numbers are exhausted".to_string());
        }
    }
    Ok(numbers)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine_model::{ChangerKind, MachineModel};

    #[test]
    fn a_single_tool_machine_has_one_row_and_retired_numbers_stay_retired() {
        let model = MachineModel::default();
        let mut table = ToolTableState::default();
        table.sync(&model).unwrap_or_default();
        assert_eq!(table.visible().len(), 1);
        assert_eq!(table.visible()[0].number, 1);
        table.retire(1).unwrap_or_default();
        assert!(table.visible().is_empty());
        table.sync(&model).unwrap_or_default();
        assert_eq!(table.visible().len(), 1);
        assert_eq!(table.visible()[0].number, 2);
        assert!(table.retired.contains(&1));
        assert!(table.assign_number(2, 1).is_err());
    }

    #[test]
    fn changer_numbers_are_pockets_and_duplicates_are_refused() {
        let mut model = MachineModel::default();
        model.changer.enabled = true;
        model.changer.kind = ChangerKind::Turret;
        model.changer.capacity = Some(3);
        let mut table = ToolTableState::default();
        table.sync(&model).unwrap_or_default();
        let numbers: Vec<u32> = table.visible().iter().map(|row| row.number).collect();
        assert_eq!(numbers, vec![1, 2, 3]);
        assert!(table.assign_number(1, 2).is_err());
        table.retire(2).unwrap_or_default();
        table.sync(&model).unwrap_or_default();
        let numbers: Vec<u32> = table.visible().iter().map(|row| row.number).collect();
        assert_eq!(numbers, vec![1, 3]);
        assert!(table.renumber(&model, true).unwrap_err().contains("pocket"));
    }

    #[test]
    fn renumber_needs_confirmation_and_then_reuses_retired_numbers() {
        let model = MachineModel::default();
        let mut table = ToolTableState::default();
        table.sync(&model).unwrap_or_default();
        table.retire(1).unwrap_or_default();
        table.sync(&model).unwrap_or_default();
        assert!(table.renumber(&model, false).is_err());
        assert_eq!(table.visible()[0].number, 2);
        table.renumber(&model, true).unwrap_or_default();
        assert_eq!(table.visible()[0].number, 1);
        assert!(table.retired.is_empty());
        let original_name = table.visible()[0].editor.name.clone();
        table.reset_fields();
        assert_eq!(table.visible().len(), 1);
        assert_eq!(table.visible()[0].number, 1);
        assert!(table.visible()[0].editor.name.is_empty());
        assert_eq!(original_name, "");
    }
}
