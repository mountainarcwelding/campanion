//! Machine values for a safe mill tool change.
//!
//! A post with `tool_change_sequence` (the LinuxCNC and Mach posts) writes every tool change as:
//! process and coolant off, a machine-coordinate retract, the change, an optional tool-length
//! probe cycle, the length offset, coolant back on, then a rapid in X and Y followed by a separate
//! rapid that lowers Z. [`ToolChangeSetup`] carries the numbers for that sequence. Every number
//! comes from the user's machine profile or job; nothing here has a shipped default.
//!
//! - `retract_z` is a machine Z (`G53`). `None` writes machine Z0, which is the top of travel on
//!   a controller whose Z axis homes at the top (the usual LinuxCNC and Mach setup). A machine
//!   whose Z home is not the top must set `retract_z`.
//! - [`ToolLength::Controller`]: the controller's own `M6` handling (macro, remap or manual
//!   touch-off) has the length in its tool table; CAMpanion writes only the length offset.
//! - [`ToolLength::Probe`]: CAMpanion writes the post's probe cycle. Each tool needs the
//!   operator's approximate length so the probe can start just above the expected contact.

use std::collections::BTreeMap;

use crate::error::{Result, invalid};

/// How the length offset used after a change is measured.
#[derive(Clone, Debug, Default, PartialEq)]
pub enum ToolLength {
    /// The controller's tool-change handling measures or stores the length. Only `G43 H` is written.
    #[default]
    Controller,
    /// CAMpanion writes the post's probe cycle with these user values.
    Probe(ProbeSetup),
}

/// A fixed tool setter, in machine coordinates (millimetres, `G53`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProbeSetup {
    /// Machine X of the setter.
    pub x: f64,
    /// Machine Y of the setter.
    pub y: f64,
    /// Machine Z of the spindle gauge line when a zero-length tool would trip the setter.
    /// A tool of length `L` trips at `setter_z + L`.
    pub setter_z: f64,
    /// Distance above the expected contact (`setter_z + approximate length`) where the probe move starts. Positive.
    pub clearance: f64,
    /// How far past the expected contact the probe may travel before the controller alarms. Positive.
    pub overtravel: f64,
    /// Probe feed, millimetres per minute. Positive.
    pub feed: f64,
}

/// User values for the safe tool change. [`Default`] is controller length, machine Z0 retract, no dwell.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ToolChangeSetup {
    /// Machine Z for the retract before and after a change, millimetres. `None` writes machine Z0.
    pub retract_z: Option<f64>,
    /// Length measurement.
    pub length: ToolLength,
    /// Dwell after the spindle starts following a change, seconds. `None` writes no dwell.
    pub spin_up_dwell: Option<f64>,
    /// Operator's approximate tool length by tool id, millimetres. Required for every changed tool in probe mode.
    pub approx_lengths: BTreeMap<u32, f64>,
}

impl ToolChangeSetup {
    /// True when nothing differs from the plain default.
    pub fn is_default(&self) -> bool {
        self.retract_z.is_none() && self.length == ToolLength::Controller && self.spin_up_dwell.is_none()
    }

    /// Refuse non-finite or out-of-range values.
    pub fn check(&self) -> Result<()> {
        if let Some(z) = self.retract_z
            && !z.is_finite()
        {
            return Err(invalid("tool change retract_z must be finite"));
        }
        if let Some(dwell) = self.spin_up_dwell
            && !(dwell.is_finite() && dwell > 0.0)
        {
            return Err(invalid("tool change spin_up_dwell must be greater than zero"));
        }
        for (id, length) in &self.approx_lengths {
            if !(length.is_finite() && *length > 0.0) {
                return Err(invalid(format!("tool {id}: approx_length must be greater than zero")));
            }
        }
        if let ToolLength::Probe(probe) = &self.length {
            for (name, value) in [("x", probe.x), ("y", probe.y), ("setter_z", probe.setter_z)] {
                if !value.is_finite() {
                    return Err(invalid(format!("tool length probe {name} must be finite")));
                }
            }
            for (name, value) in [("clearance", probe.clearance), ("overtravel", probe.overtravel), ("feed", probe.feed)] {
                if !(value.is_finite() && value > 0.0) {
                    return Err(invalid(format!("tool length probe {name} must be greater than zero")));
                }
            }
        }
        Ok(())
    }

    /// Machine Z written for the retract: the user value, or machine Z0.
    pub fn retract_or_home(&self) -> f64 {
        self.retract_z.unwrap_or(0.0)
    }
}
