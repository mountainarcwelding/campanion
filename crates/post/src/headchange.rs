//! Machine values for a head change on a multi-head machine.
//!
//! A post with `head_change` writes every [`campanion_ir::Event::HeadChange`] as: process and
//! coolant off, a machine-coordinate retract to the outgoing head's `retract_z`, the incoming
//! head's corridor waypoints, the outgoing head's park lines, the incoming head's activate
//! lines, then the incoming head's offset lines. The next move is a rapid in X and Y at the
//! retract height, then a separate rapid that lowers Z.
//!
//! Every value and line comes from the user's machine profile. CAMpanion writes the park,
//! activate and offset lines exactly as entered and never computes an offset. A head the
//! program changes to must have at least one offset line.
//!
//! - `retract_z` is a machine Z (`G53`). `None` writes machine Z0, which is the top of travel on
//!   a controller whose Z axis homes at the top. A machine whose Z home is not the top must set it.
//! - `corridor` is a list of machine X Y points (`G53`), written in order at the retract height.

use std::collections::BTreeMap;

use crate::def::{HEAD_CHANGE_BEGIN, HEAD_CHANGE_END};
use crate::error::{Result, invalid};

/// Longest user line accepted, in characters.
const MAX_LINE: usize = 200;
/// Most lines in one list.
const MAX_LINES: usize = 64;

/// One head's user values.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HeadSetup {
    /// Machine Z for the retract when this head hands over, millimetres. `None` writes machine Z0.
    pub retract_z: Option<f64>,
    /// Machine X Y points written in order when changing to this head, millimetres.
    pub corridor: Vec<[f64; 2]>,
    /// Lines written when this head is put away.
    pub park: Vec<String>,
    /// Lines written when this head takes over.
    pub activate: Vec<String>,
    /// Lines that apply this head's offset. Required for a head the program changes to.
    pub offset: Vec<String>,
}

/// User values for every head a program may change to, by head id.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HeadChangeSetup {
    /// Head setups by head id.
    pub heads: BTreeMap<String, HeadSetup>,
}

impl HeadChangeSetup {
    /// Refuse non-finite numbers and lines that are empty, too long, hold control characters,
    /// are a tape mark, or would be read as a head-change marker.
    pub fn check(&self) -> Result<()> {
        for (id, head) in &self.heads {
            if let Some(z) = head.retract_z
                && !z.is_finite()
            {
                return Err(invalid(format!("head `{id}`: head_change retract_z must be finite")));
            }
            for point in &head.corridor {
                if !(point[0].is_finite() && point[1].is_finite()) {
                    return Err(invalid(format!("head `{id}`: corridor points must be finite")));
                }
            }
            if head.corridor.len() > MAX_LINES {
                return Err(invalid(format!("head `{id}`: corridor has more than {MAX_LINES} points")));
            }
            for (name, lines) in [("park", &head.park), ("activate", &head.activate), ("offset", &head.offset)] {
                check_lines(id, name, lines)?;
            }
        }
        Ok(())
    }

    /// The setup for head `id`.
    #[must_use]
    pub fn head(&self, id: &str) -> Option<&HeadSetup> {
        self.heads.get(id)
    }
}

/// Check one list of user lines.
pub fn check_lines(head: &str, name: &str, lines: &[String]) -> Result<()> {
    if lines.len() > MAX_LINES {
        return Err(invalid(format!("head `{head}`: head_change {name} has more than {MAX_LINES} lines")));
    }
    for line in lines {
        let text = line.trim();
        if text.is_empty() {
            return Err(invalid(format!("head `{head}`: head_change {name} has an empty line")));
        }
        if text.chars().count() > MAX_LINE {
            return Err(invalid(format!("head `{head}`: head_change {name} line is longer than {MAX_LINE} characters")));
        }
        if text.chars().any(char::is_control) {
            return Err(invalid(format!("head `{head}`: head_change {name} line has a control character")));
        }
        if text == "%" {
            return Err(invalid(format!("head `{head}`: head_change {name} cannot hold the tape mark %")));
        }
        if text.contains(HEAD_CHANGE_END) || text.contains(HEAD_CHANGE_BEGIN.trim_end()) {
            return Err(invalid(format!("head `{head}`: head_change {name} cannot contain the text `HEAD CHANGE`")));
        }
    }
    Ok(())
}
