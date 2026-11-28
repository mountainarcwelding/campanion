//! Normal supports under overhangs. Every value comes from the user's [`Support`] settings.
//!
//! Work is done on scan rows in a frame turned to the line direction, from the top layer down.
//! For layer `L` and a row:
//!
//! - needs support: the part on layer `L+1` outside the part on layer `L` grown by
//!   `h(L+1)·tan(overhang angle)`;
//! - carried: (carried from `L+1` ∪ needs support) minus the part on `L` grown by the XY gap plus
//!   half a support bead, so a line's centre stays that far from the part. Support that meets
//!   the part stops there and does not reappear below;
//! - printed: carried minus the part on the `z_gap` layers above and below (the Z gaps);
//! - interface: printed where the part lies `z_gap + 1` to `z_gap + interface_layers` layers up.
//!
//! Support lines run at the support angle (and also at 90° to it for the grid), `spacing` apart;
//! interface lines run at 90° to the support angle, `interface_spacing` apart. Lines on one layer
//! are joined into zigzags whose connectors cross no keep-out edge: the part on the layer grown
//! by the XY gap (line ends sit half a bead further out, so a connector may run along them), and
//! the part within the Z gaps.

use crate::error::Result;
use crate::plan::{PathKind, PrintPath, edge_set, loops_of, rotated_loops, zigzag};
use crate::poly::{self, P2};
use crate::region::offset_island;
use crate::scan::{self, EdgeSet, Spans};
use crate::settings::{SliceSettings, Support, SupportPattern};
use crate::slice::Island;

/// Grow every island by `d` (`d <= 0` returns them unchanged).
fn grow(islands: &[Island], d: f64) -> Result<Vec<Island>> {
    if d <= 0.0 {
        return Ok(islands.to_vec());
    }
    let mut out = Vec::new();
    for island in islands {
        out.extend(offset_island(island, -d)?);
    }
    Ok(out)
}

/// One edge set per island, so overlapping grown islands still union correctly.
fn sets(islands: &[Island], cos: f64, sin: f64) -> Vec<EdgeSet> {
    islands.iter().map(|i| edge_set(&rotated_loops(std::slice::from_ref(i), cos, sin))).collect()
}

fn union_spans(sets: &[EdgeSet], y: f64) -> Spans {
    sets.iter().fold(Vec::new(), |acc, s| scan::union(&acc, &s.spans(y)))
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Want {
    Body,
    Interface,
}

/// Support and interface paths for every layer. `raw` holds each layer's part islands and
/// `heights` each layer's height.
/// `waved` holds each layer's area covered by wave overhangs (may be empty): no support is
/// needed under it.
pub(crate) fn support_paths(
    raw: &[Vec<Island>],
    heights: &[f64],
    s: &SliceSettings,
    sp: &Support,
    waved: &[Vec<Island>],
) -> Result<Vec<Vec<PrintPath>>> {
    let n = raw.len();
    let mut out: Vec<Vec<PrintPath>> = vec![Vec::new(); n];
    if n == 0 {
        return Ok(out);
    }
    let gap = sp.z_gap_layers(s.layer_height);
    let iface = sp.interface_layers as usize;
    let tan = sp.overhang_angle_deg.to_radians().tan();
    let width_at = |l: usize| crate::program::width_of(PathKind::Support, l, s);
    let mut grown: Vec<Vec<Island>> = Vec::with_capacity(n);
    let mut avoid: Vec<Vec<Island>> = Vec::with_capacity(n);
    let mut fence: Vec<Vec<Island>> = Vec::with_capacity(n);
    for (l, islands) in raw.iter().enumerate() {
        let up = heights.get(l + 1).copied().unwrap_or(0.0);
        grown.push(grow(islands, up * tan)?);
        avoid.push(grow(islands, sp.xy_gap + width_at(l) / 2.0)?);
        fence.push(grow(islands, sp.xy_gap)?);
    }
    let mut passes = vec![(sp.angle_deg, sp.spacing, Want::Body)];
    if sp.pattern == SupportPattern::Grid {
        passes.push((sp.angle_deg + 90.0, sp.spacing, Want::Body));
    }
    if iface > 0 {
        passes.push((sp.angle_deg + 90.0, sp.interface_spacing, Want::Interface));
    }
    for (angle_deg, spacing, want) in passes {
        let angle = angle_deg.to_radians();
        let (cos_in, sin_in) = ((-angle).cos(), (-angle).sin());
        let (cos_out, sin_out) = (angle.cos(), angle.sin());
        let part: Vec<EdgeSet> = raw.iter().map(|i| edge_set(&rotated_loops(i, cos_in, sin_in))).collect();
        let grown_sets: Vec<Vec<EdgeSet>> = grown.iter().map(|g| sets(g, cos_in, sin_in)).collect();
        let avoid_sets: Vec<Vec<EdgeSet>> = avoid.iter().map(|a| sets(a, cos_in, sin_in)).collect();
        let waved_sets: Vec<Vec<EdgeSet>> = waved.iter().map(|w| sets(w, cos_in, sin_in)).collect();
        let all: Vec<Vec<P2>> = raw.iter().map(|i| rotated_loops(i, cos_in, sin_in)).flat_map(|v| v.into_iter()).collect();
        let Some(b) = poly::bounds(all.iter().flatten()) else { continue };
        let k0 = (b[1] / spacing).floor() as i64 - 1;
        let k1 = (b[3] / spacing).ceil() as i64 + 1;
        if k1 - k0 > 2_000_000 {
            continue;
        }
        let ys: Vec<f64> = (k0..=k1).map(|k| (k as f64 + 0.5) * spacing).collect();
        let mut carried: Vec<Spans> = vec![Vec::new(); ys.len()];
        let kind = if want == Want::Body { PathKind::Support } else { PathKind::SupportInterface };
        for l in (0..n).rev() {
            let width = width_at(l);
            let mut rows: Vec<(f64, Spans)> = Vec::with_capacity(ys.len());
            let mut any = false;
            for (r, &y) in ys.iter().enumerate() {
                let Some(carry) = carried.get_mut(r) else { continue };
                let need = match (part.get(l + 1), grown_sets.get(l)) {
                    (Some(above), Some(g)) => scan::subtract(&above.spans(y), &union_spans(g, y)),
                    _ => Vec::new(),
                };
                let need = match waved_sets.get(l + 1) {
                    Some(w) if !w.is_empty() => scan::subtract(&need, &union_spans(w, y)),
                    _ => need,
                };
                let avoid_here = avoid_sets.get(l).map(|a| union_spans(a, y)).unwrap_or_default();
                *carry = scan::subtract(&scan::union(carry, &need), &avoid_here);
                if carry.is_empty() {
                    rows.push((y, Vec::new()));
                    continue;
                }
                let mut printed = carry.clone();
                for j in 1..=gap {
                    if let Some(p) = part.get(l + j) {
                        printed = scan::subtract(&printed, &p.spans(y));
                    }
                    if let Some(p) = l.checked_sub(j).and_then(|i| part.get(i)) {
                        printed = scan::subtract(&printed, &p.spans(y));
                    }
                }
                let mut under = Vec::new();
                for j in gap + 1..=gap + iface {
                    if let Some(p) = part.get(l + j) {
                        under = scan::union(&under, &p.spans(y));
                    }
                }
                let interface = scan::intersect(&printed, &under);
                let keep = if want == Want::Body { scan::subtract(&printed, &interface) } else { interface };
                let keep: Spans = keep.into_iter().filter(|(x0, x1)| x1 - x0 >= width).collect();
                any |= !keep.is_empty();
                rows.push((y, keep));
            }
            if !any {
                continue;
            }
            // Connectors may not cross the part grown by the XY gap here, nor the part inside
            // the Z gaps.
            let mut keep_out: Vec<Vec<P2>> = fence.get(l).map(|a| rotated_loops(a, cos_in, sin_in)).unwrap_or_default();
            for j in 1..=gap {
                for i in [l + j, l.wrapping_sub(j)] {
                    if let Some(islands) = raw.get(i) {
                        keep_out.extend(
                            islands
                                .iter()
                                .flat_map(|isl| loops_of(isl).map(|lp| lp.iter().map(|p| poly::rotate(*p, cos_in, sin_in)).collect::<Vec<P2>>())),
                        );
                    }
                }
            }
            let cross = edge_set(&keep_out);
            let Some(slot) = out.get_mut(l) else { continue };
            for chain in zigzag(&rows, spacing, &cross) {
                let points = chain.into_iter().map(|p| poly::rotate(p, cos_out, sin_out)).collect();
                slot.push(PrintPath::new(kind, width, points, false));
            }
        }
    }
    Ok(out)
}
