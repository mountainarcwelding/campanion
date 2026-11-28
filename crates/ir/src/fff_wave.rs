//! Wave overhang checks for an extruder program (see `campanion-fff`'s `wave` module).
//!
//! Wave fronts are the moves under the `wave_overhang` feature. Before each front piece the
//! program carries a `WAVE_FRONT region=R index=K` comment. Rules, per layer:
//!
//! - **Inside the overhang**: every point of a front is at least `supported_width − tolerance`
//!   from every extrusion centre line of the layer below (fronts do not print over supported
//!   material).
//! - **Spacing**: every point of front `K ≥ 1` is at least `spacing − tolerance` from front
//!   `K − 1` of the same region; points at least `end_margin` along the piece from both of its
//!   ends are at most `spacing + tolerance` from it.
//! - **Start next to earlier material**: front 0 starts within `seed_reach` of the layer below's
//!   extrusions; front `K ≥ 1` starts within `line_width + tolerance` of front `K − 1`.
//! - **Order**: within a layer, a region's front indices never go down, and front `K ≥ 1`
//!   only prints after front `K − 1` of its region; every wave extrusion follows a front comment.
//!
//! Points are taken at the move ends and every `spacing / 2` along each move.

use std::collections::{BTreeMap, HashMap};

use crate::{ClBlock, ClMotion, Event, PrintFeature, Program};

/// Comment before each run of wave fronts.
pub const WAVE_START_COMMENT: &str = "WAVE_OVERHANG_START";
/// Comment after each run of wave fronts.
pub const WAVE_END_COMMENT: &str = "WAVE_OVERHANG_END";
/// Start of the comment naming a front piece: `WAVE_FRONT region=R index=K`.
pub const WAVE_FRONT_COMMENT: &str = "WAVE_FRONT";

/// Wave checks. Lengths in millimetres; all from the user's wave settings except `tolerance`,
/// a geometry tolerance (offset arc chords and loop simplification), not machine data.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FffWaveCheck {
    /// The supported width: fronts stay at least this far from the layer below's centre lines.
    pub supported_width: f64,
    /// Front spacing.
    pub spacing: f64,
    /// Wave bead width.
    pub line_width: f64,
    /// Farthest front 0 may start from the layer below's centre lines.
    pub seed_reach: f64,
    /// Points this far along a piece from its ends are exempt from the upper spacing bound.
    pub end_margin: f64,
    /// Geometry tolerance.
    pub tolerance: f64,
}

impl FffWaveCheck {
    pub(crate) fn is_valid(&self) -> bool {
        let pos = |v: f64| v.is_finite() && v > 0.0;
        let nonneg = |v: f64| v.is_finite() && v >= 0.0;
        nonneg(self.supported_width)
            && pos(self.spacing)
            && pos(self.line_width)
            && pos(self.seed_reach)
            && nonneg(self.end_margin)
            && nonneg(self.tolerance)
    }
}

/// A broken wave rule, found by [`crate::verify_fff`].
#[derive(Clone, Debug, PartialEq)]
pub enum WaveIssue {
    /// A front point is over the layer below's material.
    OverSupported { layer: u32, region: u32, front: u32, distance: f64 },
    /// A front point is closer to, or (away from its ends) farther from, the front before.
    Spacing { layer: u32, region: u32, front: u32, distance: f64 },
    /// A front piece does not start next to earlier material.
    Unanchored { layer: u32, region: u32, front: u32, distance: f64, max: f64 },
    /// A front printed after a later one, or without the front before it.
    Order { layer: u32, region: u32, front: u32 },
    /// A wave extrusion with no front comment before it, or a malformed comment.
    Unmarked { layer: u32 },
}

impl std::fmt::Display for WaveIssue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::OverSupported { layer, region, front, distance } => write!(
                f,
                "layer {layer}: wave front {front} of region {region} comes within {distance:.3} mm of the layer below (inside the supported width)"
            ),
            Self::Spacing { layer, region, front, distance } => {
                write!(
                    f,
                    "layer {layer}: wave front {front} of region {region} is {distance:.3} mm from the front before; it should keep the spacing"
                )
            }
            Self::Unanchored { layer, region, front, distance, max } => write!(
                f,
                "layer {layer}: wave front {front} of region {region} starts {distance:.3} mm from earlier material (at most {max:.3} mm allowed)"
            ),
            Self::Order { layer, region, front } => write!(f, "layer {layer}: wave front {front} of region {region} printed out of order"),
            Self::Unmarked { layer } => write!(f, "layer {layer}: wave extrusion without a front marker"),
        }
    }
}

type P = [f64; 2];

fn seg_dist(p: P, a: P, b: P) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    let t = if len2 <= 0.0 { 0.0 } else { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0) };
    let (x, y) = (a[0] + t * dx - p[0], a[1] + t * dy - p[1]);
    (x * x + y * y).sqrt()
}

/// Segments in a coarse grid, for nearest-distance queries.
struct Grid {
    segs: Vec<(P, P)>,
    cell: f64,
    map: HashMap<(i64, i64), Vec<usize>>,
}

impl Grid {
    fn new(segs: Vec<(P, P)>, cell: f64) -> Self {
        let mut map: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        for (i, (a, b)) in segs.iter().enumerate() {
            let (i0, i1) = ((a[0].min(b[0]) / cell).floor() as i64, (a[0].max(b[0]) / cell).floor() as i64);
            let (j0, j1) = ((a[1].min(b[1]) / cell).floor() as i64, (a[1].max(b[1]) / cell).floor() as i64);
            if (i1 - i0 + 1).saturating_mul(j1 - j0 + 1) > 1_000_000 {
                continue;
            }
            for ci in i0..=i1 {
                for cj in j0..=j1 {
                    map.entry((ci, cj)).or_default().push(i);
                }
            }
        }
        Self { segs, cell, map }
    }

    /// Nearest distance, or infinity when there is nothing within `limit`.
    fn dist(&self, p: P, limit: f64) -> f64 {
        let r = (limit / self.cell).ceil().clamp(0.0, 64.0) as i64;
        let (ci, cj) = ((p[0] / self.cell).floor() as i64, (p[1] / self.cell).floor() as i64);
        let mut best = f64::INFINITY;
        for di in -r..=r {
            for dj in -r..=r {
                if let Some(list) = self.map.get(&(ci + di, cj + dj)) {
                    for &i in list {
                        if let Some((a, b)) = self.segs.get(i) {
                            best = best.min(seg_dist(p, *a, *b));
                        }
                    }
                }
            }
        }
        best
    }
}

/// One wave front piece as printed.
struct Piece {
    region: u32,
    front: u32,
    points: Vec<P>,
}

#[derive(Default)]
struct Layer {
    index: u32,
    all: Vec<(P, P)>,
    pieces: Vec<Piece>,
    unmarked: bool,
    bad_order: Vec<(u32, u32)>,
}

fn parse_front(text: &str) -> Option<(u32, u32)> {
    let rest = text.strip_prefix(WAVE_FRONT_COMMENT)?;
    let mut region = None;
    let mut index = None;
    for word in rest.split_whitespace() {
        if let Some(v) = word.strip_prefix("region=") {
            region = v.parse().ok();
        } else if let Some(v) = word.strip_prefix("index=") {
            index = v.parse().ok();
        }
    }
    Some((region?, index?))
}

/// Run the wave rules over `program`.
pub(crate) fn check_waves(program: &Program, c: &FffWaveCheck) -> Vec<WaveIssue> {
    let mut layers: Vec<Layer> = Vec::new();
    let mut pos: Option<P> = None;
    let mut feature: Option<PrintFeature> = None;
    let mut marker: Option<(u32, u32)> = None;
    let mut marker_bad = false;
    let mut open_piece = false;
    let mut last_front: BTreeMap<u32, u32> = BTreeMap::new();
    for block in program.toolpaths().iter().flat_map(|t| t.blocks()) {
        match block {
            ClBlock::Event(Event::Layer { index, .. }) => {
                layers.push(Layer { index: *index, ..Layer::default() });
                marker = None;
                open_piece = false;
                last_front.clear();
            }
            ClBlock::Event(Event::Feature { feature: f }) => {
                feature = Some(*f);
                open_piece = false;
            }
            ClBlock::Event(Event::Comment { text }) if text.starts_with(WAVE_FRONT_COMMENT) => {
                marker = parse_front(text);
                marker_bad = marker.is_none();
                open_piece = false;
                if let (Some((region, front)), Some(layer)) = (marker, layers.last_mut()) {
                    let prev = last_front.get(&region).copied();
                    let ok = match prev {
                        Some(p) => front == p || front == p + 1,
                        None => front == 0,
                    };
                    if !ok {
                        layer.bad_order.push((region, front));
                    }
                    last_front.insert(region, prev.map_or(front, |p| p.max(front)));
                }
            }
            ClBlock::Motion(m) => {
                let (to, extrude) = match m {
                    ClMotion::Rapid { to, .. } => (to, None),
                    ClMotion::Linear { to, extrude_mm, .. } => (to, *extrude_mm),
                    _ => continue,
                };
                let tip = to.tip();
                let q = [tip.x(), tip.y()];
                let from = pos;
                pos = Some(q);
                let Some(a) = from else { continue };
                let moved = seg_dist(q, a, a) > 1e-9;
                let extruding = extrude.is_some_and(|e| e > 0.0) && moved;
                if !extruding {
                    if moved {
                        open_piece = false;
                    }
                    continue;
                }
                let Some(layer) = layers.last_mut() else { continue };
                layer.all.push((a, q));
                if feature != Some(PrintFeature::WaveOverhang) {
                    continue;
                }
                match (marker, marker_bad) {
                    (Some((region, front)), false) => {
                        if open_piece && let Some(piece) = layer.pieces.last_mut() {
                            piece.points.push(q);
                        } else {
                            layer.pieces.push(Piece { region, front, points: vec![a, q] });
                            open_piece = true;
                        }
                    }
                    _ => layer.unmarked = true,
                }
            }
            _ => {}
        }
    }
    let mut issues = Vec::new();
    let cell = c.spacing.max(c.line_width).max(0.5);
    for (i, layer) in layers.iter().enumerate() {
        if layer.unmarked {
            issues.push(WaveIssue::Unmarked { layer: layer.index });
        }
        for (region, front) in &layer.bad_order {
            issues.push(WaveIssue::Order { layer: layer.index, region: *region, front: *front });
        }
        if layer.pieces.is_empty() {
            continue;
        }
        let below = i.checked_sub(1).and_then(|j| layers.get(j)).map(|l| Grid::new(l.all.clone(), cell));
        let mut fronts: BTreeMap<(u32, u32), Vec<(P, P)>> = BTreeMap::new();
        for p in &layer.pieces {
            fronts.entry((p.region, p.front)).or_default().extend(p.points.windows(2).filter_map(|w| match w {
                [a, b] => Some((*a, *b)),
                _ => None,
            }));
        }
        let grids: BTreeMap<(u32, u32), Grid> = fronts.into_iter().map(|(k, v)| (k, Grid::new(v, cell))).collect();
        for piece in &layer.pieces {
            let (layer_i, region, front) = (layer.index, piece.region, piece.front);
            let samples = sample(&piece.points, c.spacing / 2.0);
            let total = samples.last().map_or(0.0, |s| s.1);
            // Inside the overhang.
            if let Some(g) = &below {
                let worst = samples.iter().map(|(p, _)| g.dist(*p, c.supported_width + cell)).fold(f64::INFINITY, f64::min);
                if worst < c.supported_width - c.tolerance {
                    issues.push(WaveIssue::OverSupported { layer: layer_i, region, front, distance: worst });
                }
            }
            let Some(start) = piece.points.first().copied() else { continue };
            if front == 0 {
                let d = below.as_ref().map_or(f64::INFINITY, |g| g.dist(start, c.seed_reach + cell));
                if d > c.seed_reach {
                    issues.push(WaveIssue::Unanchored { layer: layer_i, region, front, distance: d, max: c.seed_reach });
                }
                continue;
            }
            let Some(prev) = grids.get(&(region, front - 1)) else {
                issues.push(WaveIssue::Order { layer: layer_i, region, front });
                continue;
            };
            let reach = c.line_width + c.tolerance;
            let d0 = prev.dist(start, reach + cell);
            if d0 > reach {
                issues.push(WaveIssue::Unanchored { layer: layer_i, region, front, distance: d0, max: reach });
            }
            let mut bad: Option<f64> = None;
            for (p, along) in &samples {
                let d = prev.dist(*p, c.spacing + c.line_width + cell);
                let interior = *along >= c.end_margin && total - along >= c.end_margin;
                if d < c.spacing - c.tolerance || (interior && d > c.spacing + c.tolerance) {
                    bad = Some(d);
                    break;
                }
            }
            if let Some(distance) = bad {
                issues.push(WaveIssue::Spacing { layer: layer_i, region, front, distance });
            }
        }
    }
    issues
}

/// Points along a polyline no more than `step` apart, with their distance along it.
fn sample(points: &[P], step: f64) -> Vec<(P, f64)> {
    let mut out = Vec::new();
    let mut along = 0.0;
    if let Some(first) = points.first() {
        out.push((*first, 0.0));
    }
    for w in points.windows(2) {
        let [a, b] = w else { continue };
        let len = seg_dist(*a, *b, *b);
        let n = ((len / step.max(1e-6)).ceil() as usize).clamp(1, 100_000);
        for k in 1..=n {
            let t = k as f64 / n as f64;
            out.push(([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])], along + t * len));
        }
        along += len;
    }
    out
}

#[cfg(test)]
mod tests {
    #![allow(clippy::expect_used)]

    use super::*;
    use crate::{ClPath, CompensationMode, Feeds, MoveRole, Pose, Vec3};

    // Example geometry for tests only (not machine data).
    const CHECK: FffWaveCheck =
        FffWaveCheck { supported_width: 0.2, spacing: 0.5, line_width: 0.5, seed_reach: 1.5, end_margin: 1.0, tolerance: 0.02 };

    fn pose(x: f64, y: f64, z: f64) -> Pose {
        Pose::new(Vec3::new(x, y, z).expect("tip"), Vec3::new(0.0, 0.0, 1.0).expect("axis")).expect("pose")
    }
    fn rapid(x: f64, y: f64, z: f64) -> ClBlock {
        ClBlock::Motion(ClMotion::Rapid { to: pose(x, y, z), feed: Some(6000.0) })
    }
    fn print(x: f64, y: f64, z: f64) -> ClBlock {
        ClBlock::Motion(ClMotion::Linear { to: pose(x, y, z), feed: 120.0, role: MoveRole::Cut, power: None, extrude_mm: Some(0.01) })
    }
    fn ev(e: Event) -> ClBlock {
        ClBlock::Event(e)
    }
    fn front(region: u32, index: u32) -> ClBlock {
        ev(Event::Comment { text: format!("{WAVE_FRONT_COMMENT} region={region} index={index}") })
    }
    fn program(blocks: Vec<ClBlock>) -> Program {
        let path = ClPath::try_new(
            None,
            None,
            CompensationMode::Off,
            Feeds::try_new(1200.0, None, None, None, None).expect("feeds"),
            None,
            Vec::new(),
            blocks,
        )
        .expect("path");
        Program::try_new(None, Vec::new(), None, vec![path], Vec::new(), Vec::new(), None).expect("program")
    }
    /// Layer 0: a wall along x = 0.25, y 0..10. Layer 1: fronts at x = 0.25 + 0.2 + 0.25 + 0.5k
    /// from y 0 to 10 (each starts at y 0), shifted by `shift(k)`.
    fn ledge(fronts: &[(u32, f64, f64)]) -> Vec<ClBlock> {
        let mut b = vec![
            ev(Event::Layer { index: 0, z: 0.2 }),
            ev(Event::Feature { feature: PrintFeature::ExternalPerimeter }),
            rapid(0.25, 0.0, 0.2),
            print(0.25, 10.0, 0.2),
            ev(Event::Layer { index: 1, z: 0.4 }),
            ev(Event::Feature { feature: PrintFeature::WaveOverhang }),
        ];
        for (k, x, y0) in fronts {
            b.push(rapid(*x, *y0, 0.4));
            b.push(front(0, *k));
            b.push(print(*x, 10.0, 0.4));
        }
        b
    }
    fn x(k: u32) -> f64 {
        0.25 + 0.2 + 0.25 + 0.5 * f64::from(k)
    }

    #[test]
    fn good_fronts_pass() {
        let fronts: Vec<(u32, f64, f64)> = (0..5).map(|k| (k, x(k), 0.0)).collect();
        assert!(check_waves(&program(ledge(&fronts)), &CHECK).is_empty());
    }

    #[test]
    fn a_front_over_the_layer_below_is_flagged() {
        let fronts = vec![(0, 0.35, 0.0)];
        let issues = check_waves(&program(ledge(&fronts)), &CHECK);
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::OverSupported { .. })), "{issues:?}");
    }

    #[test]
    fn fronts_too_close_or_too_far_are_flagged() {
        let close = vec![(0, x(0), 0.0), (1, x(0) + 0.3, 0.0)];
        let issues = check_waves(&program(ledge(&close)), &CHECK);
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::Spacing { front: 1, .. })), "{issues:?}");
        let far = vec![(0, x(0), 0.0), (1, x(0) + 0.7, 0.0)];
        let issues = check_waves(&program(ledge(&far)), &CHECK);
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::Spacing { front: 1, .. })), "{issues:?}");
    }

    #[test]
    fn a_front_starting_away_from_earlier_material_is_flagged() {
        // Front 1 starts 1 mm beyond the end of front 0.
        let mut b = ledge(&[(0, x(0), 0.0)]);
        b.push(rapid(x(1), 11.0, 0.4));
        b.push(front(0, 1));
        b.push(print(x(1), 0.0, 0.4));
        let issues = check_waves(&program(b), &CHECK);
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::Unanchored { front: 1, .. })), "{issues:?}");
        // Front 0 far from the layer below.
        let issues = check_waves(&program(ledge(&[(0, 3.0, 0.0)])), &CHECK);
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::Unanchored { front: 0, .. })), "{issues:?}");
    }

    #[test]
    fn fronts_out_of_order_are_flagged() {
        let fronts = vec![(0, x(0), 0.0), (2, x(2), 0.0), (1, x(1), 0.0)];
        let issues = check_waves(&program(ledge(&fronts)), &CHECK);
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::Order { .. })), "{issues:?}");
    }

    #[test]
    fn a_wave_move_without_a_marker_is_flagged() {
        let mut b = ledge(&[]);
        b.push(rapid(x(0), 0.0, 0.4));
        b.push(print(x(0), 10.0, 0.4));
        let issues = check_waves(&program(b), &CHECK);
        assert_eq!(issues, vec![WaveIssue::Unmarked { layer: 1 }]);
    }
}
