//! Trapped resin and suction cups on the final lit mask.
//!
//! Empty pixels are joined within a layer when they touch (4-connected) and to overlapping empty
//! pixels on the previous layer. Layer 0 has the plate under it, so a hole there is not open
//! downward. The air above the last layer is open. A region that is still closed while its layer
//! prints is a cup. A region that never meets the outside is trapped.
//!
//! This is a pixel-topology check. It does not model viscosity or airflow. It runs only when
//! hollowing is on.

use crate::slice::{SliceGrid, Span, intersect_spans};

/// Where an empty pocket came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CavitySource {
    /// The void was carved by hollowing.
    Hollow,
    /// The model's own shape, left as a warning.
    Model,
}

/// One empty pocket in the sliced part.
#[derive(Debug, Clone, PartialEq)]
pub struct Cavity {
    pub source: CavitySource,
    pub first_layer: usize,
    pub last_layer: usize,
    /// Layers on which the pocket was closed, if it was a cup. Inclusive.
    pub cup_layers: Option<(usize, usize)>,
    pub volume_ml: f64,
    pub max_area_mm2: f64,
    /// Centroid in plate millimetres: X/Y from the plate centre, Z above the plate.
    pub at_mm: (f64, f64, f64),
    pub trapped: bool,
}

/// What the check found, and void pixels to fill back in when the caller asked.
#[derive(Debug, Clone, Default)]
pub struct CavityReport {
    pub cavities: Vec<Cavity>,
    /// Per layer, hollow void pixels that belong to a trapped pocket.
    pub fill: Vec<Vec<Span>>,
}

struct Comp {
    open: bool,
    hollow: bool,
    voxels: u64,
    sum_x: f64,
    sum_y: f64,
    sum_z: f64,
    first: usize,
    last: usize,
    cup_lo: Option<usize>,
    cup_hi: Option<usize>,
    layer_area: u64,
    max_area: u64,
}

/// `void` marks empty pixels CAMpanion carved. Other empty pixels belong to the model.
pub fn find_cavities(lit: &[Vec<Span>], void: &[Vec<Span>], grid: SliceGrid, layer_height_mm: f64) -> CavityReport {
    let layers = lit.len();
    let mut report = CavityReport { fill: vec![Vec::new(); layers], ..CavityReport::default() };
    if layers == 0 || layer_height_mm <= 0.0 {
        return report;
    }
    let Some((row0, row1, col0, col1)) = empty_window(lit, grid) else {
        return report;
    };
    let mut parent: Vec<usize> = Vec::new();
    let mut comps: Vec<Comp> = Vec::new();
    let mut prev: Vec<(Span, usize)> = Vec::new();
    let mut tagged: Vec<(usize, Span, usize)> = Vec::new();

    for layer in 0..layers {
        let empty = empty_spans(lit.get(layer).map(Vec::as_slice).unwrap_or(&[]), row0, row1, col0, col1);
        let void_layer = void.get(layer).map(Vec::as_slice).unwrap_or(&[]);
        let mut nodes = Vec::with_capacity(empty.len());
        for span in &empty {
            let id = comps.len();
            parent.push(id);
            let count = u64::from(span.end - span.start);
            let (sx, sy) = span_moment(*span, grid);
            let z = (layer as f64 + 0.5) * layer_height_mm;
            let hollow = !intersect_spans(std::slice::from_ref(span), void_layer).is_empty();
            let on_border = span.row == row0 || span.row == row1 || span.start == col0 || span.end == col1;
            comps.push(Comp {
                open: on_border,
                hollow,
                voxels: count,
                sum_x: sx,
                sum_y: sy,
                sum_z: z * count as f64,
                first: layer,
                last: layer,
                cup_lo: None,
                cup_hi: None,
                layer_area: count,
                max_area: 0,
            });
            nodes.push((*span, id));
            tagged.push((layer, *span, id));
        }
        // Touching spans on this layer, then the layer below.
        for i in 1..nodes.len() {
            let (Some((a, ia)), Some((b, ib))) = (nodes.get(i - 1), nodes.get(i)) else {
                continue;
            };
            if a.row == b.row && a.end >= b.start {
                union(&mut parent, &mut comps, *ia, *ib);
            }
        }
        let mut rows: Vec<(u32, usize, usize)> = Vec::new();
        let mut i = 0usize;
        while i < nodes.len() {
            let row = nodes.get(i).map_or(0, |n| n.0.row);
            let start = i;
            while nodes.get(i).is_some_and(|n| n.0.row == row) {
                i += 1;
            }
            rows.push((row, start, i));
        }
        for w in rows.windows(2) {
            let (Some(&(row, lo, hi)), Some(&(nrow, nlo, nhi))) = (w.first(), w.get(1)) else {
                continue;
            };
            if nrow != row + 1 {
                continue;
            }
            let (mut a, mut b) = (lo, nlo);
            while a < hi && b < nhi {
                let (Some((sa, ia)), Some((sb, ib))) = (nodes.get(a), nodes.get(b)) else {
                    break;
                };
                if sa.start < sb.end && sb.start < sa.end {
                    union(&mut parent, &mut comps, *ia, *ib);
                }
                if sa.end <= sb.end { a += 1 } else { b += 1 }
            }
        }
        let mut p = 0usize;
        for (span, id) in &nodes {
            while prev.get(p).is_some_and(|(s, _)| s.row < span.row) {
                p += 1;
            }
            let mut q = p;
            while let Some((ps, pid)) = prev.get(q) {
                if ps.row > span.row {
                    break;
                }
                if ps.row == span.row && ps.start < span.end && span.start < ps.end {
                    union(&mut parent, &mut comps, *id, *pid);
                }
                q += 1;
            }
        }
        // Closed on this layer: a cup while it prints.
        let mut seen = vec![false; comps.len()];
        for (_, id) in &nodes {
            let root = find(&mut parent, *id);
            if seen.get(root).copied().unwrap_or(true) {
                continue;
            }
            if let Some(slot) = seen.get_mut(root) {
                *slot = true;
            }
            let Some(comp) = comps.get_mut(root) else {
                continue;
            };
            if !comp.open && comp.layer_area > 0 {
                comp.cup_lo = Some(comp.cup_lo.unwrap_or(layer).min(layer));
                comp.cup_hi = Some(comp.cup_hi.map_or(layer, |h| h.max(layer)));
            }
            comp.max_area = comp.max_area.max(comp.layer_area);
            comp.layer_area = 0;
        }
        prev = nodes;
    }

    // Air above the last layer opens whatever still touches that layer.
    if layers > 0 {
        let last = layers - 1;
        for (layer, _, id) in &tagged {
            if *layer != last {
                continue;
            }
            let root = find(&mut parent, *id);
            if let Some(comp) = comps.get_mut(root) {
                comp.open = true;
            }
        }
    }

    let pixel_mm2 = grid.pitch_x_mm * grid.pitch_y_mm;
    let voxel_ml = pixel_mm2 * layer_height_mm / 1000.0;
    let mut seen = vec![false; comps.len()];
    for id in 0..comps.len() {
        let root = find(&mut parent, id);
        if seen.get(root).copied().unwrap_or(true) {
            continue;
        }
        if let Some(slot) = seen.get_mut(root) {
            *slot = true;
        }
        let Some(comp) = comps.get(root) else {
            continue;
        };
        if comp.voxels == 0 {
            continue;
        }
        let trapped = !comp.open;
        let cup = comp.cup_lo.is_some();
        if !trapped && !cup {
            continue;
        }
        let n = comp.voxels as f64;
        report.cavities.push(Cavity {
            source: if comp.hollow { CavitySource::Hollow } else { CavitySource::Model },
            first_layer: comp.first,
            last_layer: comp.last,
            cup_layers: comp.cup_lo.zip(comp.cup_hi),
            volume_ml: n * voxel_ml,
            max_area_mm2: comp.max_area as f64 * pixel_mm2,
            at_mm: (comp.sum_x / n, comp.sum_y / n, comp.sum_z / n),
            trapped,
        });
    }

    for (layer, span, id) in &tagged {
        let root = find(&mut parent, *id);
        let Some(comp) = comps.get(root) else {
            continue;
        };
        if comp.open || !comp.hollow {
            continue;
        }
        let void_layer = void.get(*layer).map(Vec::as_slice).unwrap_or(&[]);
        if let Some(fill) = report.fill.get_mut(*layer) {
            fill.extend(intersect_spans(std::slice::from_ref(span), void_layer));
        }
    }
    for layer in &mut report.fill {
        *layer = crate::slice::union_spans(layer, &[]);
    }
    report
}

fn empty_window(lit: &[Vec<Span>], grid: SliceGrid) -> Option<(u32, u32, u32, u32)> {
    let mut min_r = u32::MAX;
    let mut max_r = 0u32;
    let mut min_c = u32::MAX;
    let mut max_c = 0u32;
    let mut any = false;
    for layer in lit {
        for span in layer {
            any = true;
            min_r = min_r.min(span.row);
            max_r = max_r.max(span.row);
            min_c = min_c.min(span.start);
            if span.end > span.start {
                max_c = max_c.max(span.end - 1);
            }
        }
    }
    if !any || grid.width == 0 || grid.height == 0 {
        return None;
    }
    let row0 = min_r.saturating_sub(1);
    let row1 = (max_r + 1).min(grid.height - 1);
    let col0 = min_c.saturating_sub(1);
    let col1 = (max_c + 2).min(grid.width); // exclusive end of the window
    Some((row0, row1, col0, col1))
}

fn empty_spans(lit: &[Span], row0: u32, row1: u32, col0: u32, col1: u32) -> Vec<Span> {
    let mut out = Vec::new();
    let mut i = 0usize;
    for row in row0..=row1 {
        while lit.get(i).is_some_and(|s| s.row < row) {
            i += 1;
        }
        let mut cursor = col0;
        let mut j = i;
        while let Some(span) = lit.get(j) {
            if span.row != row {
                break;
            }
            let s = span.start.max(col0);
            let e = span.end.min(col1);
            if e > s && s > cursor {
                out.push(Span { row, start: cursor, end: s });
            }
            if e > cursor {
                cursor = e;
            }
            j += 1;
        }
        if cursor < col1 {
            out.push(Span { row, start: cursor, end: col1 });
        }
    }
    out
}

fn span_moment(span: Span, grid: SliceGrid) -> (f64, f64) {
    let count = f64::from(span.end - span.start);
    let cx = f64::from(grid.width) / 2.0;
    let cy = f64::from(grid.height) / 2.0;
    let mean_col = f64::from(span.start + span.end) / 2.0;
    let x = (mean_col - cx) * grid.pitch_x_mm * count;
    let y = (cy - (f64::from(span.row) + 0.5)) * grid.pitch_y_mm * count;
    (x, y)
}

fn find(parent: &mut [usize], mut i: usize) -> usize {
    let mut root = i;
    while parent.get(root).is_some_and(|&p| p != root) {
        root = parent.get(root).copied().unwrap_or(root);
    }
    while i != root {
        let next = parent.get(i).copied().unwrap_or(root);
        if let Some(slot) = parent.get_mut(i) {
            *slot = root;
        }
        if next == i {
            break;
        }
        i = next;
    }
    root
}

fn union(parent: &mut [usize], comps: &mut [Comp], a: usize, b: usize) {
    let ra = find(parent, a);
    let rb = find(parent, b);
    if ra == rb {
        return;
    }
    if let Some(slot) = parent.get_mut(rb) {
        *slot = ra;
    }
    merge_into(comps, ra, rb);
}

fn merge_into(comps: &mut [Comp], ra: usize, rb: usize) {
    let (open, hollow, voxels, sum_x, sum_y, sum_z, first, last, cup_lo, cup_hi, layer_area, max_area) = {
        let Some(b) = comps.get(rb) else {
            return;
        };
        (b.open, b.hollow, b.voxels, b.sum_x, b.sum_y, b.sum_z, b.first, b.last, b.cup_lo, b.cup_hi, b.layer_area, b.max_area)
    };
    if let Some(b) = comps.get_mut(rb) {
        b.voxels = 0;
        b.layer_area = 0;
        b.sum_x = 0.0;
        b.sum_y = 0.0;
        b.sum_z = 0.0;
    }
    let Some(a) = comps.get_mut(ra) else {
        return;
    };
    a.open |= open;
    a.hollow |= hollow;
    a.voxels += voxels;
    a.sum_x += sum_x;
    a.sum_y += sum_y;
    a.sum_z += sum_z;
    a.first = a.first.min(first);
    a.last = a.last.max(last);
    a.cup_lo = match (a.cup_lo, cup_lo) {
        (Some(x), Some(y)) => Some(x.min(y)),
        (x, y) => x.or(y),
    };
    a.cup_hi = match (a.cup_hi, cup_hi) {
        (Some(x), Some(y)) => Some(x.max(y)),
        (x, y) => x.or(y),
    };
    a.layer_area += layer_area;
    a.max_area = a.max_area.max(max_area);
}
