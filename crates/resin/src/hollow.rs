//! Hollowing on the printer's own pixel and layer grid.
//!
//! The void is the set of part pixels whose distance to the nearest empty pixel, in millimetres
//! on this grid, is at least the wall plus a sampling margin. The margin is half the voxel
//! diagonal, so the printed wall is not thinner than the requested thickness. It is not a user
//! setting. Raft, pillars and braces are never carved. A drain is a cylinder the user places on
//! the outer surface; it is cut only through part pixels, and only deep enough to meet the void.

use campanion_mesh::{Mesh, Triangle, Vec3};

use crate::cavities::{self, Cavity, CavitySource};
use crate::error::{ResinError, Result};
use crate::slice::{PreparedMesh, SliceGrid, Span, subtract_spans, union_spans};
use crate::supports::CancelFlag;

/// Most pixels in one distance buffer. A full M7 Max plate is 6480 × 3600.
pub const MAX_HOLLOW_CELLS: usize = 40_000_000;

/// How a drain is aimed. `Down` is vertical, through the wall, in the direction that enters the part.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DrainDirection {
    Down,
    Normal,
    Vector(f64, f64, f64),
}

/// One drain in the input STL's millimetres.
#[derive(Debug, Clone, PartialEq)]
pub struct DrainHole {
    pub index: usize,
    pub x_mm: f64,
    pub y_mm: f64,
    pub z_mm: f64,
    pub direction: DrainDirection,
    pub diameter_mm: f64,
}

/// Everything hollowing needs besides the combined slice, which is taken separately.
pub struct HollowInput<'a> {
    /// Part triangles in the STL frame, plus any support lift already applied to the vertices.
    pub part_mesh: &'a Mesh,
    /// Raft, pillars and braces. Empty or absent means nothing is protected.
    pub support_mesh: Option<&'a Mesh>,
    pub plate_height_mm: f64,
    pub wall_mm: f64,
    pub drains: &'a [DrainHole],
    /// Added to a drain's STL Z so it meets `part_mesh` (raft thickness + part lift − input min Z).
    pub lift_mm: f64,
    pub fill_undrained: bool,
    pub allow_cups: bool,
    /// The whole STL is the part, so a sealed raft void should name `--supports --hollow`.
    pub whole_mesh_is_part: bool,
    pub cancel: Option<&'a CancelFlag>,
}

/// Layer spans after hollowing, plus numbers for the report.
#[derive(Debug)]
pub struct HollowOutput {
    pub layers: Vec<Vec<Span>>,
    /// Pixels that must stay off under anti-aliasing (open drains and unfilled void).
    pub stay_off: Vec<Vec<Span>>,
    pub warnings: Vec<String>,
    pub solid_pixels: u64,
}

/// Half the voxel diagonal. Internal sampling constant, not a user setting.
pub fn sampling_epsilon_mm(grid: SliceGrid, layer_height_mm: f64) -> f64 {
    0.5 * (grid.pitch_x_mm * grid.pitch_x_mm + grid.pitch_y_mm * grid.pitch_y_mm + layer_height_mm * layer_height_mm).sqrt()
}

/// Parse a drains file. `default_diameter_mm` fills lines that omit a diameter.
pub fn parse_drains(text: &str, default_diameter_mm: Option<f64>) -> Result<Vec<DrainHole>> {
    let mut out = Vec::new();
    if text.len() > 1_000_000 {
        return Err(ResinError::invalid("drains file is too large"));
    }
    for (line_no, raw) in text.lines().enumerate() {
        if out.len() >= 10_000 {
            return Err(ResinError::invalid("too many drains"));
        }
        let line = raw.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        if line.len() > 1000 {
            return Err(ResinError::invalid(format!("drains line {} is too long", line_no + 1)));
        }
        let tok: Vec<&str> = line.split_whitespace().collect();
        let num = |i: usize| -> Result<f64> {
            let t = tok.get(i).copied().unwrap_or("");
            t.parse::<f64>()
                .ok()
                .filter(|v| v.is_finite())
                .ok_or_else(|| ResinError::invalid(format!("drains line {}: `{t}` is not a number", line_no + 1)))
        };
        if tok.len() < 4 {
            return Err(ResinError::invalid(format!("drains line {}: expected x y z and a direction", line_no + 1)));
        }
        let x = num(0)?;
        let y = num(1)?;
        let z = num(2)?;
        let dir_tok = tok.get(3).copied().unwrap_or("");
        let (direction, next) = if dir_tok.eq_ignore_ascii_case("down") {
            (DrainDirection::Down, 4)
        } else if dir_tok.eq_ignore_ascii_case("normal") {
            (DrainDirection::Normal, 4)
        } else {
            let dx = num(3)?;
            let dy = num(4)?;
            let dz = num(5)?;
            if dx == 0.0 && dy == 0.0 && dz == 0.0 {
                return Err(ResinError::invalid(format!("drains line {}: direction is zero", line_no + 1)));
            }
            (DrainDirection::Vector(dx, dy, dz), 6)
        };
        let diameter = if tok.len() > next {
            if tok.len() != next + 1 {
                return Err(ResinError::invalid(format!("drains line {}: extra values", line_no + 1)));
            }
            num(next)?
        } else if let Some(d) = default_diameter_mm {
            d
        } else {
            return Err(ResinError::invalid(format!("drains line {}: needs a diameter (no default)", line_no + 1)));
        };
        if !(diameter.is_finite() && diameter > 0.0) {
            return Err(ResinError::invalid(format!("drains line {}: diameter must be greater than 0", line_no + 1)));
        }
        out.push(DrainHole { index: out.len() + 1, x_mm: x, y_mm: y, z_mm: z, direction, diameter_mm: diameter });
    }
    Ok(out)
}

pub fn validate_wall(wall_mm: f64, grid: SliceGrid, layer_height_mm: f64) -> Result<()> {
    if !(wall_mm.is_finite() && wall_mm > 0.0) {
        return Err(ResinError::invalid("hollow wall must be a finite thickness in millimetres"));
    }
    let pitch = grid.pitch_x_mm.max(grid.pitch_y_mm);
    if wall_mm + 1e-12 < pitch || wall_mm + 1e-12 < layer_height_mm {
        return Err(ResinError::invalid(format!(
            "hollow wall {wall_mm} mm cannot be resolved by this printer (it must be at least one pixel pitch, {pitch:.4} mm, and one layer height, {layer_height_mm} mm)"
        )));
    }
    Ok(())
}

fn validate_diameter(hole: &DrainHole, grid: SliceGrid) -> Result<()> {
    let min_d = 2.0 * grid.pitch_x_mm.max(grid.pitch_y_mm);
    if hole.diameter_mm + 1e-12 < min_d {
        return Err(ResinError::invalid(format!(
            "drain {} diameter {:.3} mm is under two pixel pitches ({min_d:.4} mm); this printer cannot resolve it",
            hole.index, hole.diameter_mm
        )));
    }
    Ok(())
}

/// Carve `combined` with the part void and the drains. Refuses a hollow that traps resin or forms a
/// suction cup, unless the caller asked to fill or allow that.
pub fn hollow_layers(combined: &PreparedMesh, input: &HollowInput<'_>) -> Result<HollowOutput> {
    let grid = combined.grid();
    let h = combined.layer_height_mm();
    validate_wall(input.wall_mm, grid, h)?;
    for hole in input.drains {
        validate_diameter(hole, grid)?;
        ensure_on_surface(combined, input, hole)?;
    }
    if let Some(flag) = input.cancel {
        flag.check()?;
    }
    let part = prepare_in_frame(input.part_mesh, combined, input.plate_height_mm)?;
    let support = match input.support_mesh {
        Some(mesh) if !mesh.triangles().is_empty() => Some(prepare_in_frame(mesh, combined, input.plate_height_mm)?),
        _ => None,
    };
    let (void, roof_mm) = build_void(&part, input.wall_mm, input.cancel)?;
    let solid_pixels: u64 = (0..combined.layer_count()).map(|i| PreparedMesh::lit_pixels(&combined.layer_spans(i))).sum();
    let any_void = void.iter().any(|s| !s.is_empty());
    if !any_void {
        let layers: Vec<Vec<Span>> = (0..combined.layer_count()).map(|i| combined.layer_spans(i)).collect();
        return Ok(HollowOutput {
            stay_off: vec![Vec::new(); layers.len()],
            layers,
            warnings: vec!["hollowing left no void; regions thinner than twice the wall stay solid".into()],
            solid_pixels,
        });
    }
    if input.drains.is_empty() {
        return Err(ResinError::invalid("hollowing needs drains"));
    }
    let mut clear: Vec<Vec<Span>> = vec![Vec::new(); combined.layer_count()];
    for hole in input.drains {
        if let Some(flag) = input.cancel {
            flag.check()?;
        }
        let cut = drill(combined, &part, support.as_ref(), input, hole, &void)?;
        for (layer, spans) in cut.into_iter().enumerate() {
            if let Some(slot) = clear.get_mut(layer) {
                slot.extend(spans);
            }
        }
    }
    for layer in &mut clear {
        *layer = union_spans(layer, &[]);
    }
    let support_layers: Vec<Vec<Span>> = match support.as_ref() {
        Some(mesh) => (0..combined.layer_count()).map(|i| mesh.layer_spans(i)).collect(),
        None => vec![Vec::new(); combined.layer_count()],
    };
    let mut layers = Vec::with_capacity(combined.layer_count());
    let mut stay_void = Vec::with_capacity(combined.layer_count());
    for i in 0..combined.layer_count() {
        let base = combined.layer_spans(i);
        let support = support_layers.get(i).map(Vec::as_slice).unwrap_or(&[]);
        let hole = clear.get(i).map(Vec::as_slice).unwrap_or(&[]);
        let carved = void.get(i).map(Vec::as_slice).unwrap_or(&[]);
        let cut = subtract_spans(&union_spans(carved, hole), support);
        layers.push(subtract_spans(&base, &cut));
        stay_void.push(carved.to_vec());
    }
    let report = cavities::find_cavities(&layers, &void, grid, h);
    let mut warnings = Vec::new();
    let mut fill_all: Vec<Vec<Span>> = vec![Vec::new(); layers.len()];
    let mut trapped_hollow = Vec::new();
    let mut cups = Vec::new();
    for cavity in &report.cavities {
        match (cavity.source, cavity.trapped) {
            (CavitySource::Hollow, true) => trapped_hollow.push(cavity),
            (CavitySource::Hollow, false) => cups.push(cavity),
            (CavitySource::Model, _) => warnings.push(model_warning(cavity)),
        }
    }
    if !trapped_hollow.is_empty() {
        if input.fill_undrained {
            for (i, spans) in report.fill.iter().enumerate() {
                if let (Some(layer), Some(fill)) = (layers.get_mut(i), fill_all.get_mut(i)) {
                    *fill = spans.clone();
                    *layer = union_spans(layer, spans);
                }
                if let Some(stay) = stay_void.get_mut(i) {
                    *stay = subtract_spans(stay, spans);
                }
            }
            for cavity in &trapped_hollow {
                warnings.push(format!("filled undrained hollow at {}", describe(cavity)));
            }
        } else {
            let mut msg = trapped_hollow.iter().map(|c| format!("trapped hollow at {}", describe(c))).collect::<Vec<_>>().join("; ");
            msg.push_str(". Resin inside this void cannot escape");
            if input.whole_mesh_is_part {
                msg.push_str(". If this STL already has a raft or supports, pass --supports --hollow so only the part is hollowed");
            }
            return Err(ResinError::invalid(msg));
        }
    }
    if !cups.is_empty() {
        let msg = cups.iter().map(|c| format!("hollow cup at {}", describe(c))).collect::<Vec<_>>().join("; ");
        if input.allow_cups {
            warnings.push(format!("{msg}. Add a drain nearer the plate"));
        } else {
            return Err(ResinError::invalid(format!("{msg}. Add a drain nearer the plate, or pass --allow-cups to write the file anyway")));
        }
    }
    if roof_mm > 0.0 {
        warnings.push(format!("largest distance from a hollow pixel to the wall is {roof_mm:.2} mm"));
    }
    let stay_off = stay_void.iter().zip(clear.iter()).map(|(v, d)| union_spans(v, d)).collect();
    Ok(HollowOutput { layers, stay_off, warnings, solid_pixels })
}

fn describe(cavity: &Cavity) -> String {
    format!(
        "layers {}-{}, around x {:.2} mm, y {:.2} mm, z {:.2} mm, volume {:.3} mL",
        cavity.first_layer + 1,
        cavity.last_layer + 1,
        cavity.at_mm.0,
        cavity.at_mm.1,
        cavity.at_mm.2,
        cavity.volume_ml
    )
}

fn model_warning(cavity: &Cavity) -> String {
    let kind = if cavity.trapped { "trapped void" } else { "cup" };
    format!("model {kind} at {} (the model's own shape)", describe(cavity))
}

fn build_void(part: &PreparedMesh, wall_mm: f64, cancel: Option<&CancelFlag>) -> Result<(Vec<Vec<Span>>, f64)> {
    let grid = part.grid();
    let h = part.layer_height_mm();
    let t_prime = wall_mm + sampling_epsilon_mm(grid, h);
    let n = part.layer_count();
    let spans: Vec<Vec<Span>> = (0..n).map(|i| part.layer_spans(i)).collect();
    let margin_x = (t_prime / grid.pitch_x_mm).ceil() as u32 + 2;
    let margin_y = (t_prime / grid.pitch_y_mm).ceil() as u32 + 2;
    let Some(crop) = crop_of(&spans, grid, margin_x, margin_y) else {
        return Ok((vec![Vec::new(); n], 0.0));
    };
    let cells = crop.cols.saturating_mul(crop.rows);
    if cells > MAX_HOLLOW_CELLS {
        return Err(ResinError::invalid(format!("hollowing needs {cells} pixels of working space, above the limit of {MAX_HOLLOW_CELLS}")));
    }
    let l0 = reach_layers(0.0, t_prime, h);
    let mut cover = (l0 - 1).max(0);
    let mut until = vec![-1i32; cells];
    let mut candidates: Vec<Vec<(u32, u32)>> = Vec::with_capacity(n);
    let mut mask = vec![0u8; (crop.cols + 2) * (crop.rows + 2)];
    for layer in 0..n {
        if let Some(flag) = cancel {
            flag.check()?;
        }
        let blanketed = cover > 0;
        if cover > 0 {
            cover -= 1;
        }
        let layer_spans = spans.get(layer).map(Vec::as_slice).unwrap_or(&[]);
        if layer_spans.is_empty() {
            cover = cover.max((l0 - 1).max(0));
            candidates.push(Vec::new());
            continue;
        }
        paint(&mut mask, &crop, layer_spans);
        let dist = edt(&mask, crop.cols, crop.rows, grid.pitch_x_mm, grid.pitch_y_mm);
        update_reach(&mut until, &dist, &crop, layer as i32, t_prime, h, true);
        let mut cand = Vec::new();
        if !blanketed {
            for (idx, &keep_until) in until.iter().enumerate() {
                if keep_until >= layer as i32 {
                    continue;
                }
                let (col, row) = crop.pixel(idx);
                if mask_solid(&mask, &crop, col, row) {
                    cand.push((col, row));
                }
            }
        }
        candidates.push(cand);
    }
    let mut cover_down = (l0 - 1).max(0);
    let mut from = vec![i32::MAX; cells];
    let mut void = vec![Vec::new(); n];
    let mut roof = 0.0f64;
    for layer in (0..n).rev() {
        if let Some(flag) = cancel {
            flag.check()?;
        }
        let blanketed = cover_down > 0;
        if cover_down > 0 {
            cover_down -= 1;
        }
        let layer_spans = spans.get(layer).map(Vec::as_slice).unwrap_or(&[]);
        if layer_spans.is_empty() {
            cover_down = cover_down.max((l0 - 1).max(0));
            continue;
        }
        paint(&mut mask, &crop, layer_spans);
        let dist = edt(&mask, crop.cols, crop.rows, grid.pitch_x_mm, grid.pitch_y_mm);
        update_reach(&mut from, &dist, &crop, layer as i32, t_prime, h, false);
        let Some(cand) = candidates.get(layer) else {
            continue;
        };
        let mut pixels = Vec::new();
        for &(col, row) in cand {
            if blanketed {
                continue;
            }
            let idx = crop.index(col, row);
            let keep_from = from.get(idx).copied().unwrap_or(i32::MAX);
            if keep_from <= layer as i32 {
                continue;
            }
            if let Some(d) = dist.get(crop.padded_index(col, row)) {
                roof = roof.max(*d);
            }
            pixels.push((col, row));
        }
        if let Some(slot) = void.get_mut(layer) {
            *slot = pixels_to_spans(&pixels);
        }
    }
    Ok((void, if roof.is_finite() { roof } else { 0.0 }))
}

fn reach_layers(dist_mm: f64, t_prime: f64, layer_height_mm: f64) -> i32 {
    if !(dist_mm.is_finite() && t_prime > dist_mm && layer_height_mm > 0.0) {
        return 0;
    }
    let rise = (t_prime * t_prime - dist_mm * dist_mm).max(0.0).sqrt() / layer_height_mm;
    if !rise.is_finite() {
        return 0;
    }
    // Largest integer k with k < rise, stored as L = k + 1 so |i − j| < L.
    (rise - 1e-9).floor() as i32 + 1
}

fn update_reach(field: &mut [i32], dist: &[f64], crop: &Crop, layer: i32, t_prime: f64, h: f64, upward: bool) {
    let w = crop.cols + 2;
    for row in 0..crop.rows {
        for col in 0..crop.cols {
            let padded = (row + 1) * w + (col + 1);
            let d = dist.get(padded).copied().unwrap_or(f64::MAX);
            let reach = reach_layers(d, t_prime, h);
            if reach <= 0 {
                continue;
            }
            let idx = row * crop.cols + col;
            let Some(slot) = field.get_mut(idx) else {
                continue;
            };
            if upward {
                *slot = (*slot).max(layer + reach - 1);
            } else {
                *slot = (*slot).min(layer - (reach - 1));
            }
        }
    }
}

struct Crop {
    col0: u32,
    row0: u32,
    cols: usize,
    rows: usize,
}

impl Crop {
    fn index(&self, col: u32, row: u32) -> usize {
        (row - self.row0) as usize * self.cols + (col - self.col0) as usize
    }
    fn padded_index(&self, col: u32, row: u32) -> usize {
        let w = self.cols + 2;
        ((row - self.row0) as usize + 1) * w + ((col - self.col0) as usize + 1)
    }
    fn pixel(&self, idx: usize) -> (u32, u32) {
        let col = self.col0 + (idx % self.cols) as u32;
        let row = self.row0 + (idx / self.cols) as u32;
        (col, row)
    }
}

fn crop_of(spans: &[Vec<Span>], grid: SliceGrid, margin_x: u32, margin_y: u32) -> Option<Crop> {
    let mut min_c = u32::MAX;
    let mut max_c = 0u32;
    let mut min_r = u32::MAX;
    let mut max_r = 0u32;
    let mut any = false;
    for layer in spans {
        for span in layer {
            any = true;
            min_c = min_c.min(span.start);
            max_c = max_c.max(span.end);
            min_r = min_r.min(span.row);
            max_r = max_r.max(span.row + 1);
        }
    }
    if !any || max_c <= min_c || max_r <= min_r {
        return None;
    }
    let col0 = min_c.saturating_sub(margin_x);
    let row0 = min_r.saturating_sub(margin_y);
    let col1 = (max_c + margin_x).min(grid.width);
    let row1 = (max_r + margin_y).min(grid.height);
    if col1 <= col0 || row1 <= row0 {
        return None;
    }
    Some(Crop { col0, row0, cols: (col1 - col0) as usize, rows: (row1 - row0) as usize })
}

fn paint(mask: &mut [u8], crop: &Crop, spans: &[Span]) {
    mask.fill(0);
    let w = crop.cols + 2;
    for span in spans {
        if span.row < crop.row0 || span.row >= crop.row0 + crop.rows as u32 {
            continue;
        }
        let r = (span.row - crop.row0) as usize;
        let c0 = span.start.max(crop.col0);
        let c1 = span.end.min(crop.col0 + crop.cols as u32);
        if c1 <= c0 {
            continue;
        }
        for col in c0..c1 {
            let idx = (r + 1) * w + (col - crop.col0) as usize + 1;
            if let Some(slot) = mask.get_mut(idx) {
                *slot = 1;
            }
        }
    }
}

fn mask_solid(mask: &[u8], crop: &Crop, col: u32, row: u32) -> bool {
    mask.get(crop.padded_index(col, row)).copied().unwrap_or(0) != 0
}

fn pixels_to_spans(pixels: &[(u32, u32)]) -> Vec<Span> {
    let mut pts = pixels.to_vec();
    pts.sort_unstable_by(|l, r| l.1.cmp(&r.1).then(l.0.cmp(&r.0)));
    pts.dedup();
    let mut out = Vec::new();
    let mut i = 0usize;
    while i < pts.len() {
        let Some(&(col, row)) = pts.get(i) else {
            break;
        };
        let mut end = col + 1;
        i += 1;
        while let Some(&(c, r)) = pts.get(i) {
            if r != row || c != end {
                break;
            }
            end = c + 1;
            i += 1;
        }
        out.push(Span { row, start: col, end });
    }
    out
}

fn edt(mask: &[u8], cols: usize, rows: usize, pitch_x: f64, pitch_y: f64) -> Vec<f64> {
    let w = cols + 2;
    let h = rows + 2;
    let mut f = vec![0.0f64; w.saturating_mul(h)];
    for (i, &solid) in mask.iter().enumerate() {
        if solid != 0
            && let Some(slot) = f.get_mut(i)
        {
            *slot = 1.0e18;
        }
    }
    let mut line = vec![0.0f64; w.max(h)];
    for r in 0..h {
        for c in 0..w {
            if let Some(slot) = line.get_mut(c) {
                *slot = f.get(r * w + c).copied().unwrap_or(0.0);
            }
        }
        dt_1d(&mut line[..w], pitch_x);
        for c in 0..w {
            if let Some(slot) = f.get_mut(r * w + c) {
                *slot = line.get(c).copied().unwrap_or(0.0);
            }
        }
    }
    for c in 0..w {
        for r in 0..h {
            if let Some(slot) = line.get_mut(r) {
                *slot = f.get(r * w + c).copied().unwrap_or(0.0);
            }
        }
        dt_1d(&mut line[..h], pitch_y);
        for r in 0..h {
            if let Some(slot) = f.get_mut(r * w + c) {
                let sq = line.get(r).copied().unwrap_or(0.0).max(0.0);
                *slot = sq.sqrt();
            }
        }
    }
    f
}

/// Squared-distance transform along one axis. `pitch` is the spacing between samples, in mm.
fn dt_1d(f: &mut [f64], pitch: f64) {
    let n = f.len();
    if n == 0 {
        return;
    }
    let p2 = pitch * pitch;
    let mut v = vec![0usize; n];
    let mut z = vec![0.0f64; n + 1];
    if let Some(slot) = z.get_mut(0) {
        *slot = f64::NEG_INFINITY;
    }
    if let Some(slot) = z.get_mut(1) {
        *slot = f64::INFINITY;
    }
    let mut k = 0usize;
    for q in 1..n {
        loop {
            let vk = v.get(k).copied().unwrap_or(0);
            let fq = f.get(q).copied().unwrap_or(0.0);
            let fv = f.get(vk).copied().unwrap_or(0.0);
            let denom = 2.0 * p2 * (q as f64 - vk as f64);
            let s = if denom.abs() < 1e-18 { f64::NEG_INFINITY } else { ((fq + p2 * (q * q) as f64) - (fv + p2 * (vk * vk) as f64)) / denom };
            let zk = z.get(k).copied().unwrap_or(f64::NEG_INFINITY);
            if s > zk || k == 0 {
                k += 1;
                if let Some(slot) = v.get_mut(k) {
                    *slot = q;
                }
                if let Some(slot) = z.get_mut(k) {
                    *slot = s;
                }
                if let Some(slot) = z.get_mut(k + 1) {
                    *slot = f64::INFINITY;
                }
                break;
            }
            k -= 1;
        }
    }
    k = 0;
    for q in 0..n {
        while z.get(k + 1).copied().unwrap_or(f64::INFINITY) < q as f64 {
            k += 1;
        }
        let vk = v.get(k).copied().unwrap_or(0);
        let dq = q as f64 - vk as f64;
        let base = f.get(vk).copied().unwrap_or(0.0);
        if let Some(slot) = f.get_mut(q) {
            *slot = p2 * dq * dq + base;
        }
    }
}

fn drill(
    combined: &PreparedMesh,
    part: &PreparedMesh,
    support: Option<&PreparedMesh>,
    input: &HollowInput<'_>,
    hole: &DrainHole,
    void: &[Vec<Span>],
) -> Result<Vec<Vec<Span>>> {
    let grid = combined.grid();
    let h = combined.layer_height_mm();
    let shift = combined.xy_shift_mm();
    let z0 = combined.z_origin_mm();
    let mesh_pt = Vec3::new(hole.x_mm, hole.y_mm, hole.z_mm + input.lift_mm);
    let (closest, outward, dist) =
        closest_point(input.part_mesh, mesh_pt).ok_or_else(|| ResinError::invalid(format!("{} is not on the model surface", hole_at(hole))))?;
    let tol = grid.pitch_x_mm.max(grid.pitch_y_mm).max(h);
    if dist > tol + 1e-6 {
        return Err(ResinError::invalid(format!("{} is not on the model surface", hole_at(hole))));
    }
    let _ = closest;
    let step = 0.25 * grid.pitch_x_mm.min(grid.pitch_y_mm).min(h);
    let dir = aim_dir(input.part_mesh, mesh_pt, outward, hole, step)?;
    let plate0 = Vec3::new(hole.x_mm + shift.0, hole.y_mm + shift.1, hole.z_mm + input.lift_mm - z0);
    let reach = march(plate0, dir, step, combined, support, void)
        .ok_or_else(|| ResinError::invalid(format!("{} does not reach the hollow", hole_at(hole))))?;
    let end = plate0.add(dir.scale(reach + step.max(h.min(grid.pitch_x_mm))));
    let start = plate0.add(dir.scale(-step));
    let radius = hole.diameter_mm * 0.5;
    let mut blocked_lo = usize::MAX;
    let mut blocked_hi = 0usize;
    let mut blocked = false;
    let mut clear = vec![Vec::new(); combined.layer_count()];
    let z_min = start.z.min(end.z) - radius;
    let z_max = start.z.max(end.z) + radius;
    let first = (z_min / h).floor().max(0.0) as usize;
    let last = ((z_max / h).floor() as usize).min(combined.layer_count().saturating_sub(1));
    let x_min = start.x.min(end.x) - radius;
    let x_max = start.x.max(end.x) + radius;
    let y_min = start.y.min(end.y) - radius;
    let y_max = start.y.max(end.y) + radius;
    let (c0, c1) = cols_covering(x_min, x_max, grid);
    let (r0, r1) = rows_covering(y_min, y_max, grid);
    let pixels = (c1 - c0) as u64 * (r1 - r0) as u64 * (last.saturating_sub(first) + 1) as u64;
    if pixels > 2_000_000 {
        return Err(ResinError::invalid(format!("{} covers too many pixels to cut", hole_at(hole))));
    }
    for layer in first..=last {
        let part_spans = part.layer_spans(layer);
        let support_spans = support.map(|s| s.layer_spans(layer)).unwrap_or_default();
        let mut part_hits = Vec::new();
        for row in r0..r1 {
            for col in c0..c1 {
                let p = pixel_center(col, row, layer, grid, h);
                if dist_to_segment(p, start, end) > radius {
                    continue;
                }
                if span_has(&support_spans, row, col) {
                    blocked = true;
                    blocked_lo = blocked_lo.min(layer);
                    blocked_hi = blocked_hi.max(layer);
                    continue;
                }
                if span_has(&part_spans, row, col) && !span_has(void.get(layer).map(Vec::as_slice).unwrap_or(&[]), row, col) {
                    part_hits.push((col, row));
                }
            }
        }
        if let Some(slot) = clear.get_mut(layer) {
            *slot = pixels_to_spans(&part_hits);
        }
    }
    if blocked {
        return Err(ResinError::invalid(format!("drain {} is blocked by supports at layers {}–{}", hole.index, blocked_lo + 1, blocked_hi + 1)));
    }
    Ok(clear)
}

fn ensure_on_surface(combined: &PreparedMesh, input: &HollowInput<'_>, hole: &DrainHole) -> Result<()> {
    let grid = combined.grid();
    let h = combined.layer_height_mm();
    let mesh_pt = Vec3::new(hole.x_mm, hole.y_mm, hole.z_mm + input.lift_mm);
    let dist = closest_point(input.part_mesh, mesh_pt).map(|(_, _, d)| d).unwrap_or(f64::MAX);
    let tol = grid.pitch_x_mm.max(grid.pitch_y_mm).max(h);
    if dist > tol + 1e-6 {
        return Err(ResinError::invalid(format!("{} is not on the model surface", hole_at(hole))));
    }
    Ok(())
}

fn hole_at(hole: &DrainHole) -> String {
    format!("drain {} at ({:.3}, {:.3}, {:.3})", hole.index, hole.x_mm, hole.y_mm, hole.z_mm)
}

fn aim_dir(mesh: &Mesh, point: Vec3, outward: Vec3, hole: &DrainHole, step: f64) -> Result<Vec3> {
    let dir = match hole.direction {
        DrainDirection::Down => {
            let down = Vec3::new(0.0, 0.0, -1.0);
            let up = Vec3::new(0.0, 0.0, 1.0);
            if enters(mesh, point, down, step) {
                down
            } else if enters(mesh, point, up, step) {
                up
            } else {
                return Err(ResinError::invalid(format!("{} does not enter the part", hole_at(hole))));
            }
        }
        DrainDirection::Normal => {
            let Some(inward) = outward.scale(-1.0).normalized() else {
                return Err(ResinError::invalid(format!("{} does not enter the part", hole_at(hole))));
            };
            if !enters(mesh, point, inward, step) {
                return Err(ResinError::invalid(format!("{} does not enter the part", hole_at(hole))));
            }
            inward
        }
        DrainDirection::Vector(x, y, z) => {
            let Some(dir) = Vec3::new(x, y, z).normalized() else {
                return Err(ResinError::invalid(format!("{} does not enter the part", hole_at(hole))));
            };
            if !enters(mesh, point, dir, step) {
                return Err(ResinError::invalid(format!("{} does not enter the part", hole_at(hole))));
            }
            dir
        }
    };
    Ok(dir)
}

/// Distance along `dir` from `origin` to the first void voxel, or `None` if the ray leaves first.
fn march(origin: Vec3, dir: Vec3, step: f64, combined: &PreparedMesh, support: Option<&PreparedMesh>, void: &[Vec<Span>]) -> Option<f64> {
    let grid = combined.grid();
    let max_t = combined.height_mm() + grid.pitch_x_mm * f64::from(grid.width) + grid.pitch_y_mm * f64::from(grid.height);
    let mut t = -step;
    let mut entered = false;
    let mut steps = 0usize;
    while t <= max_t && steps < 1_000_000 {
        steps += 1;
        let p = origin.add(dir.scale(t));
        match classify(p, combined, support, void) {
            Class::Void => return Some(t.max(0.0)),
            Class::Material => entered = true,
            Class::Air if entered => return None,
            Class::Air => {}
        }
        t += step;
    }
    None
}

enum Class {
    Air,
    Material,
    Void,
}

fn classify(p: Vec3, combined: &PreparedMesh, support: Option<&PreparedMesh>, void: &[Vec<Span>]) -> Class {
    let grid = combined.grid();
    let h = combined.layer_height_mm();
    if p.z < 0.0 || p.z >= combined.height_mm() + h {
        return Class::Air;
    }
    let layer = (p.z / h).floor().max(0.0) as usize;
    if layer >= combined.layer_count() {
        return Class::Air;
    }
    let Some((col, row)) = pixel_at(p, grid) else {
        return Class::Air;
    };
    if span_has(void.get(layer).map(Vec::as_slice).unwrap_or(&[]), row, col) {
        return Class::Void;
    }
    let part_like = span_has(&combined.layer_spans(layer), row, col);
    let in_support = support.is_some_and(|mesh| span_has(&mesh.layer_spans(layer), row, col));
    if part_like || in_support { Class::Material } else { Class::Air }
}

fn pixel_at(p: Vec3, grid: SliceGrid) -> Option<(u32, u32)> {
    let cx = f64::from(grid.width) / 2.0;
    let cy = f64::from(grid.height) / 2.0;
    let px = cx + p.x / grid.pitch_x_mm;
    let py = cy - p.y / grid.pitch_y_mm;
    if px < 0.0 || py < 0.0 {
        return None;
    }
    let col = px.floor() as u32;
    let row = py.floor() as u32;
    if col >= grid.width || row >= grid.height { None } else { Some((col, row)) }
}

fn pixel_center(col: u32, row: u32, layer: usize, grid: SliceGrid, h: f64) -> Vec3 {
    let cx = f64::from(grid.width) / 2.0;
    let cy = f64::from(grid.height) / 2.0;
    Vec3::new((f64::from(col) + 0.5 - cx) * grid.pitch_x_mm, (cy - (f64::from(row) + 0.5)) * grid.pitch_y_mm, (layer as f64 + 0.5) * h)
}

fn cols_covering(x0: f64, x1: f64, grid: SliceGrid) -> (u32, u32) {
    let cx = f64::from(grid.width) / 2.0;
    let a = (cx + x0 / grid.pitch_x_mm).floor().max(0.0) as u32;
    let b = (cx + x1 / grid.pitch_x_mm).ceil().clamp(0.0, f64::from(grid.width)) as u32;
    (a.min(grid.width), b.max(a).min(grid.width))
}

fn rows_covering(y0: f64, y1: f64, grid: SliceGrid) -> (u32, u32) {
    // Image row grows as model Y falls, so the higher Y is the smaller row.
    let cy = f64::from(grid.height) / 2.0;
    let r_at = |y: f64| cy - y / grid.pitch_y_mm;
    let lo = r_at(y1).floor().max(0.0);
    let hi = r_at(y0).ceil();
    let a = lo as u32;
    let b = hi.clamp(0.0, f64::from(grid.height)) as u32;
    (a.min(grid.height), b.max(a).min(grid.height))
}

fn dist_to_segment(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let ab = b.sub(a);
    let len2 = ab.length_sq();
    if len2 < 1e-18 {
        return p.sub(a).length();
    }
    let t = (p.sub(a).dot(ab) / len2).clamp(0.0, 1.0);
    p.sub(a.add(ab.scale(t))).length()
}

fn span_has(spans: &[Span], row: u32, col: u32) -> bool {
    crate::slice::span_contains(spans, row, col)
}

fn enters(mesh: &Mesh, point: Vec3, dir: Vec3, step: f64) -> bool {
    point_inside(mesh, point.add(dir.scale(step.max(1e-4))))
}

fn point_inside(mesh: &Mesh, p: Vec3) -> bool {
    let dir = Vec3::new(1.0, 1.0e-4, 2.0e-4);
    let mut hits = 0i32;
    for tri in mesh.triangles() {
        if ray_triangle(*tri, p, dir) {
            hits += 1;
        }
    }
    hits % 2 == 1
}

fn ray_triangle(tri: Triangle, origin: Vec3, dir: Vec3) -> bool {
    let e1 = tri.b.sub(tri.a);
    let e2 = tri.c.sub(tri.a);
    let pvec = dir.cross(e2);
    let det = e1.dot(pvec);
    if det.abs() < 1e-12 {
        return false;
    }
    let inv = 1.0 / det;
    let tvec = origin.sub(tri.a);
    let u = tvec.dot(pvec) * inv;
    if !(0.0..=1.0).contains(&u) {
        return false;
    }
    let qvec = tvec.cross(e1);
    let v = dir.dot(qvec) * inv;
    if v < 0.0 || u + v > 1.0 {
        return false;
    }
    let t = e2.dot(qvec) * inv;
    t > 1e-8
}

fn closest_point(mesh: &Mesh, p: Vec3) -> Option<(Vec3, Vec3, f64)> {
    let mut best: Option<(Vec3, Vec3, f64)> = None;
    for tri in mesh.triangles() {
        let Some(normal) = tri.normal() else {
            continue;
        };
        let q = closest_on_triangle(p, *tri);
        let d = q.sub(p).length();
        if best.is_none_or(|(_, _, bd)| d < bd) {
            best = Some((q, normal, d));
        }
    }
    best
}

fn closest_on_triangle(p: Vec3, tri: Triangle) -> Vec3 {
    let ab = tri.b.sub(tri.a);
    let ac = tri.c.sub(tri.a);
    let ap = p.sub(tri.a);
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return tri.a;
    }
    let bp = p.sub(tri.b);
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return tri.b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return tri.a.add(ab.scale(v));
    }
    let cp = p.sub(tri.c);
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return tri.c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return tri.a.add(ac.scale(w));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return tri.b.add(tri.c.sub(tri.b).scale(w));
    }
    let denom = va + vb + vc;
    if denom.abs() < 1e-18 {
        return tri.a;
    }
    let v = vb / denom;
    let w = vc / denom;
    tri.a.add(ab.scale(v)).add(ac.scale(w))
}

/// Place a mesh the way [`PreparedMesh::new`] would, for tests and the part/support split.
pub fn prepare_in_frame(mesh: &Mesh, frame: &PreparedMesh, plate_height_mm: f64) -> Result<PreparedMesh> {
    PreparedMesh::with_frame(
        mesh,
        frame.grid(),
        plate_height_mm,
        frame.layer_height_mm(),
        frame.xy_shift_mm(),
        frame.z_origin_mm(),
        frame.layer_count(),
    )
}
