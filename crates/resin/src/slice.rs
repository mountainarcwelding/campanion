//! Slice a triangle mesh into per-layer pixel spans.
//!
//! Layer `i` is sampled at the plane `z = (i + 0.5) * layer_height` above the build plate. Each
//! triangle that crosses the plane contributes one directed segment (interior on its left, from the
//! triangle normal). Segments are scan-converted at pixel-row centres and filled by non-zero
//! winding, so overlapping shells (a body touching its supports) merge instead of cancelling.
//! Pixels are fully on or fully off unless anti-aliasing is requested. Anti-aliasing is grow-only:
//! a pixel that is on stays fully on (15), and a pixel that is off can gain a lower grey when the
//! outline covers part of it. It is off unless the caller asks, and whether a printer shows that
//! grey as dimmer light is not printer-tested.
//!
//! Image axes: pixel column grows with model +X and pixel row grows with model -Y, so +Y points to
//! the top of the image. Whether that matches how the printer's screen is mounted has not been
//! checked against a printed part.

use campanion_mesh::{Mesh, Triangle, Vec3};

use crate::error::{ResinError, Result};

/// Most layers we will produce.
pub const MAX_LAYERS: usize = 60_000;
/// Most (triangle, layer) pairs we will bucket.
const MAX_PAIRS: usize = 400_000_000;

/// Pixel grid of the LCD, with the physical pixel pitch in millimetres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SliceGrid {
    pub width: u32,
    pub height: u32,
    pub pitch_x_mm: f64,
    pub pitch_y_mm: f64,
}

/// Where the model goes on the plate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Placement {
    /// Centre the model's XY bounds on the plate centre.
    Center,
    /// Use the mesh XY as millimetres from the plate centre.
    Keep,
}

/// Horizontal run of lit pixels: row, first column, one past the last column.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Span {
    pub row: u32,
    pub start: u32,
    pub end: u32,
}

/// A mesh moved onto the plate with the bottom at Z = 0, ready to slice.
#[derive(Debug, Clone)]
pub struct PreparedMesh {
    grid: SliceGrid,
    layer_height: f64,
    layer_count: usize,
    triangles: Vec<[f64; 9]>,
    buckets: Vec<Vec<u32>>,
    height_mm: f64,
    shift: (f64, f64),
    /// Mesh Z that sits on the plate. Vertex plate-Z is `v.z - z_origin`.
    z_origin: f64,
}

impl PreparedMesh {
    /// Place `mesh` on the plate. Fails when it does not fit the plate (it is never clipped).
    pub fn new(mesh: &Mesh, grid: SliceGrid, plate_height_mm: f64, layer_height_mm: f64, placement: Placement) -> Result<Self> {
        if !(layer_height_mm.is_finite() && layer_height_mm > 0.0 && layer_height_mm <= 1.0) {
            return Err(ResinError::invalid("layer height must be above 0 and at most 1 mm"));
        }
        if grid.width == 0 || grid.height == 0 || !(grid.pitch_x_mm > 0.0 && grid.pitch_y_mm > 0.0) {
            return Err(ResinError::invalid("bad pixel grid"));
        }
        let bounds = mesh.bounds().map_err(|err| ResinError::invalid(format!("mesh: {err}")))?;
        let (min, max) = (bounds.min(), bounds.max());
        let (shift_x, shift_y) = match placement {
            Placement::Center => (-(min.x + max.x) / 2.0, -(min.y + max.y) / 2.0),
            Placement::Keep => (0.0, 0.0),
        };
        let half_w = f64::from(grid.width) * grid.pitch_x_mm / 2.0;
        let half_h = f64::from(grid.height) * grid.pitch_y_mm / 2.0;
        let (lo_x, hi_x, lo_y, hi_y) = (min.x + shift_x, max.x + shift_x, min.y + shift_y, max.y + shift_y);
        if lo_x < -half_w || hi_x > half_w || lo_y < -half_h || hi_y > half_h {
            return Err(ResinError::invalid(format!(
                "model is {:.2} x {:.2} mm after placement and does not fit the {:.1} x {:.1} mm plate",
                hi_x - lo_x,
                hi_y - lo_y,
                half_w * 2.0,
                half_h * 2.0
            )));
        }
        let height_mm = max.z - min.z;
        if !(height_mm > 0.0) {
            return Err(ResinError::invalid("model has no height"));
        }
        if height_mm > plate_height_mm {
            return Err(ResinError::invalid(format!("model is {height_mm:.2} mm tall; the machine allows {plate_height_mm:.1} mm")));
        }
        let layer_count = layer_count_for(height_mm, layer_height_mm)?;
        Self::with_frame(mesh, grid, plate_height_mm, layer_height_mm, (shift_x, shift_y), min.z, layer_count)
    }

    /// Slice `mesh` in a frame already chosen for another mesh (the part, beside its raft).
    ///
    /// `shift` and `z_origin` are the combined mesh's placement, and `layer_count` is that
    /// mesh's layer count. The part then lands on the same pixels as it does inside the
    /// combined slice. `layer_count` is not taken from this mesh's own height.
    pub fn with_frame(
        mesh: &Mesh,
        grid: SliceGrid,
        plate_height_mm: f64,
        layer_height_mm: f64,
        shift: (f64, f64),
        z_origin: f64,
        layer_count: usize,
    ) -> Result<Self> {
        if !(layer_height_mm.is_finite() && layer_height_mm > 0.0 && layer_height_mm <= 1.0) {
            return Err(ResinError::invalid("layer height must be above 0 and at most 1 mm"));
        }
        if grid.width == 0 || grid.height == 0 || !(grid.pitch_x_mm > 0.0 && grid.pitch_y_mm > 0.0) {
            return Err(ResinError::invalid("bad pixel grid"));
        }
        if layer_count == 0 || layer_count > MAX_LAYERS {
            return Err(ResinError::invalid(format!("{layer_count} layers is out of range (1 to {MAX_LAYERS})")));
        }
        let bounds = mesh.bounds().map_err(|err| ResinError::invalid(format!("mesh: {err}")))?;
        let (min, max) = (bounds.min(), bounds.max());
        let (shift_x, shift_y) = shift;
        let half_w = f64::from(grid.width) * grid.pitch_x_mm / 2.0;
        let half_h = f64::from(grid.height) * grid.pitch_y_mm / 2.0;
        let (lo_x, hi_x, lo_y, hi_y) = (min.x + shift_x, max.x + shift_x, min.y + shift_y, max.y + shift_y);
        if lo_x < -half_w || hi_x > half_w || lo_y < -half_h || hi_y > half_h {
            return Err(ResinError::invalid(format!(
                "model is {:.2} x {:.2} mm after placement and does not fit the {:.1} x {:.1} mm plate",
                hi_x - lo_x,
                hi_y - lo_y,
                half_w * 2.0,
                half_h * 2.0
            )));
        }
        let height_mm = max.z - z_origin;
        if !(height_mm > 0.0) || min.z - z_origin < -1e-6 {
            return Err(ResinError::invalid("model has no height"));
        }
        if height_mm > plate_height_mm {
            return Err(ResinError::invalid(format!("model is {height_mm:.2} mm tall; the machine allows {plate_height_mm:.1} mm")));
        }
        // The top sample can sit a couple of ulps above `height_mm` (1.025 / 0.05). Those
        // triangles still belong on that layer; `layer_spans` samples it on the top face.
        let top_tol = (height_mm + layer_height_mm).max(1.0) * 1e-9;
        let top_sample = (layer_count as f64 - 0.5) * layer_height_mm;
        let snap_top = top_sample > height_mm && top_sample <= height_mm + top_tol;

        let cx = f64::from(grid.width) / 2.0;
        let cy = f64::from(grid.height) / 2.0;
        let to_px = |v: Vec3| -> (f64, f64, f64) { (cx + (v.x + shift_x) / grid.pitch_x_mm, cy - (v.y + shift_y) / grid.pitch_y_mm, v.z - z_origin) };
        let mut triangles = Vec::with_capacity(mesh.triangles().len());
        let mut buckets: Vec<Vec<u32>> = vec![Vec::new(); layer_count];
        let mut pairs = 0usize;
        for (index, tri) in mesh.triangles().iter().enumerate() {
            let (a, b, c) = (to_px(tri.a), to_px(tri.b), to_px(tri.c));
            let n = model_normal_xy(tri);
            triangles.push([a.0, a.1, a.2, b.0, b.1, b.2, c.0, c.1, c.2]);
            let (z_lo, z_hi) = (a.2.min(b.2).min(c.2), a.2.max(b.2).max(c.2));
            if n.is_none() || z_lo >= z_hi {
                continue;
            }
            // Layers i with z_lo < (i + 0.5) h <= z_hi.
            let mut first = ((z_lo / layer_height_mm - 0.5).floor() + 1.0).max(0.0) as usize;
            let last_f = (z_hi / layer_height_mm - 0.5).floor();
            if last_f < 0.0 {
                continue;
            }
            let mut last = (last_f as usize).min(layer_count - 1);
            if snap_top && z_hi + top_tol >= height_mm && z_lo < height_mm {
                if first > last {
                    first = layer_count - 1;
                    last = layer_count - 1;
                } else if last + 1 < layer_count {
                    last = layer_count - 1;
                }
            }
            if first > last {
                continue;
            }
            pairs += last - first + 1;
            if pairs > MAX_PAIRS {
                return Err(ResinError::invalid("mesh is too large to slice"));
            }
            let id = u32::try_from(index).map_err(|_| ResinError::invalid("too many triangles"))?;
            for layer in first..=last {
                if let Some(bucket) = buckets.get_mut(layer) {
                    bucket.push(id);
                }
            }
        }
        Ok(Self { grid, layer_height: layer_height_mm, layer_count, triangles, buckets, height_mm, shift: (shift_x, shift_y), z_origin })
    }

    pub fn layer_count(&self) -> usize {
        self.layer_count
    }

    pub fn layer_height_mm(&self) -> f64 {
        self.layer_height
    }

    pub fn height_mm(&self) -> f64 {
        self.height_mm
    }

    pub fn grid(&self) -> SliceGrid {
        self.grid
    }

    /// XY shift applied to the mesh, in millimetres.
    pub fn xy_shift_mm(&self) -> (f64, f64) {
        self.shift
    }

    /// Mesh Z placed at the plate, in millimetres.
    pub fn z_origin_mm(&self) -> f64 {
        self.z_origin
    }

    /// Lit pixel spans for layer `index`, sorted by row then column.
    pub fn layer_spans(&self, index: usize) -> Vec<Span> {
        let Some(bucket) = self.buckets.get(index) else {
            return Vec::new();
        };
        let mut zc = (index as f64 + 0.5) * self.layer_height;
        if index + 1 == self.layer_count {
            let tol = (self.height_mm + self.layer_height).max(1.0) * 1e-9;
            if zc > self.height_mm && zc <= self.height_mm + tol {
                zc = self.height_mm;
            }
        }
        let rows = f64::from(self.grid.height);
        let mut crossings: Vec<(u32, f64, i8)> = Vec::new();
        for &id in bucket {
            let Some(t) = self.triangles.get(id as usize) else {
                continue;
            };
            let v = [(t[0], t[1], t[2]), (t[3], t[4], t[5]), (t[6], t[7], t[8])];
            let above = [v[0].2 >= zc, v[1].2 >= zc, v[2].2 >= zc];
            let mut pts: [(f64, f64); 2] = [(0.0, 0.0); 2];
            let mut found = 0usize;
            for (i, j) in [(0usize, 1usize), (1, 2), (2, 0)] {
                if above[i] != above[j] && found < 2 {
                    let (p, q) = (v[i], v[j]);
                    let s = (zc - p.2) / (q.2 - p.2);
                    if let Some(slot) = pts.get_mut(found) {
                        *slot = (p.0 + (q.0 - p.0) * s, p.1 + (q.1 - p.1) * s);
                    }
                    found += 1;
                }
            }
            if found != 2 {
                continue;
            }
            // Orient every segment by the triangle normal computed in pixel space. The Y flip
            // mirrors that normal the same way for every triangle, so the interior stays on one
            // side. Non-zero winding does not care which side that is.
            let e1 = (v[1].0 - v[0].0, v[1].1 - v[0].1, v[1].2 - v[0].2);
            let e2 = (v[2].0 - v[0].0, v[2].1 - v[0].1, v[2].2 - v[0].2);
            let nx = e1.1 * e2.2 - e1.2 * e2.1;
            let ny = e1.2 * e2.0 - e1.0 * e2.2;
            let (p0, p1) = (pts[0], pts[1]);
            let dir = (-ny, nx);
            let (a, b) = if (p1.0 - p0.0) * dir.0 + (p1.1 - p0.1) * dir.1 >= 0.0 { (p0, p1) } else { (p1, p0) };
            if (b.1 - a.1).abs() < f64::EPSILON {
                continue;
            }
            let weight: i8 = if b.1 > a.1 { 1 } else { -1 };
            let (y_lo, y_hi) = (a.1.min(b.1), a.1.max(b.1));
            let first = ((y_lo - 0.5).ceil()).max(0.0);
            let last = ((y_hi - 0.5).ceil() - 1.0).min(rows - 1.0);
            let slope = (b.0 - a.0) / (b.1 - a.1);
            let mut row = first;
            while row <= last {
                let yc = row + 0.5;
                crossings.push((row as u32, a.0 + (yc - a.1) * slope, weight));
                row += 1.0;
            }
        }
        crossings.sort_unstable_by(|l, r| l.0.cmp(&r.0).then(l.1.total_cmp(&r.1)));
        let width = f64::from(self.grid.width);
        let mut spans = Vec::new();
        let mut i = 0usize;
        while i < crossings.len() {
            let row = crossings.get(i).map_or(0, |c| c.0);
            let mut wind = 0i32;
            let mut start_x = 0.0f64;
            while let Some(&(r, x, w)) = crossings.get(i) {
                if r != row {
                    break;
                }
                let before = wind;
                wind += i32::from(w);
                if before == 0 && wind != 0 {
                    start_x = x;
                } else if before != 0 && wind == 0 {
                    let c0 = (start_x - 0.5).ceil().clamp(0.0, width);
                    let c1 = (x - 0.5).ceil().clamp(0.0, width);
                    if c1 > c0 {
                        spans.push(Span { row, start: c0 as u32, end: c1 as u32 });
                    }
                }
                i += 1;
            }
        }
        spans
    }

    /// Lit pixel count of a span list.
    pub fn lit_pixels(spans: &[Span]) -> u64 {
        spans.iter().map(|s| u64::from(s.end - s.start)).sum()
    }

    /// Off pixels this layer's outline partly covers. Lit pixels are omitted.
    ///
    /// Coverage is the fraction of [`AA_SUBROWS`] horizontal samples through the pixel square.
    /// A centre outside the solid keeps that fraction at about one half or below for a single edge.
    pub fn partial_coverage(&self, index: usize) -> Vec<PartialPixel> {
        let lit = self.layer_spans(index);
        let mut zc = (index as f64 + 0.5) * self.layer_height;
        if index + 1 == self.layer_count {
            let tol = (self.height_mm + self.layer_height).max(1.0) * 1e-9;
            if zc > self.height_mm && zc <= self.height_mm + tol {
                zc = self.height_mm;
            }
        }
        let segments = plane_segments(&self.triangles, self.buckets.get(index).map(Vec::as_slice).unwrap_or(&[]), zc);
        if segments.is_empty() {
            return Vec::new();
        }
        let rows_n = self.grid.height;
        let cols_n = self.grid.width;
        let mut hits: Vec<Hit> = Vec::new();
        for seg in &segments {
            let (y_lo, y_hi) = (seg.ay.min(seg.by), seg.ay.max(seg.by));
            if y_hi - y_lo < 1e-12 {
                continue;
            }
            let row0 = (y_lo.floor() as i64).clamp(0, i64::from(rows_n) - 1);
            let row1 = (y_hi.ceil() as i64 - 1).clamp(0, i64::from(rows_n) - 1);
            let weight: i8 = if seg.by > seg.ay { 1 } else { -1 };
            let slope = (seg.bx - seg.ax) / (seg.by - seg.ay);
            for row in row0..=row1 {
                for sub in 0..AA_SUBROWS {
                    let y = row as f64 + (sub as f64 + 0.5) / AA_SUBROWS as f64;
                    if y <= y_lo || y > y_hi {
                        continue;
                    }
                    let x = seg.ax + (y - seg.ay) * slope;
                    hits.push(Hit { row: row as u32, sub: sub as u8, x, w: weight });
                }
            }
        }
        hits.sort_unstable_by(|l, r| l.row.cmp(&r.row).then(l.sub.cmp(&r.sub)).then(l.x.total_cmp(&r.x)));
        let mut acc: Vec<(u32, u32, f64)> = Vec::new();
        let mut i = 0usize;
        while i < hits.len() {
            let row = hits.get(i).map_or(0, |h| h.row);
            let sub = hits.get(i).map_or(0, |h| h.sub);
            let mut wind = 0i32;
            let mut start_x = 0.0f64;
            while let Some(hit) = hits.get(i) {
                if hit.row != row || hit.sub != sub {
                    break;
                }
                let before = wind;
                wind += i32::from(hit.w);
                if before == 0 && wind != 0 {
                    start_x = hit.x;
                } else if before != 0 && wind == 0 {
                    add_coverage(&mut acc, row, start_x, hit.x, cols_n);
                }
                i += 1;
            }
        }
        acc.sort_unstable_by(|l, r| l.0.cmp(&r.0).then(l.1.cmp(&r.1)));
        let mut out = Vec::new();
        let mut j = 0usize;
        while j < acc.len() {
            let Some(&(row, col, _)) = acc.get(j) else {
                break;
            };
            let mut covered = 0.0f64;
            while let Some(&(r, c, len)) = acc.get(j) {
                if r != row || c != col {
                    break;
                }
                covered += len;
                j += 1;
            }
            if span_contains(&lit, row, col) {
                continue;
            }
            let coverage = covered / AA_SUBROWS as f64;
            if coverage > 0.0 {
                out.push(PartialPixel { row, col, coverage });
            }
        }
        out
    }
}

fn model_normal_xy(tri: &Triangle) -> Option<(f64, f64)> {
    let n = tri.normal()?;
    if n.x.hypot(n.y) < 1e-12 { None } else { Some((n.x, n.y)) }
}

/// How many layers to sample for a model of `height_mm`.
///
/// Layer `i` is the plane `z = (i + 0.5) * h`. The count is `floor(height / h - 0.5) + 1`
/// (at least 1 when the height is positive), so the last sample is not above the mesh.
/// A remainder in `(0, 0.5)` used to round up and expose an empty layer past the top.
/// Values within a few ulps of the mesh top still count as on the mesh: `1.025 / 0.05` is
/// not an exact 20.5 in `f64`.
pub(crate) fn layer_count_for(height_mm: f64, layer_height_mm: f64) -> Result<usize> {
    let tol = (height_mm.abs() + layer_height_mm).max(1.0) * 1e-9;
    let mut n = (height_mm / layer_height_mm - 0.5).floor() + 1.0;
    if !n.is_finite() || n < 1.0 {
        n = 1.0;
    }
    while n > 1.0 && (n - 0.5) * layer_height_mm > height_mm + tol {
        n -= 1.0;
    }
    while n < MAX_LAYERS as f64 && (n + 0.5) * layer_height_mm <= height_mm + tol {
        n += 1.0;
    }
    if !(n >= 1.0) || n > MAX_LAYERS as f64 {
        return Err(ResinError::invalid(format!("{n} layers is out of range (1 to {MAX_LAYERS})")));
    }
    Ok(n as usize)
}

/// Merge touching spans on the same row and encode them as a layer image.
pub fn encode_spans(spans: &[Span], width: u32, height: u32) -> Result<Vec<u8>> {
    use crate::pw0::{MAX_GRAY, RunWriter};
    let w = u64::from(width);
    let total = w * u64::from(height);
    let mut writer = RunWriter::new();
    let mut cursor = 0u64;
    for span in spans {
        if span.row >= height || span.end > width || span.start >= span.end {
            return Err(ResinError::invalid("span is outside the image"));
        }
        let begin = u64::from(span.row) * w + u64::from(span.start);
        let end = u64::from(span.row) * w + u64::from(span.end);
        if begin < cursor {
            return Err(ResinError::invalid("spans overlap or are out of order"));
        }
        writer.push(0, begin - cursor)?;
        writer.push(MAX_GRAY, end - begin)?;
        cursor = end;
    }
    writer.push(0, total - cursor)?;
    Ok(writer.finish())
}

/// Sub-rows sampled through each pixel when estimating anti-alias coverage.
/// A geometry sampling constant, not a user setting.
pub const AA_SUBROWS: usize = 8;

/// An off pixel the outline partly covers.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PartialPixel {
    pub row: u32,
    pub col: u32,
    pub coverage: f64,
}

/// A run of one grey value. 15 is fully on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ValueSpan {
    pub row: u32,
    pub start: u32,
    pub end: u32,
    pub value: u8,
}

struct Seg {
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
}

struct Hit {
    row: u32,
    sub: u8,
    x: f64,
    w: i8,
}

fn plane_segments(triangles: &[[f64; 9]], bucket: &[u32], zc: f64) -> Vec<Seg> {
    let mut out = Vec::new();
    for &id in bucket {
        let Some(t) = triangles.get(id as usize) else {
            continue;
        };
        let v = [(t[0], t[1], t[2]), (t[3], t[4], t[5]), (t[6], t[7], t[8])];
        let above = [v[0].2 >= zc, v[1].2 >= zc, v[2].2 >= zc];
        let mut pts: [(f64, f64); 2] = [(0.0, 0.0); 2];
        let mut found = 0usize;
        for (i, j) in [(0usize, 1usize), (1, 2), (2, 0)] {
            if above[i] != above[j] && found < 2 {
                let (p, q) = (v[i], v[j]);
                let denom = q.2 - p.2;
                if denom.abs() < 1e-15 {
                    continue;
                }
                let s = (zc - p.2) / denom;
                if let Some(slot) = pts.get_mut(found) {
                    *slot = (p.0 + (q.0 - p.0) * s, p.1 + (q.1 - p.1) * s);
                }
                found += 1;
            }
        }
        if found != 2 {
            continue;
        }
        let e1 = (v[1].0 - v[0].0, v[1].1 - v[0].1, v[1].2 - v[0].2);
        let e2 = (v[2].0 - v[0].0, v[2].1 - v[0].1, v[2].2 - v[0].2);
        let nx = e1.1 * e2.2 - e1.2 * e2.1;
        let ny = e1.2 * e2.0 - e1.0 * e2.2;
        let (p0, p1) = (pts[0], pts[1]);
        let dir = (-ny, nx);
        let (a, b) = if (p1.0 - p0.0) * dir.0 + (p1.1 - p0.1) * dir.1 >= 0.0 { (p0, p1) } else { (p1, p0) };
        if (b.1 - a.1).abs() < f64::EPSILON {
            continue;
        }
        out.push(Seg { ax: a.0, ay: a.1, bx: b.0, by: b.1 });
    }
    out
}

fn add_coverage(acc: &mut Vec<(u32, u32, f64)>, row: u32, x0: f64, x1: f64, cols: u32) {
    if !(x1 > x0) {
        return;
    }
    let mut col = x0.floor().max(0.0) as u32;
    if col >= cols {
        return;
    }
    while (col as f64) < x1 && col < cols {
        let left = (col as f64).max(x0);
        let right = (col as f64 + 1.0).min(x1);
        if right > left {
            acc.push((row, col, right - left));
        }
        col = col.saturating_add(1);
    }
}

/// Grey from a covered fraction. Values below `min_grey` are 0. An off pixel is never raised to 15.
pub fn coverage_to_grey(coverage: f64, min_grey: u8) -> u8 {
    if !(coverage.is_finite() && coverage > 0.0 && (1..=14).contains(&min_grey)) {
        return 0;
    }
    let g = (15.0 * coverage).round();
    if g < f64::from(min_grey) {
        return 0;
    }
    if g >= 15.0 { 14 } else { g as u8 }
}

/// Build grey runs: lit spans stay 15, partial off pixels get their grey, `blocked` stays off.
pub fn antialias_spans(lit: &[Span], partial: &[PartialPixel], blocked: &[Span], min_grey: u8) -> Vec<ValueSpan> {
    let mut pixels: Vec<(u32, u32, u8)> = Vec::new();
    for px in partial {
        let g = coverage_to_grey(px.coverage, min_grey);
        if g == 0 || span_contains(lit, px.row, px.col) || span_contains(blocked, px.row, px.col) {
            continue;
        }
        pixels.push((px.row, px.col, g));
    }
    pixels.sort_unstable_by(|l, r| l.0.cmp(&r.0).then(l.1.cmp(&r.1)));
    let mut greys: Vec<Span> = Vec::new();
    let mut values: Vec<u8> = Vec::new();
    let mut run: Option<(Span, u8)> = None;
    for (row, col, g) in pixels {
        if let Some((span, gv)) = run.as_mut()
            && span.row == row
            && *gv == g
            && span.end == col
        {
            span.end = col + 1;
        } else {
            if let Some((span, gv)) = run.take() {
                greys.push(span);
                values.push(gv);
            }
            run = Some((Span { row, start: col, end: col + 1 }, g));
        }
    }
    if let Some((span, gv)) = run {
        greys.push(span);
        values.push(gv);
    }
    let mut out = Vec::new();
    let mut g = 0usize;
    for span in lit {
        while greys.get(g).is_some_and(|s| s.row < span.row || (s.row == span.row && s.end <= span.start)) {
            if let (Some(gs), Some(&gv)) = (greys.get(g), values.get(g)) {
                out.push(ValueSpan { row: gs.row, start: gs.start, end: gs.end, value: gv });
            }
            g += 1;
        }
        out.push(ValueSpan { row: span.row, start: span.start, end: span.end, value: crate::pw0::MAX_GRAY });
        while greys.get(g).is_some_and(|s| s.row == span.row && s.start < span.end) {
            g += 1;
        }
    }
    while g < greys.len() {
        if let (Some(gs), Some(&gv)) = (greys.get(g), values.get(g)) {
            out.push(ValueSpan { row: gs.row, start: gs.start, end: gs.end, value: gv });
        }
        g += 1;
    }
    out
}

/// True when `col` lies in a span on `row`.
pub fn span_contains(spans: &[Span], row: u32, col: u32) -> bool {
    for span in spans {
        if span.row < row {
            continue;
        }
        if span.row > row {
            break;
        }
        if col < span.start {
            break;
        }
        if col < span.end {
            return true;
        }
    }
    false
}

fn row_groups(spans: &[Span]) -> Vec<(u32, Vec<(u32, u32)>)> {
    let mut out: Vec<(u32, Vec<(u32, u32)>)> = Vec::new();
    for span in spans {
        if span.start >= span.end {
            continue;
        }
        if let Some((row, iv)) = out.last_mut()
            && *row == span.row
        {
            iv.push((span.start, span.end));
        } else {
            out.push((span.row, vec![(span.start, span.end)]));
        }
    }
    for (_, iv) in &mut out {
        merge_intervals(iv);
    }
    out
}

fn merge_intervals(iv: &mut Vec<(u32, u32)>) {
    if iv.len() < 2 {
        return;
    }
    iv.sort_unstable_by_key(|p| p.0);
    let mut merged = Vec::with_capacity(iv.len());
    for (s, e) in iv.iter().copied() {
        if let Some((_, last_e)) = merged.last_mut()
            && s <= *last_e
        {
            *last_e = (*last_e).max(e);
        } else {
            merged.push((s, e));
        }
    }
    *iv = merged;
}

fn spans_from_groups(groups: Vec<(u32, Vec<(u32, u32)>)>) -> Vec<Span> {
    let mut out = Vec::new();
    for (row, iv) in groups {
        for (start, end) in iv {
            if end > start {
                out.push(Span { row, start, end });
            }
        }
    }
    out
}

/// Union of two span lists.
pub fn union_spans(a: &[Span], b: &[Span]) -> Vec<Span> {
    let mut all = Vec::with_capacity(a.len() + b.len());
    all.extend_from_slice(a);
    all.extend_from_slice(b);
    all.sort_unstable_by(|l, r| l.row.cmp(&r.row).then(l.start.cmp(&r.start)));
    spans_from_groups(row_groups(&all))
}

/// `base` with `cut` removed.
pub fn subtract_spans(base: &[Span], cut: &[Span]) -> Vec<Span> {
    let left = row_groups(base);
    let right = row_groups(cut);
    let mut out = Vec::new();
    let mut j = 0usize;
    for (row, iv) in left {
        while right.get(j).is_some_and(|(r, _)| *r < row) {
            j += 1;
        }
        let cut_iv = if right.get(j).is_some_and(|(r, _)| *r == row) { right.get(j).map(|(_, iv)| iv.as_slice()).unwrap_or(&[]) } else { &[] };
        for (start, end) in subtract_intervals(&iv, cut_iv) {
            out.push(Span { row, start, end });
        }
    }
    out
}

fn subtract_intervals(base: &[(u32, u32)], cut: &[(u32, u32)]) -> Vec<(u32, u32)> {
    let mut out = Vec::new();
    for &(s, e) in base {
        let mut cursor = s;
        for &(cs, ce) in cut {
            if ce <= cursor {
                continue;
            }
            if cs >= e {
                break;
            }
            if cs > cursor {
                out.push((cursor, cs.min(e)));
            }
            cursor = cursor.max(ce);
            if cursor >= e {
                break;
            }
        }
        if cursor < e {
            out.push((cursor, e));
        }
    }
    out
}

/// Intersection of two span lists.
pub fn intersect_spans(a: &[Span], b: &[Span]) -> Vec<Span> {
    let left = row_groups(a);
    let right = row_groups(b);
    let mut out = Vec::new();
    let mut j = 0usize;
    for (row, iv) in left {
        while right.get(j).is_some_and(|(r, _)| *r < row) {
            j += 1;
        }
        let Some((r, other)) = right.get(j) else {
            continue;
        };
        if *r != row {
            continue;
        }
        let mut p = 0usize;
        for (s, e) in iv {
            while other.get(p).is_some_and(|(_, ce)| *ce <= s) {
                p += 1;
            }
            let mut q = p;
            while let Some(&(cs, ce)) = other.get(q) {
                if cs >= e {
                    break;
                }
                let lo = s.max(cs);
                let hi = e.min(ce);
                if hi > lo {
                    out.push(Span { row, start: lo, end: hi });
                }
                q += 1;
            }
        }
    }
    out
}

/// Encode runs that may use greys 1 to 14 as well as 0 and 15.
pub fn encode_value_spans(spans: &[ValueSpan], width: u32, height: u32) -> Result<Vec<u8>> {
    use crate::pw0::RunWriter;
    let w = u64::from(width);
    let total = w * u64::from(height);
    let mut writer = RunWriter::new();
    let mut cursor = 0u64;
    for span in spans {
        if span.row >= height || span.end > width || span.start >= span.end || span.value > crate::pw0::MAX_GRAY {
            return Err(ResinError::invalid("span is outside the image"));
        }
        let begin = u64::from(span.row) * w + u64::from(span.start);
        let end = u64::from(span.row) * w + u64::from(span.end);
        if begin < cursor {
            return Err(ResinError::invalid("spans overlap or are out of order"));
        }
        writer.push(0, begin - cursor)?;
        writer.push(span.value, end - begin)?;
        cursor = end;
    }
    writer.push(0, total - cursor)?;
    Ok(writer.finish())
}

/// Dense 0/15 bitmap of a span list, for tests and tools.
pub fn spans_to_dense(spans: &[Span], width: u32, height: u32) -> Vec<u8> {
    let mut out = vec![0u8; width as usize * height as usize];
    for s in spans {
        let base = s.row as usize * width as usize;
        if let Some(slice) = out.get_mut(base + s.start as usize..base + s.end as usize) {
            slice.fill(crate::pw0::MAX_GRAY);
        }
    }
    out
}
