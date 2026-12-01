//! Mesh in, `.pm7m` bytes out.

use campanion_mesh::Mesh;

use crate::error::Result;
use crate::layer_islands::{IslandTracker, SliceIslands};
use crate::pm7m::{MachineSpec, ResinSettings, WriteInput, make_previews, write_pm7m};
use crate::slice::{Placement, PreparedMesh, encode_spans};

/// What a build produced besides the file bytes.
#[derive(Debug, Clone, PartialEq)]
pub struct BuildReport {
    pub layers: usize,
    pub height_mm: f64,
    pub volume_ml: f64,
    pub xy_shift_mm: (f64, f64),
    pub empty_layers: usize,
    pub bytes: usize,
    /// Regions that start with nothing lit under them, from the exact layer images written.
    pub islands: SliceIslands,
    /// Area of one pixel, square millimetres.
    pub pixel_area_mm2: f64,
    /// Lit volume before hollowing. Equal to [`Self::volume_ml`] when hollowing is off.
    pub solid_volume_ml: f64,
    /// Notes that did not refuse the file. Empty when hollowing and anti-aliasing are off.
    pub warnings: Vec<String>,
}

/// Slice `mesh` at `settings.layer_height_mm` and write a `.pm7m` for `machine`.
pub fn build_pm7m(mesh: &Mesh, machine: &MachineSpec, settings: &ResinSettings, placement: Placement) -> Result<(Vec<u8>, BuildReport)> {
    settings.validate()?;
    let grid = machine.grid();
    let prepared = PreparedMesh::new(mesh, grid, machine.bed_z_mm, settings.layer_height_mm, placement)?;
    let mut images = Vec::with_capacity(prepared.layer_count());
    let mut lit = 0u64;
    let mut empty = 0usize;
    let mut tracker = IslandTracker::new();
    for layer in 0..prepared.layer_count() {
        let spans = prepared.layer_spans(layer);
        if spans.is_empty() {
            empty += 1;
        }
        lit += PreparedMesh::lit_pixels(&spans);
        images.push(encode_spans(&spans, grid.width, grid.height)?);
        tracker.push(spans);
    }
    let volume_mm3 = lit as f64 * grid.pitch_x_mm * grid.pitch_y_mm * settings.layer_height_mm;
    let volume_ml = volume_mm3 / 1000.0;
    let (p0, p1) = make_previews(mesh)?;
    let bytes = write_pm7m(&WriteInput { machine, settings, layer_images: &images, previews: (&p0, &p1), volume_ml })?;
    let report = BuildReport {
        layers: images.len(),
        height_mm: prepared.height_mm(),
        volume_ml,
        xy_shift_mm: prepared.xy_shift_mm(),
        empty_layers: empty,
        bytes: bytes.len(),
        islands: tracker.finish(),
        pixel_area_mm2: grid.pitch_x_mm * grid.pitch_y_mm,
        solid_volume_ml: volume_ml,
        warnings: Vec::new(),
    };
    Ok((bytes, report))
}

/// Optional hollowing and anti-aliasing. Both are off when the fields are `None`, and that path is
/// [`build_pm7m`].
#[derive(Default)]
pub struct BuildOptions<'a> {
    pub hollow: Option<crate::hollow::HollowInput<'a>>,
    /// Minimum grey kept when anti-aliasing. `None` leaves pixels fully on or off.
    pub aa_min_grey: Option<u8>,
    /// Tip depth, compared with the wall. A deeper tip is a warning, not a refusal.
    pub tip_penetration_mm: Option<f64>,
    pub support_points: usize,
}

/// Slice like [`build_pm7m`], then optionally hollow and anti-alias.
pub fn build_pm7m_with(
    mesh: &Mesh,
    machine: &MachineSpec,
    settings: &ResinSettings,
    placement: Placement,
    options: &BuildOptions<'_>,
) -> Result<(Vec<u8>, BuildReport)> {
    if options.hollow.is_none() && options.aa_min_grey.is_none() {
        return build_pm7m(mesh, machine, settings, placement);
    }
    settings.validate()?;
    let grid = machine.grid();
    let prepared = PreparedMesh::new(mesh, grid, machine.bed_z_mm, settings.layer_height_mm, placement)?;
    let hollowed = if let Some(hollow) = &options.hollow { Some(crate::hollow::hollow_layers(&prepared, hollow)?) } else { None };
    let mut warnings = hollowed.as_ref().map(|h| h.warnings.clone()).unwrap_or_default();
    if let (Some(hollow), Some(pen)) = (&options.hollow, options.tip_penetration_mm)
        && pen > hollow.wall_mm
    {
        warnings.push(format!("tip penetration {pen} mm exceeds wall {:.3} mm at {} supports", hollow.wall_mm, options.support_points));
    }
    let mut images = Vec::with_capacity(prepared.layer_count());
    let mut lit = 0.0f64;
    let mut empty = 0usize;
    let mut tracker = IslandTracker::new();
    for layer in 0..prepared.layer_count() {
        let binary = hollowed.as_ref().map(|h| h.layers.get(layer).cloned().unwrap_or_default()).unwrap_or_else(|| prepared.layer_spans(layer));
        if binary.is_empty() {
            empty += 1;
        }
        tracker.push(binary.clone());
        if let Some(min_grey) = options.aa_min_grey {
            let blocked = hollowed.as_ref().and_then(|h| h.stay_off.get(layer)).map(Vec::as_slice).unwrap_or(&[]);
            let partial = prepared.partial_coverage(layer);
            let values = crate::slice::antialias_spans(&binary, &partial, blocked, min_grey);
            let image = crate::slice::encode_value_spans(&values, grid.width, grid.height)?;
            lit += grey_lit_fraction(&image, grid.width, grid.height)?;
            images.push(image);
        } else {
            lit += PreparedMesh::lit_pixels(&binary) as f64;
            images.push(encode_spans(&binary, grid.width, grid.height)?);
        }
    }
    let volume_mm3 = lit * grid.pitch_x_mm * grid.pitch_y_mm * settings.layer_height_mm;
    let volume_ml = volume_mm3 / 1000.0;
    let solid_volume_ml =
        hollowed.as_ref().map(|h| h.solid_pixels as f64 * grid.pitch_x_mm * grid.pitch_y_mm * settings.layer_height_mm / 1000.0).unwrap_or(volume_ml);
    let (p0, p1) = make_previews(mesh)?;
    let bytes = write_pm7m(&WriteInput { machine, settings, layer_images: &images, previews: (&p0, &p1), volume_ml })?;
    let report = BuildReport {
        layers: images.len(),
        height_mm: prepared.height_mm(),
        volume_ml,
        xy_shift_mm: prepared.xy_shift_mm(),
        empty_layers: empty,
        bytes: bytes.len(),
        islands: tracker.finish(),
        pixel_area_mm2: grid.pitch_x_mm * grid.pitch_y_mm,
        solid_volume_ml,
        warnings,
    };
    Ok((bytes, report))
}

fn grey_lit_fraction(image: &[u8], width: u32, height: u32) -> Result<f64> {
    let runs = crate::pw0::decode_runs(image, u64::from(width) * u64::from(height))?;
    let mut lit = 0.0f64;
    for (value, len) in runs {
        lit += f64::from(value) / f64::from(crate::pw0::MAX_GRAY) * f64::from(len);
    }
    Ok(lit)
}
