//! Slicing settings. Every number is supplied by the caller from the user's process data; this
//! crate has no defaults.

use crate::error::{Result, invalid};

/// Extrusion widths, millimetres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Widths {
    /// Outermost wall.
    pub external_perimeter: f64,
    /// Inner walls.
    pub perimeter: f64,
    /// Sparse infill.
    pub infill: f64,
    /// Solid infill and bottom skins.
    pub solid: f64,
    /// Top skins.
    pub top: f64,
    /// Every extrusion on the first layer, skirt and brim included.
    pub first_layer: f64,
}

/// Where a closed loop starts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Seam {
    /// The sharpest concave corner; on a loop with none, the point nearest the previous seam.
    Aligned,
    /// The point with the largest Y (the back of the bed).
    Rear,
    /// The loop vertex nearest the nozzle when the loop starts (shortest travel).
    Nearest,
    /// A vertex picked by a pseudo-random sequence from the user's seed, so the same job and seed
    /// always give the same G-code.
    Random {
        /// The user's seed.
        seed: u64,
    },
    /// The loop vertex nearest a point the user gives, in bed coordinates (millimetres).
    Hint {
        /// The point.
        point: [f64; 2],
    },
}

/// Sparse infill pattern.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InfillPattern {
    /// Parallel lines, turned 90° every layer.
    Lines,
    /// Lines in both directions on every layer, at twice the line spacing (same material).
    Grid,
    /// The cross-section of a gyroid surface at each layer's height, scaled for the density.
    Gyroid,
}

/// How top skins are laid.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TopFill {
    /// Scan lines joined into zigzags, like the other skins.
    Zigzag,
    /// Lines laid strictly in order across the area (every line of one row before the next
    /// row), so each line is laid against lines on one side only. Direction alternates row to
    /// row, with short connectors where they stay inside.
    Monotonic,
}

/// Skirt: loops around everything on the first layer, not touching the part.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Skirt {
    /// Loops, at least one.
    pub loops: u32,
    /// Gap between the part and the inner edge of the skirt, millimetres.
    pub distance: f64,
}

/// Brim: loops around each first-layer island, touching it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Brim {
    /// Loops, at least one.
    pub loops: u32,
}

/// Everything the slicer needs.
#[derive(Clone, Debug, PartialEq)]
pub struct SliceSettings {
    /// Layer height above the first layer, millimetres.
    pub layer_height: f64,
    /// First layer height, millimetres.
    pub first_layer_height: f64,
    /// Extrusion widths.
    pub widths: Widths,
    /// Walls per island, at least one.
    pub perimeters: u32,
    /// Solid layers under an exposed top.
    pub top_layers: u32,
    /// Solid layers over an exposed bottom.
    pub bottom_layers: u32,
    /// Sparse infill density as a fraction, `0..=1`. Zero leaves the inside hollow.
    pub infill_density: f64,
    /// Infill angle, degrees from +X. Alternate layers add 90°.
    pub infill_angle_deg: f64,
    /// Optional skirt.
    pub skirt: Option<Skirt>,
    /// Optional brim.
    pub brim: Option<Brim>,
    /// Seam placement.
    pub seam: Seam,
    /// Sparse infill pattern.
    pub infill_pattern: InfillPattern,
    /// Top skin order.
    pub top_fill: TopFill,
    /// Bridges over gaps (and, when asked, over sparse infill). `None` leaves skin over nothing
    /// as bottom skin and reports it.
    pub bridges: Option<Bridges>,
    /// Sparse infill anchors: each sparse line end continues along the infill area's edge for up
    /// to this many millimetres. `None` leaves line ends free.
    pub infill_anchor: Option<f64>,
    /// Gap fill between walls and in areas too thin for a bead. `None` leaves gaps empty.
    pub gap_fill: Option<GapFill>,
    /// Supports under overhangs. `None` prints none.
    pub support: Option<Support>,
    /// Measure how much of each wall bead rests on the layer below (for overhang slowdown).
    pub measure_overhangs: bool,
    /// Wave overhangs. `None` prints overhangs as before (skin, bridges or supports).
    pub wave: Option<Wave>,
    /// Extra overlap of infill into the inner wall, millimetres. `None` adds none: the infill
    /// area still ends at the inside edge of the last wall. Set when wall and infill widths differ.
    pub infill_wall_overlap_mm: Option<f64>,
    /// Sparse-infill bead height when it is a whole multiple of [`Self::layer_height`]. `None`
    /// prints infill on every layer at `layer_height`.
    pub infill_height: Option<f64>,
    /// Bridge bead width. `None` uses the solid width.
    pub bridge_line_width: Option<f64>,
    /// Internal solid infill width. `None` uses the solid width (legacy jobs, where solid and
    /// bottom share one width).
    pub internal_solid_width: Option<f64>,
    /// Gap fill bead width. `None` uses the solid width (legacy jobs).
    pub gap_fill_width: Option<f64>,
    /// Skirt and brim width. `None` uses the first-layer width (legacy jobs).
    pub skirt_brim_width: Option<f64>,
    /// Support interface width. `None` uses the support line width (legacy jobs).
    pub support_interface_width: Option<f64>,
}

/// Wave overhangs: horizontal overhangs filled with fronts grown outward from the supported
/// edge, each laid against the one before. Every value is the user's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wave {
    /// How far past the layer below a bead may reach and still count as supported, millimetres.
    pub supported_width: f64,
    /// Centre-line distance between successive fronts, millimetres.
    pub line_spacing: f64,
    /// Width of a wave bead, millimetres (trim, preview and the touching check).
    pub line_width: f64,
    /// Normal walls kept around the overhang (capped at the island's walls); walls further in
    /// give way to waves.
    pub outer_perimeters: u32,
    /// How far fronts may reach toward the kept walls, millimetres. Fronts stay half a wave
    /// width minus this inside the kept walls' material.
    pub perimeter_overlap: f64,
    /// Overhang areas smaller than this, square millimetres, are left to normal paths.
    pub min_area: f64,
    /// Propagation stops when a front adds less area than this, square millimetres.
    pub min_new_area: f64,
    /// Most fronts per overhang (a safety cap).
    pub max_fronts: u32,
}

/// Most fronts per overhang the job may ask for.
pub const MAX_WAVE_FRONTS: u32 = 100_000;

/// Gap fill.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GapFill {
    /// Narrowest gap filled, millimetres. Narrower gaps stay empty.
    pub min_width: f64,
}

/// Support line layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SupportPattern {
    /// Parallel lines at the support angle.
    Lines,
    /// Lines at the support angle and at 90° to it, every layer.
    Grid,
}

/// Normal supports. Every value is the user's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Support {
    /// A part area needs support where it reaches further out over the layer below than
    /// `layer height · tan(overhang_angle_deg)` (angle from vertical).
    pub overhang_angle_deg: f64,
    /// Line layout.
    pub pattern: SupportPattern,
    /// Centre-line spacing of support lines, millimetres.
    pub spacing: f64,
    /// Support line direction, degrees from +X.
    pub angle_deg: f64,
    /// Support and interface line width, millimetres (layer 0 uses the first-layer width).
    pub line_width: f64,
    /// Vertical gap between support and the part, above and below, millimetres. A whole number
    /// of layers (0 allowed).
    pub z_gap: f64,
    /// Horizontal gap between support and the part, millimetres.
    pub xy_gap: f64,
    /// Dense interface layers right under the part (0 for none).
    pub interface_layers: u32,
    /// Interface line spacing, millimetres. Interface lines run at 90° to the support lines.
    pub interface_spacing: f64,
}
/// Bridge planning.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bridges {
    /// Also lay the first solid layer over sparse infill as an internal bridge.
    pub internal: bool,
}

/// Most layers in one print.
pub const MAX_LAYERS: usize = 100_000;
/// Most walls per island.
pub const MAX_PERIMETERS: u32 = 64;
/// Most skin layers.
pub const MAX_SKIN_LAYERS: u32 = 256;
/// Most skirt or brim loops.
pub const MAX_LOOPS: u32 = 256;

impl SliceSettings {
    /// Check ranges. A width below the layer height is refused: the bead model needs `w >= h`.
    pub fn validate(&self) -> Result<()> {
        let pos = |v: f64, name: &str| if v.is_finite() && v > 0.0 { Ok(()) } else { Err(invalid(format!("{name} must be a positive number"))) };
        pos(self.layer_height, "layer_height")?;
        pos(self.first_layer_height, "first_layer_height")?;
        let w = &self.widths;
        for (v, name) in [
            (w.external_perimeter, "line_width.external_perimeter"),
            (w.perimeter, "line_width.perimeter"),
            (w.infill, "line_width.infill"),
            (w.solid, "line_width.solid"),
            (w.top, "line_width.top"),
        ] {
            pos(v, name)?;
            if v < self.layer_height {
                return Err(invalid(format!(
                    "{name} ({v} mm) is below layer_height ({} mm); the bead model needs width >= height",
                    self.layer_height
                )));
            }
        }
        pos(w.first_layer, "line_width.first_layer")?;
        if w.first_layer < self.first_layer_height {
            return Err(invalid(format!(
                "line_width.first_layer ({} mm) is below first_layer_height ({} mm); the bead model needs width >= height",
                w.first_layer, self.first_layer_height
            )));
        }
        if self.perimeters == 0 || self.perimeters > MAX_PERIMETERS {
            return Err(invalid(format!("perimeters must be 1 to {MAX_PERIMETERS}")));
        }
        if self.top_layers > MAX_SKIN_LAYERS || self.bottom_layers > MAX_SKIN_LAYERS {
            return Err(invalid(format!("top_layers and bottom_layers must be at most {MAX_SKIN_LAYERS}")));
        }
        if !(self.infill_density.is_finite() && (0.0..=1.0).contains(&self.infill_density)) {
            return Err(invalid("infill.density must be between 0 and 1"));
        }
        if !self.infill_angle_deg.is_finite() {
            return Err(invalid("infill.angle_deg must be a number"));
        }
        if let Some(skirt) = self.skirt {
            if skirt.loops == 0 || skirt.loops > MAX_LOOPS {
                return Err(invalid(format!("skirt.loops must be 1 to {MAX_LOOPS}")));
            }
            if !(skirt.distance.is_finite() && skirt.distance >= 0.0) {
                return Err(invalid("skirt.distance must be zero or more"));
            }
        }
        if let Some(brim) = self.brim
            && (brim.loops == 0 || brim.loops > MAX_LOOPS)
        {
            return Err(invalid(format!("brim.loops must be 1 to {MAX_LOOPS}")));
        }
        if let Some(a) = self.infill_anchor
            && !(a.is_finite() && a > 0.0)
        {
            return Err(invalid("infill.anchor_length must be more than 0"));
        }
        if let Some(g) = self.gap_fill
            && !(g.min_width.is_finite() && g.min_width > 0.0)
        {
            return Err(invalid("gap_fill.min_width must be more than 0"));
        }
        if let Some(sp) = self.support {
            if !(sp.overhang_angle_deg.is_finite() && sp.overhang_angle_deg > 0.0 && sp.overhang_angle_deg < 90.0) {
                return Err(invalid("support.overhang_angle_deg must be between 0 and 90 (exclusive)"));
            }
            for (v, name) in
                [(sp.spacing, "support.spacing"), (sp.interface_spacing, "support.interface_spacing"), (sp.line_width, "support.line_width")]
            {
                pos(v, name)?;
            }
            if sp.line_width < self.layer_height {
                return Err(invalid("support.line_width is below layer_height; the bead model needs width >= height"));
            }
            if !sp.angle_deg.is_finite() {
                return Err(invalid("support.angle_deg must be a number"));
            }
            if !(sp.xy_gap.is_finite() && sp.xy_gap >= 0.0) {
                return Err(invalid("support.xy_gap must be zero or more"));
            }
            if !(sp.z_gap.is_finite() && sp.z_gap >= 0.0) {
                return Err(invalid("support.z_gap must be zero or more"));
            }
            let layers = sp.z_gap / self.layer_height;
            if (layers - layers.round()).abs() > 1e-6 {
                return Err(invalid(format!("support.z_gap ({} mm) must be a whole number of layers of {} mm", sp.z_gap, self.layer_height)));
            }
            if sp.interface_layers > MAX_SKIN_LAYERS {
                return Err(invalid(format!("support.interface_layers must be at most {MAX_SKIN_LAYERS}")));
            }
        }
        if let Some(wv) = self.wave {
            wv.validate()?;
        }
        if let Some(overlap) = self.infill_wall_overlap_mm
            && !(overlap.is_finite() && overlap >= 0.0)
        {
            return Err(invalid("infill_wall_overlap_mm must be zero or more"));
        }
        if let Some(ih) = self.infill_height {
            pos(ih, "infill_height")?;
            let ratio = ih / self.layer_height;
            let nearest = ratio.round();
            if nearest < 1.0 || (ih - nearest * self.layer_height).abs() > 1e-4 {
                return Err(invalid(format!("infill_height ({ih} mm) must be a whole number of layer_height ({} mm)", self.layer_height)));
            }
        }
        if let Some(w) = self.bridge_line_width {
            pos(w, "bridge_line_width")?;
            if w < self.layer_height {
                return Err(invalid("bridge_line_width is below layer_height; the bead model needs width >= height"));
            }
        }
        if let Seam::Hint { point } = self.seam
            && !(point[0].is_finite() && point[1].is_finite())
        {
            return Err(invalid("seam_point must be two numbers"));
        }
        Ok(())
    }
}

impl Wave {
    /// Check ranges; every problem is listed at once.
    pub fn validate(&self) -> Result<()> {
        let mut bad = Vec::new();
        for (v, name) in [(self.line_spacing, "wave.line_spacing"), (self.line_width, "wave.line_width")] {
            if !(v.is_finite() && v > 0.0) {
                bad.push(format!("{name} must be more than 0"));
            }
        }
        for (v, name) in [
            (self.supported_width, "wave.supported_width"),
            (self.perimeter_overlap, "wave.perimeter_overlap"),
            (self.min_area, "wave.min_area"),
            (self.min_new_area, "wave.min_new_area"),
        ] {
            if !(v.is_finite() && v >= 0.0) {
                bad.push(format!("{name} must be zero or more"));
            }
        }
        if self.line_spacing.is_finite() && self.line_width.is_finite() && self.line_spacing > self.line_width {
            bad.push(format!(
                "wave.line_spacing ({} mm) is wider than wave.line_width ({} mm); fronts would not touch",
                self.line_spacing, self.line_width
            ));
        }
        if self.perimeter_overlap.is_finite() && self.line_width.is_finite() && self.perimeter_overlap >= self.line_width / 2.0 {
            bad.push("wave.perimeter_overlap must be less than half of wave.line_width".into());
        }
        if self.max_fronts == 0 || self.max_fronts > MAX_WAVE_FRONTS {
            bad.push(format!("wave.max_fronts must be 1 to {MAX_WAVE_FRONTS}"));
        }
        if self.outer_perimeters > MAX_PERIMETERS {
            bad.push(format!("wave.outer_perimeters must be at most {MAX_PERIMETERS}"));
        }
        if bad.is_empty() { Ok(()) } else { Err(invalid(bad.join("; "))) }
    }
}

impl Support {
    /// The Z gap in layers.
    pub fn z_gap_layers(&self, layer_height: f64) -> usize {
        (self.z_gap / layer_height).round().max(0.0) as usize
    }
}

/// Centre-line spacing of neighbouring beads `width` wide and `height` tall.
///
/// A bead is modelled as a rectangle with semicircular sides, area `(w - h)·h + π·h²/4`. Beads
/// laid side by side fill the layer exactly when their spacing is that area divided by `h`:
/// `w - h·(1 - π/4)`.
pub fn bead_spacing(width: f64, height: f64) -> f64 {
    width - height * (1.0 - std::f64::consts::FRAC_PI_4)
}

/// Width of a bead that exactly fills a gap `gap` wide at layer `height` (inverse of
/// [`bead_spacing`]), never below the height.
pub fn gap_bead_width(gap: f64, height: f64) -> f64 {
    (gap + height * (1.0 - std::f64::consts::FRAC_PI_4)).max(height)
}

/// Bead cross-section, square millimetres, for the same model.
pub fn bead_area(width: f64, height: f64) -> f64 {
    (width - height) * height + std::f64::consts::FRAC_PI_4 * height * height
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bead_model_is_consistent() {
        // Example values for tests only.
        let (w, h) = (0.45, 0.2);
        assert!((bead_area(w, h) - bead_spacing(w, h) * h).abs() < 1e-12);
        // A round bead (w == h) is a circle.
        assert!((bead_area(0.4, 0.4) - std::f64::consts::PI * 0.04).abs() < 1e-12);
    }
}
