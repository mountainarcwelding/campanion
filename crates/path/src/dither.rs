//! Binary dither of a grey raster.
//!
//! Lightness stays 0 for black and 1 for white, the same scale as [`crate::GreyImage`].
//! Threshold uses the level the caller supplies. Ordered Bayer, Floyd–Steinberg and Atkinson
//! use the published binary quantizer: a working value below 1/2 becomes black and the rest
//! becomes white. Those three do not take a separate threshold. The output is only 0 or 1 so a
//! later grey map can turn it into beam on/off. Grayscale is left alone when the caller does
//! not dither.
//!
//! Floyd–Steinberg and Atkinson walk left to right, top row first, and spread the error with
//! the published weights. Atkinson spreads six eighths of the error and drops the rest.
//! The Bayer matrix is the standard 4×4 ordered pattern. No program source was consulted.

use crate::Result;
use crate::check::invalid;
use crate::laser::GreyImage;

/// How a grey image becomes a black-and-white image.
#[derive(Clone, Debug, PartialEq)]
pub enum DitherMode {
    /// Lightness at or below `level` becomes black (0). The rest becomes white (1).
    /// `level` is in `0..=1` and is required; this mode does not pick one.
    Threshold {
        /// Cutoff on the lightness scale.
        level: f64,
    },
    /// 4×4 ordered Bayer dither.
    Bayer,
    /// Floyd–Steinberg error diffusion, left to right, top to bottom.
    FloydSteinberg,
    /// Atkinson error diffusion, left to right, top to bottom.
    Atkinson,
}

/// Standard 4×4 Bayer thresholds, in row-major order. A pixel is black when its lightness
/// is below `(entry + 1/2) / 16`.
const BAYER4: [[u8; 4]; 4] = [[0, 8, 2, 10], [12, 4, 14, 6], [3, 11, 1, 9], [15, 7, 13, 5]];

/// Replace `image` with a black-and-white image. The size is unchanged.
pub fn dither(image: &GreyImage, mode: &DitherMode) -> Result<GreyImage> {
    let width = image.width();
    let height = image.height();
    let mut values = sample(image)?;
    match mode {
        DitherMode::Threshold { level } => {
            if !level.is_finite() || !(0.0..=1.0).contains(level) {
                return Err(invalid("dither threshold must be in 0..=1"));
            }
            for value in &mut values {
                *value = if *value <= *level { 0.0 } else { 1.0 };
            }
        }
        DitherMode::Bayer => {
            let width_us = usize::try_from(width).map_err(|_| invalid("raster image is too large"))?;
            for (index, value) in values.iter_mut().enumerate() {
                let x = index % width_us;
                let y = index / width_us;
                let entry = bayer_entry(x, y)?;
                let cutoff = (f64::from(entry) + 0.5) / 16.0;
                *value = if *value < cutoff { 0.0 } else { 1.0 };
            }
        }
        DitherMode::FloydSteinberg => diffuse(&mut values, width, height, floyd_spread)?,
        DitherMode::Atkinson => diffuse(&mut values, width, height, atkinson_spread)?,
    }
    GreyImage::new(width, height, values)
}

fn sample(image: &GreyImage) -> Result<Vec<f64>> {
    let mut values = Vec::new();
    for y in 0..image.height() {
        for x in 0..image.width() {
            values.push(image.lightness_at(x, y)?);
        }
    }
    Ok(values)
}

fn bayer_entry(x: usize, y: usize) -> Result<u8> {
    let row = BAYER4.get(y % 4).ok_or_else(|| invalid("bayer row is out of range"))?;
    row.get(x % 4).copied().ok_or_else(|| invalid("bayer column is out of range"))
}

fn quantize(value: f64) -> f64 {
    if value < 0.5 { 0.0 } else { 1.0 }
}

/// `(dx, dy, numerator, denominator)` added to the pixel at that offset.
type Spread = fn(f64) -> [(i32, i32, f64); 6];

fn floyd_spread(error: f64) -> [(i32, i32, f64); 6] {
    [(1, 0, error * 7.0 / 16.0), (-1, 1, error * 3.0 / 16.0), (0, 1, error * 5.0 / 16.0), (1, 1, error * 1.0 / 16.0), (0, 0, 0.0), (0, 0, 0.0)]
}

fn atkinson_spread(error: f64) -> [(i32, i32, f64); 6] {
    let share = error / 8.0;
    [(1, 0, share), (2, 0, share), (-1, 1, share), (0, 1, share), (1, 1, share), (0, 2, share)]
}

fn diffuse(values: &mut [f64], width: u32, height: u32, spread: Spread) -> Result<()> {
    let width_us = usize::try_from(width).map_err(|_| invalid("raster image is too large"))?;
    let height_us = usize::try_from(height).map_err(|_| invalid("raster image is too large"))?;
    if values.len() != width_us.saturating_mul(height_us) {
        return Err(invalid("raster image lightness does not match width and height"));
    }
    for y in 0..height_us {
        for x in 0..width_us {
            let index = y.saturating_mul(width_us).saturating_add(x);
            let old = *values.get(index).ok_or_else(|| invalid("dither pixel is out of range"))?;
            let new = quantize(old);
            if let Some(slot) = values.get_mut(index) {
                *slot = new;
            }
            let error = old - new;
            for (dx, dy, amount) in spread(error) {
                if amount == 0.0 {
                    continue;
                }
                let nx = x as i32 + dx;
                let ny = y as i32 + dy;
                if nx < 0 || ny < 0 {
                    continue;
                }
                let (Ok(nx), Ok(ny)) = (usize::try_from(nx), usize::try_from(ny)) else {
                    continue;
                };
                if nx >= width_us || ny >= height_us {
                    continue;
                }
                let neighbor = ny.saturating_mul(width_us).saturating_add(nx);
                if let Some(slot) = values.get_mut(neighbor) {
                    *slot += amount;
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn image(width: u32, height: u32, values: &[f64]) -> GreyImage {
        GreyImage::new(width, height, values.to_vec()).unwrap()
    }

    fn pixels(image: &GreyImage) -> Vec<f64> {
        let mut out = Vec::new();
        for y in 0..image.height() {
            for x in 0..image.width() {
                out.push(image.lightness_at(x, y).unwrap());
            }
        }
        out
    }

    #[test]
    fn threshold_splits_a_known_pair() {
        let src = image(2, 1, &[0.2, 0.8]);
        let out = dither(&src, &DitherMode::Threshold { level: 0.5 }).unwrap();
        assert_eq!(pixels(&out), vec![0.0, 1.0]);
        let darker = dither(&src, &DitherMode::Threshold { level: 0.1 }).unwrap();
        assert_eq!(pixels(&darker), vec![1.0, 1.0]);
    }

    #[test]
    fn threshold_refuses_a_missing_or_wild_level() {
        let src = image(1, 1, &[0.2]);
        assert!(dither(&src, &DitherMode::Threshold { level: f64::NAN }).is_err());
        assert!(dither(&src, &DitherMode::Threshold { level: 1.5 }).is_err());
    }

    #[test]
    fn bayer_locks_a_uniform_mid_grey() {
        // lightness 0.5 is black where the matrix entry is >= 8.
        let src = image(4, 4, &[0.5; 16]);
        let out = pixels(&dither(&src, &DitherMode::Bayer).unwrap());
        let black = 0.0;
        let white = 1.0;
        assert_eq!(out, vec![white, black, white, black, black, white, black, white, white, black, white, black, black, white, black, white,]);
    }

    #[test]
    fn floyd_steinberg_locks_a_two_by_two() {
        // Hand-run: (0,0) stays 0. (1,0) 0.4 quantizes to 0 and spreads 0.4.
        // (0,1) becomes 0.675 and quantizes to 1. (1,1) stays white.
        let src = image(2, 2, &[0.0, 0.4, 0.6, 1.0]);
        let out = pixels(&dither(&src, &DitherMode::FloydSteinberg).unwrap());
        assert_eq!(out, vec![0.0, 0.0, 1.0, 1.0]);
    }

    #[test]
    fn atkinson_locks_a_two_by_two() {
        // 0.6 quantizes to white and pushes a negative eighth onto the other three pixels,
        // which stay black.
        let src = image(2, 2, &[0.6, 0.0, 0.0, 0.0]);
        let out = pixels(&dither(&src, &DitherMode::Atkinson).unwrap());
        assert_eq!(out, vec![1.0, 0.0, 0.0, 0.0]);
    }
}
