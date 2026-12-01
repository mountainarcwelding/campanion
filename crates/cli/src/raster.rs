//! Laser raster operations: load a PGM beside the job and turn it into IR with per-move power.

use std::path::Path;

use campanion_geom::Point;
use campanion_ir::{ClBlock, ClMotion, ClPath, CompensationMode, Event, MoveRole, Pose, ProcessKind, Vec3};
use campanion_path::{GreyImage, RasterSpec, plan_raster};

use crate::error::CliError;
use crate::jobfile::{JobFile, JobTool, Operation, join_job_path};

/// Load the operation's PGM, plan zigzag scans, and emit one toolpath with per-move power.
pub(crate) fn cut(job: &JobFile, op: &Operation, tool: &JobTool) -> Result<ClPath, CliError> {
    let Some(geom) = op.raster() else {
        return Err(op_err(op, "laser raster is missing image data"));
    };
    let path = join_job_path(job, geom.image());
    let image = load_image(&path).map_err(|err| op_err(op, err))?;
    let image = match geom.dither() {
        Some(mode) => campanion_path::dither(&image, mode).map_err(|err| op_err(op, err))?,
        None => image,
    };
    let width = geom.width();
    let height = geom.height();
    let sx = width / f64::from(image.width());
    let sy = height / f64::from(image.height());
    let step = geom.step().unwrap_or(sx.min(sy));
    if !(step.is_finite() && step > 0.0) {
        return Err(op_err(op, "raster step must be positive"));
    }
    let origin = Point::new(geom.origin().0, geom.origin().1).map_err(|err| op_err(op, err))?;
    let spec = RasterSpec {
        origin,
        width,
        height,
        angle: geom.angle(),
        step,
        overscan: geom.overscan(),
        scanning_offset: geom.scanning_offset(),
        map: geom.map().clone(),
    };
    let lines = plan_raster(&image, &spec).map_err(|err| op_err(op, err))?;
    let z = op.params().cut_height_z().unwrap_or(0.0);
    let retract = job.retract();
    let clearance = job.clearance();
    let feed = op.feeds().cut();
    let mut blocks = Vec::new();
    let mut start: Option<(f64, f64)> = None;
    for line in &lines {
        let Some(first) = line.segments.first() else {
            continue;
        };
        start = Some((first.from.x(), first.from.y()));
        break;
    }
    let Some((x0, y0)) = start else {
        return Err(op_err(op, "raster produced no cuts"));
    };
    blocks.push(rapid(x0, y0, clearance)?);
    blocks.push(rapid(x0, y0, retract)?);
    blocks.push(ClBlock::Event(Event::ProcessOn { process: ProcessKind::Laser, params: op.params().clone() }));
    let mut at_retract = true;
    for line in &lines {
        let Some(first) = line.segments.first() else {
            continue;
        };
        if at_retract {
            blocks.push(linear(first.from.x(), first.from.y(), z, feed, Some(0.0))?);
            at_retract = false;
        } else {
            blocks.push(rapid(first.from.x(), first.from.y(), retract)?);
            blocks.push(linear(first.from.x(), first.from.y(), z, feed, Some(0.0))?);
        }
        for seg in &line.segments {
            blocks.push(linear(seg.to.x(), seg.to.y(), z, feed, Some(seg.power))?);
        }
        let Some(last) = line.segments.last() else {
            continue;
        };
        blocks.push(linear(last.to.x(), last.to.y(), retract, feed, Some(0.0))?);
        at_retract = true;
    }
    blocks.push(ClBlock::Event(Event::ProcessOff { process: ProcessKind::Laser }));
    let end = match blocks.iter().rev().find_map(end_xy) {
        Some(end) => end,
        None => (x0, y0),
    };
    blocks.push(rapid(end.0, end.1, clearance)?);
    let _ = tool;
    ClPath::try_new(Some(op.name().to_string()), Some(op.tool_id()), CompensationMode::Off, op.feeds(), None, Vec::new(), blocks)
        .map_err(|err| op_err(op, err))
}

/// Axis-aligned bounds of the placed image, grown by overscan and the scanning offset.
pub(crate) fn bounds(op: &Operation) -> Result<(f64, f64, f64, f64), CliError> {
    let Some(geom) = op.raster() else {
        return Err(op_err(op, "laser raster is missing image data"));
    };
    let (sin_a, cos_a) = geom.angle().sin_cos();
    let pad = geom.overscan() + geom.scanning_offset().abs();
    let origin_x = geom.origin().0;
    let origin_y = geom.origin().1;
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for (u, v) in [(-pad, 0.0), (geom.width() + pad, 0.0), (geom.width() + pad, geom.height()), (-pad, geom.height())] {
        let x = origin_x + cos_a * u + (-sin_a) * v;
        let y = origin_y + sin_a * u + cos_a * v;
        min_x = min_x.min(x);
        min_y = min_y.min(y);
        max_x = max_x.max(x);
        max_y = max_y.max(y);
    }
    if !min_x.is_finite() {
        return Err(op_err(op, "raster bounds are not finite"));
    }
    Ok((min_x, min_y, max_x, max_y))
}

fn end_xy(block: &ClBlock) -> Option<(f64, f64)> {
    match block {
        ClBlock::Motion(ClMotion::Rapid { to, .. } | ClMotion::Linear { to, .. }) => Some((to.tip().x(), to.tip().y())),
        _ => None,
    }
}

fn rapid(x: f64, y: f64, z: f64) -> Result<ClBlock, CliError> {
    Ok(ClBlock::Motion(ClMotion::Rapid { to: pose(x, y, z)?, feed: None }))
}

fn linear(x: f64, y: f64, z: f64, feed: f64, power: Option<f64>) -> Result<ClBlock, CliError> {
    Ok(ClBlock::Motion(ClMotion::Linear { to: pose(x, y, z)?, feed, role: MoveRole::Cut, power, extrude_mm: None }))
}

/// Load a PGM, PNG or JPEG. The file's DPI is not read: the job's `width` and `height` place
/// the pixels. A missing width or height is refused by the job loader.
pub(crate) fn load_image(path: &Path) -> Result<GreyImage, CliError> {
    let extension = path.extension().and_then(|text| text.to_str()).unwrap_or("").to_ascii_lowercase();
    match extension.as_str() {
        "pgm" => load_pgm(path),
        "png" => load_png(path),
        "jpg" | "jpeg" => load_jpeg(path),
        _ => Err(CliError::run(format!("{}: raster image must be a .pgm, .png, .jpg or .jpeg file", path.display()))),
    }
}

/// Binary or ASCII PGM (`P5` / `P2`). Lightness is `value / max`, with 0 black and 1 white.
pub(crate) fn load_pgm(path: &Path) -> Result<GreyImage, CliError> {
    let bytes = std::fs::read(path).map_err(|err| CliError::run(format!("{}: {err}", path.display())))?;
    parse_pgm(&bytes).map_err(|err| CliError::run(format!("{}: {err}", path.display())))
}

fn parse_pgm(bytes: &[u8]) -> Result<GreyImage, String> {
    let mut i = 0usize;
    let magic = token(bytes, &mut i)?;
    if magic != b"P5" && magic != b"P2" {
        return Err("raster image must be a PGM (P2 or P5)".into());
    }
    let width = parse_u32(token(bytes, &mut i)?, "width")?;
    let height = parse_u32(token(bytes, &mut i)?, "height")?;
    refuse_raster_dims(width, height)?;
    let max = parse_u32(token(bytes, &mut i)?, "max value")?;
    if max == 0 || max > 65_535 {
        return Err("PGM max value must be in 1..=65535".into());
    }
    skip_one_whitespace(bytes, &mut i)?;
    let count = usize::try_from(u64::from(width).saturating_mul(u64::from(height))).map_err(|_| "PGM is too large".to_string())?;
    let mut values = Vec::with_capacity(count);
    let two_byte = max > 255;
    if magic == b"P5" {
        let need = count.saturating_mul(if two_byte { 2 } else { 1 });
        let rest = bytes.get(i..).ok_or_else(|| "PGM is truncated".to_string())?;
        if rest.len() < need {
            return Err("PGM is truncated".into());
        }
        let mut offset = 0usize;
        for _ in 0..count {
            let sample = if two_byte {
                let hi = *rest.get(offset).ok_or_else(|| "PGM is truncated".to_string())?;
                let lo = *rest.get(offset + 1).ok_or_else(|| "PGM is truncated".to_string())?;
                offset += 2;
                u32::from(hi) * 256 + u32::from(lo)
            } else {
                let value = *rest.get(offset).ok_or_else(|| "PGM is truncated".to_string())?;
                offset += 1;
                u32::from(value)
            };
            if sample > max {
                return Err("PGM sample is greater than the max value".into());
            }
            values.push(f64::from(sample) / f64::from(max));
        }
    } else {
        for _ in 0..count {
            let sample = parse_u32(token(bytes, &mut i)?, "sample")?;
            if sample > max {
                return Err("PGM sample is greater than the max value".into());
            }
            values.push(f64::from(sample) / f64::from(max));
        }
    }
    GreyImage::new(width, height, values).map_err(|err| err.to_string())
}

fn token<'a>(bytes: &'a [u8], index: &mut usize) -> Result<&'a [u8], String> {
    loop {
        skip_spaces(bytes, index);
        if bytes.get(*index).copied() == Some(b'#') {
            while let Some(ch) = bytes.get(*index) {
                *index += 1;
                if *ch == b'\n' {
                    break;
                }
            }
            continue;
        }
        break;
    }
    let start = *index;
    while let Some(ch) = bytes.get(*index) {
        if ch.is_ascii_whitespace() {
            break;
        }
        *index += 1;
    }
    if start == *index {
        return Err("PGM header is truncated".into());
    }
    Ok(&bytes[start..*index])
}

fn skip_spaces(bytes: &[u8], index: &mut usize) {
    while let Some(ch) = bytes.get(*index) {
        if !ch.is_ascii_whitespace() {
            break;
        }
        *index += 1;
    }
}

fn skip_one_whitespace(bytes: &[u8], index: &mut usize) -> Result<(), String> {
    let Some(ch) = bytes.get(*index) else {
        return Err("PGM header is truncated".into());
    };
    if !ch.is_ascii_whitespace() {
        return Err("PGM header needs whitespace before the pixels".into());
    }
    *index += 1;
    Ok(())
}

fn parse_u32(token: &[u8], what: &str) -> Result<u32, String> {
    let text = std::str::from_utf8(token).map_err(|_| format!("PGM {what} is not a number"))?;
    text.parse::<u32>().map_err(|_| format!("PGM {what} is not a number"))
}

fn load_png(path: &Path) -> Result<GreyImage, CliError> {
    let mut file = std::fs::File::open(path).map_err(|err| CliError::run(format!("{}: {err}", path.display())))?;
    let mut header = [0u8; 24];
    use std::io::Read;
    file.read_exact(&mut header).map_err(|err| CliError::run(format!("{}: {err}", path.display())))?;
    let (width, height) = png_size(&header).map_err(|err| CliError::run(format!("{}: {err}", path.display())))?;
    refuse_raster_dims(width, height).map_err(|err| CliError::run(format!("{}: {err}", path.display())))?;
    let mut bytes = header.to_vec();
    file.read_to_end(&mut bytes).map_err(|err| CliError::run(format!("{}: {err}", path.display())))?;
    decode_caught(path, || decode_png_pixels(&bytes))
}

fn load_jpeg(path: &Path) -> Result<GreyImage, CliError> {
    let mut file = std::fs::File::open(path).map_err(|err| CliError::run(format!("{}: {err}", path.display())))?;
    let (width, height) = jpeg_size(&mut file).map_err(|err| CliError::run(format!("{}: {err}", path.display())))?;
    refuse_raster_dims(width, height).map_err(|err| CliError::run(format!("{}: {err}", path.display())))?;
    std::io::Seek::seek(&mut file, std::io::SeekFrom::Start(0)).map_err(|err| CliError::run(format!("{}: {err}", path.display())))?;
    let mut bytes = Vec::new();
    use std::io::Read;
    file.read_to_end(&mut bytes).map_err(|err| CliError::run(format!("{}: {err}", path.display())))?;
    decode_caught(path, || decode_jpeg_pixels(&bytes))
}

/// A hostile image must become an error. The decoders are outside this crate and may panic.
fn decode_caught(path: &Path, decode: impl FnOnce() -> Result<GreyImage, String> + std::panic::UnwindSafe) -> Result<GreyImage, CliError> {
    match std::panic::catch_unwind(decode) {
        Ok(Ok(image)) => Ok(image),
        Ok(Err(err)) => Err(CliError::run(format!("{}: {err}", path.display()))),
        Err(_) => Err(CliError::run(format!("{}: image decoder failed", path.display()))),
    }
}

fn refuse_raster_dims(width: u32, height: u32) -> Result<(), String> {
    if width == 0 || height == 0 {
        return Err("raster image must have a positive size".into());
    }
    if width > campanion_path::MAX_RASTER_DIM || height > campanion_path::MAX_RASTER_DIM {
        return Err(format!("raster image is larger than {} pixels on a side", campanion_path::MAX_RASTER_DIM));
    }
    let pixels = u64::from(width).saturating_mul(u64::from(height));
    if pixels > u64::from(campanion_path::MAX_RASTER_PIXELS) {
        return Err(format!("raster image has more than {} pixels", campanion_path::MAX_RASTER_PIXELS));
    }
    Ok(())
}

/// PNG width and height from the IHDR, before the pixel data is decoded.
fn png_size(header: &[u8]) -> Result<(u32, u32), String> {
    const SIG: [u8; 8] = [0x89, b'P', b'N', b'G', b'\r', b'\n', 0x1a, b'\n'];
    let sig = header.get(..8).ok_or_else(|| "PNG header is truncated".to_string())?;
    if sig != SIG {
        return Err("raster image is not a PNG".into());
    }
    let kind = header.get(12..16).ok_or_else(|| "PNG header is truncated".to_string())?;
    if kind != b"IHDR" {
        return Err("PNG IHDR is missing".into());
    }
    let width = be_u32(header.get(16..20).ok_or_else(|| "PNG header is truncated".to_string())?)?;
    let height = be_u32(header.get(20..24).ok_or_else(|| "PNG header is truncated".to_string())?)?;
    Ok((width, height))
}

fn be_u32(bytes: &[u8]) -> Result<u32, String> {
    let array: [u8; 4] = bytes.try_into().map_err(|_| "PNG header is truncated".to_string())?;
    Ok(u32::from_be_bytes(array))
}

/// JPEG frame size from the first SOF marker. Stops there and does not decode pixels.
fn jpeg_size(file: &mut std::fs::File) -> Result<(u32, u32), String> {
    use std::io::Read;
    let mut marker = [0u8; 2];
    file.read_exact(&mut marker).map_err(|_| "JPEG header is truncated".to_string())?;
    if marker != [0xFF, 0xD8] {
        return Err("raster image is not a JPEG".into());
    }
    loop {
        let mut lead = [0u8; 1];
        file.read_exact(&mut lead).map_err(|_| "JPEG header is truncated".to_string())?;
        if lead[0] != 0xFF {
            return Err("JPEG marker is missing".into());
        }
        let mut kind = [0u8; 1];
        loop {
            file.read_exact(&mut kind).map_err(|_| "JPEG header is truncated".to_string())?;
            if kind[0] != 0xFF {
                break;
            }
        }
        let code = kind[0];
        if code == 0xD9 {
            return Err("JPEG has no frame size".into());
        }
        if code == 0xD8 || (0xD0..=0xD7).contains(&code) {
            continue;
        }
        let mut len_bytes = [0u8; 2];
        file.read_exact(&mut len_bytes).map_err(|_| "JPEG header is truncated".to_string())?;
        let len = usize::from(u16::from_be_bytes(len_bytes));
        if len < 2 {
            return Err("JPEG marker length is invalid".into());
        }
        let payload = len - 2;
        let sof = matches!(code, 0xC0 | 0xC1 | 0xC2 | 0xC3 | 0xC5 | 0xC6 | 0xC7 | 0xC9 | 0xCA | 0xCB | 0xCD | 0xCE | 0xCF);
        if sof {
            if payload < 5 {
                return Err("JPEG frame header is truncated".into());
            }
            let mut frame = [0u8; 5];
            file.read_exact(&mut frame).map_err(|_| "JPEG frame header is truncated".to_string())?;
            let height = u32::from(u16::from_be_bytes([frame[1], frame[2]]));
            let width = u32::from(u16::from_be_bytes([frame[3], frame[4]]));
            return Ok((width, height));
        }
        let mut skipped = 0usize;
        let mut sink = [0u8; 4096];
        while skipped < payload {
            let want = (payload - skipped).min(sink.len());
            let Some(buf) = sink.get_mut(..want) else {
                return Err("JPEG header is truncated".into());
            };
            let got = file.read(buf).map_err(|_| "JPEG header is truncated".to_string())?;
            if got == 0 {
                return Err("JPEG header is truncated".into());
            }
            skipped += got;
        }
    }
}

#[cfg(test)]
fn decode_png(bytes: &[u8]) -> Result<GreyImage, String> {
    let (width, height) = png_size(bytes.get(..24).ok_or_else(|| "PNG header is truncated".to_string())?)?;
    refuse_raster_dims(width, height)?;
    decode_png_pixels(bytes)
}

fn decode_png_pixels(bytes: &[u8]) -> Result<GreyImage, String> {
    let mut decoder = png::Decoder::new(std::io::Cursor::new(bytes));
    // Expand a palette and 1/2/4-bit grey to 8-bit samples. This does not read DPI.
    decoder.set_transformations(png::Transformations::normalize_to_color8());
    let mut reader = decoder.read_info().map_err(|err| err.to_string())?;
    let size = reader.output_buffer_size().ok_or_else(|| "PNG has no frame".to_string())?;
    let mut buf = vec![0u8; size];
    let info = reader.next_frame(&mut buf).map_err(|err| err.to_string())?;
    if info.bit_depth != png::BitDepth::Eight {
        return Err("PNG bit depth is not 8 after normalisation".into());
    }
    let samples = match info.color_type {
        png::ColorType::Grayscale => 1usize,
        png::ColorType::Rgb => 3,
        png::ColorType::GrayscaleAlpha | png::ColorType::Rgba => {
            return Err("raster PNG must be opaque; an alpha channel is refused".into());
        }
        png::ColorType::Indexed => return Err("raster PNG palette was not expanded".into()),
    };
    let pixels = buf.get(..info.buffer_size()).ok_or_else(|| "PNG frame is short".to_string())?;
    let mut lightness = Vec::new();
    for y in 0..info.height {
        let y_us = usize::try_from(y).map_err(|_| "PNG is too large".to_string())?;
        let row = y_us.checked_mul(info.line_size).ok_or_else(|| "PNG is too large".to_string())?;
        for x in 0..info.width {
            let x_us = usize::try_from(x).map_err(|_| "PNG is too large".to_string())?;
            let offset = row.checked_add(x_us.saturating_mul(samples)).ok_or_else(|| "PNG is too large".to_string())?;
            let value = if samples == 1 {
                let sample = *pixels.get(offset).ok_or_else(|| "PNG pixel is short".to_string())?;
                f64::from(sample) / 255.0
            } else {
                let red = *pixels.get(offset).ok_or_else(|| "PNG pixel is short".to_string())?;
                let green = *pixels.get(offset.saturating_add(1)).ok_or_else(|| "PNG pixel is short".to_string())?;
                let blue = *pixels.get(offset.saturating_add(2)).ok_or_else(|| "PNG pixel is short".to_string())?;
                (0.2126 * f64::from(red) + 0.7152 * f64::from(green) + 0.0722 * f64::from(blue)) / 255.0
            };
            lightness.push(value);
        }
    }
    GreyImage::new(info.width, info.height, lightness).map_err(|err| err.to_string())
}

#[cfg(test)]
fn decode_jpeg(bytes: &[u8]) -> Result<GreyImage, String> {
    let mut cursor = std::io::Cursor::new(bytes);
    let (width, height) = jpeg_size_cursor(&mut cursor)?;
    refuse_raster_dims(width, height)?;
    decode_jpeg_pixels(bytes)
}

#[cfg(test)]
fn jpeg_size_cursor(cursor: &mut std::io::Cursor<&[u8]>) -> Result<(u32, u32), String> {
    // `jpeg_size` reads a File. The in-memory path parses the same markers.
    use std::io::Read;
    let mut marker = [0u8; 2];
    cursor.read_exact(&mut marker).map_err(|_| "JPEG header is truncated".to_string())?;
    if marker != [0xFF, 0xD8] {
        return Err("raster image is not a JPEG".into());
    }
    loop {
        let mut lead = [0u8; 1];
        cursor.read_exact(&mut lead).map_err(|_| "JPEG header is truncated".to_string())?;
        if lead[0] != 0xFF {
            return Err("JPEG marker is missing".into());
        }
        let mut kind = [0u8; 1];
        loop {
            cursor.read_exact(&mut kind).map_err(|_| "JPEG header is truncated".to_string())?;
            if kind[0] != 0xFF {
                break;
            }
        }
        let code = kind[0];
        if code == 0xD9 {
            return Err("JPEG has no frame size".into());
        }
        if code == 0xD8 || (0xD0..=0xD7).contains(&code) {
            continue;
        }
        let mut len_bytes = [0u8; 2];
        cursor.read_exact(&mut len_bytes).map_err(|_| "JPEG header is truncated".to_string())?;
        let len = usize::from(u16::from_be_bytes(len_bytes));
        if len < 2 {
            return Err("JPEG marker length is invalid".into());
        }
        let payload = len - 2;
        let sof = matches!(code, 0xC0 | 0xC1 | 0xC2 | 0xC3 | 0xC5 | 0xC6 | 0xC7 | 0xC9 | 0xCA | 0xCB | 0xCD | 0xCE | 0xCF);
        if sof {
            if payload < 5 {
                return Err("JPEG frame header is truncated".into());
            }
            let mut frame = [0u8; 5];
            cursor.read_exact(&mut frame).map_err(|_| "JPEG frame header is truncated".to_string())?;
            let height = u32::from(u16::from_be_bytes([frame[1], frame[2]]));
            let width = u32::from(u16::from_be_bytes([frame[3], frame[4]]));
            return Ok((width, height));
        }
        let skip = u64::try_from(payload).map_err(|_| "JPEG marker is too large".to_string())?;
        std::io::Seek::seek(cursor, std::io::SeekFrom::Current(i64::try_from(skip).map_err(|_| "JPEG marker is too large".to_string())?))
            .map_err(|_| "JPEG header is truncated".to_string())?;
    }
}

fn decode_jpeg_pixels(bytes: &[u8]) -> Result<GreyImage, String> {
    let mut decoder = jpeg_decoder::Decoder::new(std::io::Cursor::new(bytes));
    let pixels = decoder.decode().map_err(|err| err.to_string())?;
    let info = decoder.info().ok_or_else(|| "JPEG has no frame".to_string())?;
    let (samples, rgb) = match info.pixel_format {
        jpeg_decoder::PixelFormat::L8 => (1usize, false),
        jpeg_decoder::PixelFormat::RGB24 => (3, true),
        jpeg_decoder::PixelFormat::L16 => return Err("raster JPEG must be 8-bit grayscale or RGB".into()),
        jpeg_decoder::PixelFormat::CMYK32 => return Err("raster JPEG must be grayscale or RGB".into()),
    };
    let width = u32::from(info.width);
    let height = u32::from(info.height);
    let mut lightness = Vec::new();
    for y in 0..height {
        for x in 0..width {
            let offset = usize::try_from(y)
                .ok()
                .and_then(|y| y.checked_mul(usize::try_from(width).ok()?))
                .and_then(|row| row.checked_add(usize::try_from(x).ok()?))
                .and_then(|index| index.checked_mul(samples))
                .ok_or_else(|| "JPEG is too large".to_string())?;
            let value = if rgb {
                let red = *pixels.get(offset).ok_or_else(|| "JPEG pixel is short".to_string())?;
                let green = *pixels.get(offset.saturating_add(1)).ok_or_else(|| "JPEG pixel is short".to_string())?;
                let blue = *pixels.get(offset.saturating_add(2)).ok_or_else(|| "JPEG pixel is short".to_string())?;
                (0.2126 * f64::from(red) + 0.7152 * f64::from(green) + 0.0722 * f64::from(blue)) / 255.0
            } else {
                let sample = *pixels.get(offset).ok_or_else(|| "JPEG pixel is short".to_string())?;
                f64::from(sample) / 255.0
            };
            lightness.push(value);
        }
    }
    GreyImage::new(width, height, lightness).map_err(|err| err.to_string())
}

fn op_err(op: &Operation, err: impl std::fmt::Display) -> CliError {
    CliError::run(format!("operation {}: {err}", op.name()))
}

fn pose(x: f64, y: f64, z: f64) -> Result<Pose, CliError> {
    let tip = Vec3::new(x, y, z).map_err(|err| CliError::run(err.to_string()))?;
    Pose::new(tip, Vec3::Z).map_err(|err| CliError::run(err.to_string()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn p2_and_p5_round_trip_lightness() {
        let p2 = b"P2\n# c\n2 1\n255\n0 255\n";
        let ascii = parse_pgm(p2).unwrap();
        assert_eq!(ascii.width(), 2);
        assert_eq!(ascii.height(), 1);
        assert!((ascii.lightness_at(0, 0).unwrap() - 0.0).abs() < 1e-12);
        assert!((ascii.lightness_at(1, 0).unwrap() - 1.0).abs() < 1e-12);
        let p5 = [b"P5\n2 1\n255\n".as_slice(), &[0u8, 255][..]].concat();
        let binary = parse_pgm(&p5).unwrap();
        assert_eq!(binary, ascii);
    }

    #[test]
    fn png_grey_round_trip_ignores_dpi() {
        let mut bytes = Vec::new();
        {
            let mut encoder = png::Encoder::new(&mut bytes, 2, 1);
            encoder.set_color(png::ColorType::Grayscale);
            encoder.set_depth(png::BitDepth::Eight);
            let mut writer = encoder.write_header().unwrap();
            writer.write_image_data(&[0, 255]).unwrap();
        }
        let image = decode_png(&bytes).unwrap();
        assert_eq!(image.width(), 2);
        assert!((image.lightness_at(0, 0).unwrap() - 0.0).abs() < 1e-12);
        assert!((image.lightness_at(1, 0).unwrap() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn oversized_png_is_refused_from_the_header() {
        let mut bytes = vec![0x89, b'P', b'N', b'G', b'\r', b'\n', 0x1a, b'\n'];
        bytes.extend_from_slice(&13u32.to_be_bytes());
        bytes.extend_from_slice(b"IHDR");
        bytes.extend_from_slice(&20_000u32.to_be_bytes());
        bytes.extend_from_slice(&20_000u32.to_be_bytes());
        let err = decode_png(&bytes).unwrap_err();
        assert!(err.contains("8192") || err.contains("pixels on a side"), "{err}");
    }

    #[test]
    fn garbage_jpeg_is_refused() {
        let err = decode_jpeg(b"not a jpeg").unwrap_err();
        assert!(!err.is_empty(), "{err}");
    }

    #[test]
    fn png_with_alpha_is_refused() {
        let mut bytes = Vec::new();
        {
            let mut encoder = png::Encoder::new(&mut bytes, 1, 1);
            encoder.set_color(png::ColorType::GrayscaleAlpha);
            encoder.set_depth(png::BitDepth::Eight);
            let mut writer = encoder.write_header().unwrap();
            writer.write_image_data(&[0, 255]).unwrap();
        }
        let err = decode_png(&bytes).unwrap_err();
        assert!(err.contains("opaque"), "{err}");
    }
}
