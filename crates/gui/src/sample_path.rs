//! Sample path and timeline-rail math for the placeholder history strip.
//!
//! The numbers are display geometry for the shell. They are not a machining recommendation and
//! they are not produced by a planner. A later toolpath can implement [`ScrubSource`].

use eframe::egui::{self, Color32, Pos2, Rect, Sense, Stroke, Vec2};

use crate::theme;

/// Gap between chapter segments, in pixels.
pub const RAIL_GAP_PX: f64 = 4.0;
/// How close a click must be to a chapter marker to count as the marker, in pixels.
pub const RAIL_HIT_PX: f64 = 8.0;

/// Tool shape carried by a sample move. Only an end mill draws a cylinder.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PathTool {
    /// Round tool. `diameter_mm` and `length_mm` size the placeholder cylinder.
    EndMill { diameter_mm: f64, length_mm: f64 },
    /// Any other shape. The viewport draws a mark, not a cylinder.
    Unspecified,
}

/// One operation on a scrubbable path.
#[derive(Debug, Clone, PartialEq)]
pub struct PathOp {
    /// Caption such as `Op 1`.
    pub name: String,
    /// Tool identity. A change from the previous op is a chapter marker.
    pub tool_id: u32,
    /// Shape at this operation.
    pub tool: PathTool,
    /// Polyline in millimetres.
    pub points: Vec<[f64; 3]>,
    /// Length of `points`, in millimetres.
    pub length_mm: f64,
}

impl PathOp {
    fn new(name: String, tool_id: u32, tool: PathTool, points: Vec<[f64; 3]>) -> Self {
        let length_mm = polyline_length(&points);
        Self { name, tool_id, tool, points, length_mm }
    }
}

/// A path the rail and the viewport can scrub without calling a planner.
#[derive(Debug, Clone, PartialEq)]
pub struct SamplePath {
    /// Operations in order.
    pub ops: Vec<PathOp>,
}

impl SamplePath {
    /// Twenty generic operations. Tool identity changes every five ops.
    pub fn demo_twenty() -> Self {
        let mut ops = Vec::with_capacity(20);
        for index in 0..20 {
            let tool_id = u32::try_from(index / 5).unwrap_or(0).saturating_add(1);
            let tool = if tool_id % 2 == 1 { PathTool::EndMill { diameter_mm: 8.0, length_mm: 20.0 } } else { PathTool::Unspecified };
            let y = f64::from(u32::try_from(index).unwrap_or(0)) * 6.0;
            let points = vec![[0.0, y, 0.0], [12.0, y, 0.0]];
            let name = format!("Op {}", index + 1);
            ops.push(PathOp::new(name, tool_id, tool, points));
        }
        Self { ops }
    }

    /// Sum of operation lengths, in millimetres.
    pub fn total_mm(&self) -> f64 {
        self.ops.iter().map(|op| finite_nonneg(op.length_mm)).sum()
    }
}

/// Where the tool sits at a scrub position.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PathPose {
    /// Point on the polyline, millimetres.
    pub point: [f64; 3],
    /// Tool at that operation.
    pub tool: PathTool,
    /// Operation index.
    pub op_index: usize,
}

/// Something the rail can scrub. The sample path implements this; a real toolpath can too.
pub trait ScrubSource {
    /// Path length in millimetres.
    fn total_mm(&self) -> f64;
    /// Number of operations.
    fn op_count(&self) -> usize;
    /// Distance from the start of the path to the start of operation `index`.
    fn jump_to_op(&self, index: usize) -> Option<f64>;
    /// True when operation `index` starts with a different tool than the one before it.
    fn tool_change_before(&self, index: usize) -> bool;
    /// Tool pose at `position_mm`.
    fn pose_at(&self, position_mm: f64) -> Option<PathPose>;
}

impl ScrubSource for SamplePath {
    fn total_mm(&self) -> f64 {
        SamplePath::total_mm(self)
    }

    fn op_count(&self) -> usize {
        self.ops.len()
    }

    fn jump_to_op(&self, index: usize) -> Option<f64> {
        if index >= self.ops.len() {
            return None;
        }
        let mut start = 0.0;
        for op in self.ops.iter().take(index) {
            start += finite_nonneg(op.length_mm);
        }
        Some(start)
    }

    fn tool_change_before(&self, index: usize) -> bool {
        let Some(op) = self.ops.get(index) else {
            return false;
        };
        let Some(prev) = index.checked_sub(1).and_then(|prev| self.ops.get(prev)) else {
            return false;
        };
        op.tool_id != prev.tool_id
    }

    fn pose_at(&self, position_mm: f64) -> Option<PathPose> {
        if self.ops.is_empty() {
            return None;
        }
        let pos = finite_nonneg(position_mm).min(self.total_mm());
        let mut covered = 0.0;
        for (op_index, op) in self.ops.iter().enumerate() {
            let len = finite_nonneg(op.length_mm);
            let end = covered + len;
            let last = op_index + 1 == self.ops.len();
            if pos < end || last {
                let local = (pos - covered).clamp(0.0, len);
                let point = point_along(&op.points, local).unwrap_or([0.0, 0.0, 0.0]);
                return Some(PathPose { point, tool: op.tool, op_index });
            }
            covered = end;
        }
        None
    }
}

/// Scrub position along a sample path. Stage changes do not write this.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScrubState {
    /// Distance from the start, in millimetres.
    pub position_mm: f64,
}

impl Default for ScrubState {
    fn default() -> Self {
        Self { position_mm: 0.0 }
    }
}

impl ScrubState {
    /// Clamp `position_mm` onto `path`.
    pub fn seek(&mut self, path: &SamplePath, position_mm: f64) {
        let total = path.total_mm();
        let pos = if position_mm.is_finite() { position_mm } else { 0.0 };
        self.position_mm = pos.clamp(0.0, total.max(0.0));
    }
}

/// One chapter segment on the rail.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RailSpan {
    /// Operation index.
    pub op_index: usize,
    /// Left edge, pixels.
    pub x0: f64,
    /// Right edge, pixels.
    pub x1: f64,
    /// Start distance, millimetres.
    pub start_mm: f64,
    /// End distance, millimetres.
    pub end_mm: f64,
    /// Pixel x of the marker at the start of this operation. Absent on the first operation.
    pub marker_x: Option<f64>,
    /// The marker is a tool change.
    pub tool_change: bool,
}

/// What a click on the rail does.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RailHit {
    /// Jump to the start of this operation.
    Marker { op_index: usize },
    /// Move the playhead to this distance, millimetres.
    Scrub { position_mm: f64 },
}

/// Map a fraction in `0..=1` to a distance along `total_mm`.
pub fn position_from_fraction(total_mm: f64, fraction: f64) -> f64 {
    let total = finite_nonneg(total_mm);
    if !fraction.is_finite() {
        return 0.0;
    }
    total * fraction.clamp(0.0, 1.0)
}

/// Map a distance to a fraction of `total_mm`. Zero when the path has no length.
pub fn fraction_from_position(total_mm: f64, position_mm: f64) -> f64 {
    let total = finite_nonneg(total_mm);
    if total <= 0.0 || !position_mm.is_finite() {
        return 0.0;
    }
    (position_mm.clamp(0.0, total)) / total
}

/// Chapter spans for a rail of `width_px` with `gap_px` between operations.
pub fn rail_spans(path: &SamplePath, width_px: f64, gap_px: f64) -> Vec<RailSpan> {
    let n = path.ops.len();
    if n == 0 || !width_px.is_finite() || width_px <= 0.0 {
        return Vec::new();
    }
    let gap = if gap_px.is_finite() && gap_px > 0.0 { gap_px } else { 0.0 };
    let gaps = gap * f64::from(u32::try_from(n.saturating_sub(1)).unwrap_or(u32::MAX));
    let usable = (width_px - gaps).max(0.0);
    let seg_w = usable / f64::from(u32::try_from(n).unwrap_or(1).max(1));
    let mut spans = Vec::with_capacity(n);
    let mut start_mm = 0.0;
    let mut prev_x1 = 0.0;
    for (op_index, op) in path.ops.iter().enumerate() {
        let len = finite_nonneg(op.length_mm);
        let x0 = f64::from(u32::try_from(op_index).unwrap_or(0)) * (seg_w + gap);
        let x1 = x0 + seg_w;
        let marker_x = if op_index == 0 { None } else { Some(prev_x1 + (x0 - prev_x1) * 0.5) };
        spans.push(RailSpan { op_index, x0, x1, start_mm, end_mm: start_mm + len, marker_x, tool_change: path.tool_change_before(op_index) });
        start_mm += len;
        prev_x1 = x1;
    }
    spans
}

/// Pixel x of `position_mm` on the rail.
pub fn x_from_position(path: &SamplePath, width_px: f64, gap_px: f64, position_mm: f64) -> f64 {
    let spans = rail_spans(path, width_px, gap_px);
    if spans.is_empty() {
        return 0.0;
    }
    let pos = finite_nonneg(position_mm);
    for span in &spans {
        let last = span.op_index + 1 == spans.len();
        if pos <= span.end_mm || last {
            let len = (span.end_mm - span.start_mm).max(0.0);
            let width = (span.x1 - span.x0).max(0.0);
            if len <= 1e-12 {
                return span.x0;
            }
            let t = ((pos - span.start_mm) / len).clamp(0.0, 1.0);
            return span.x0 + t * width;
        }
    }
    0.0
}

/// Click or drag result at pixel `x_px`.
pub fn hit_test(path: &SamplePath, width_px: f64, gap_px: f64, hit_px: f64, x_px: f64) -> RailHit {
    let spans = rail_spans(path, width_px, gap_px);
    let Some(first) = spans.first() else {
        return RailHit::Scrub { position_mm: 0.0 };
    };
    let x = if x_px.is_finite() { x_px } else { 0.0 };
    let slop = if hit_px.is_finite() && hit_px > 0.0 { hit_px } else { 0.0 };
    let mut best: Option<(f64, usize)> = None;
    for span in &spans {
        let Some(marker_x) = span.marker_x else {
            continue;
        };
        let distance = (x - marker_x).abs();
        if distance <= slop && best.is_none_or(|(best_distance, _)| distance < best_distance) {
            best = Some((distance, span.op_index));
        }
    }
    if let Some((_, op_index)) = best {
        return RailHit::Marker { op_index };
    }
    if x <= first.x0 {
        return RailHit::Scrub { position_mm: first.start_mm };
    }
    for span in &spans {
        if x <= span.x1 || span.op_index + 1 == spans.len() {
            let width = (span.x1 - span.x0).max(0.0);
            let t = if width <= 1e-12 { 0.0 } else { ((x - span.x0) / width).clamp(0.0, 1.0) };
            let position_mm = span.start_mm + t * (span.end_mm - span.start_mm);
            return RailHit::Scrub { position_mm };
        }
    }
    RailHit::Scrub { position_mm: path.total_mm() }
}

/// Polyline from the start through `position_mm`.
pub fn prefix_points(path: &SamplePath, position_mm: f64) -> Vec<[f64; 3]> {
    let pos = finite_nonneg(position_mm).min(path.total_mm());
    let mut out = Vec::new();
    let mut covered = 0.0;
    for op in &path.ops {
        let len = finite_nonneg(op.length_mm);
        let local = (pos - covered).clamp(0.0, len);
        let include_start = out.is_empty();
        append_along(&op.points, local, include_start, &mut out);
        covered += len;
        if pos <= covered + 1e-9 {
            break;
        }
    }
    if let Some(pose) = path.pose_at(pos) {
        push_point(&mut out, pose.point);
    }
    out
}

/// Draw the sample rail. Returns a new scrub distance when the pointer clicks or drags.
pub fn show_rail(ui: &mut egui::Ui, path: &SamplePath, scrub: ScrubState) -> Option<f64> {
    ui.label(egui::RichText::new("History").color(theme::MUTED).size(12.0));
    let width = ui.available_width().max(1.0);
    let (rect, response) = ui.allocate_exact_size(Vec2::new(width, 28.0), Sense::click_and_drag());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 3.0, theme::WIDGET);
    let spans = rail_spans(path, f64::from(rect.width()), RAIL_GAP_PX);
    for span in &spans {
        let x0 = rect.left() + span.x0 as f32;
        let x1 = rect.left() + span.x1 as f32;
        if x1 > x0 {
            painter.rect_filled(Rect::from_min_max(Pos2::new(x0, rect.top() + 8.0), Pos2::new(x1, rect.bottom() - 8.0)), 2.0, theme::ACCENT);
        }
        if let Some(marker_x) = span.marker_x {
            let x = rect.left() + marker_x as f32;
            let color = if span.tool_change { theme::OVERRIDE } else { Color32::WHITE };
            let top = if span.tool_change { rect.top() + 2.0 } else { rect.top() + 4.0 };
            painter.line_segment([Pos2::new(x, top), Pos2::new(x, rect.bottom() - 2.0)], Stroke::new(2.0, color));
        }
    }
    let play_x = rect.left() + x_from_position(path, f64::from(rect.width()), RAIL_GAP_PX, scrub.position_mm) as f32;
    painter.line_segment([Pos2::new(play_x, rect.top()), Pos2::new(play_x, rect.bottom())], Stroke::new(1.5, theme::TOOL));
    if response.clicked() || response.dragged() {
        let x = response.interact_pointer_pos().map(|pos| f64::from(pos.x - rect.left())).unwrap_or(0.0);
        return Some(match hit_test(path, f64::from(rect.width()), RAIL_GAP_PX, RAIL_HIT_PX, x) {
            RailHit::Marker { op_index } => path.jump_to_op(op_index).unwrap_or(0.0),
            RailHit::Scrub { position_mm } => position_mm,
        });
    }
    None
}

/// Draw the sample path in the main viewport, up to `position_mm`, with an end-mill cylinder.
pub fn paint_viewport(ui: &mut egui::Ui, path: &SamplePath, position_mm: f64, notice: &str) {
    let available = ui.available_size();
    if available.x < 2.0 || available.y < 2.0 {
        return;
    }
    let (rect, _) = ui.allocate_exact_size(available, Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0, theme::VIEWPORT);
    painter.rect_stroke(rect, 4.0, Stroke::new(1.0, theme::BORDER), egui::StrokeKind::Inside);
    let bounds = path_bounds(path);
    let view = campanion_view::View::fit(bounds, f64::from(rect.width()), f64::from(rect.height()), 36.0);
    let full = all_points(path);
    draw_polyline(&painter, &view, rect, &full, Stroke::new(1.2, theme::MUTED));
    let prefix = prefix_points(path, position_mm);
    draw_polyline(&painter, &view, rect, &prefix, Stroke::new(2.2, theme::CUT));
    if let Some(pose) = path.pose_at(position_mm) {
        let screen = to_pos(&view, rect, [pose.point[0], pose.point[1]]);
        match pose.tool {
            PathTool::EndMill { diameter_mm, .. } => {
                let radius = ((finite_nonneg(diameter_mm) * view.scale) * 0.5).max(4.0) as f32;
                painter.circle_stroke(screen, radius, Stroke::new(1.6, theme::TOOL));
                painter.circle_filled(screen, 2.0, theme::TOOL);
            }
            PathTool::Unspecified => {
                painter.circle_stroke(screen, 4.0, Stroke::new(1.4, theme::TOOL));
            }
        }
    }
    painter.text(rect.left_top() + Vec2::new(8.0, 6.0), egui::Align2::LEFT_TOP, "Sample path", egui::FontId::proportional(12.0), theme::TEXT);
    if !notice.is_empty() {
        painter.text(rect.left_top() + Vec2::new(8.0, 22.0), egui::Align2::LEFT_TOP, notice, egui::FontId::proportional(11.0), theme::OVERRIDE);
    }
}

fn draw_polyline(painter: &egui::Painter, view: &campanion_view::View, rect: Rect, points: &[[f64; 3]], stroke: Stroke) {
    if points.len() < 2 {
        return;
    }
    let screen: Vec<Pos2> = points.iter().map(|point| to_pos(view, rect, [point[0], point[1]])).collect();
    painter.add(egui::Shape::line(screen, stroke));
}

fn to_pos(view: &campanion_view::View, rect: Rect, point: [f64; 2]) -> Pos2 {
    let screen = view.to_screen(point, f64::from(rect.width()), f64::from(rect.height()));
    Pos2::new(rect.left() + screen[0] as f32, rect.top() + screen[1] as f32)
}

fn path_bounds(path: &SamplePath) -> ([f64; 2], [f64; 2]) {
    let mut min = [f64::INFINITY, f64::INFINITY];
    let mut max = [f64::NEG_INFINITY, f64::NEG_INFINITY];
    for point in all_points(path) {
        min[0] = min[0].min(point[0]);
        min[1] = min[1].min(point[1]);
        max[0] = max[0].max(point[0]);
        max[1] = max[1].max(point[1]);
    }
    if !min[0].is_finite() {
        return ([0.0, 0.0], [1.0, 1.0]);
    }
    (min, max)
}

fn all_points(path: &SamplePath) -> Vec<[f64; 3]> {
    let mut points = Vec::new();
    for op in &path.ops {
        points.extend(op.points.iter().copied());
    }
    points
}

fn append_along(points: &[[f64; 3]], distance: f64, include_start: bool, out: &mut Vec<[f64; 3]>) {
    let Some(first) = points.first().copied() else {
        return;
    };
    if include_start {
        push_point(out, first);
    }
    if !distance.is_finite() || distance <= 0.0 {
        return;
    }
    let mut remain = distance;
    for pair in points.windows(2) {
        let a = pair[0];
        let b = pair[1];
        let len = dist3(a, b);
        if !len.is_finite() || len <= 1e-12 {
            continue;
        }
        if remain >= len - 1e-9 {
            push_point(out, b);
            remain -= len;
            if remain <= 1e-9 {
                break;
            }
        } else {
            let t = remain / len;
            push_point(out, [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]);
            break;
        }
    }
}

fn point_along(points: &[[f64; 3]], distance: f64) -> Option<[f64; 3]> {
    let mut out = Vec::new();
    append_along(points, distance, true, &mut out);
    out.last().copied()
}

fn push_point(out: &mut Vec<[f64; 3]>, point: [f64; 3]) {
    if out.last().is_some_and(|prev| dist3(*prev, point) <= 1e-9) {
        return;
    }
    out.push(point);
}

fn polyline_length(points: &[[f64; 3]]) -> f64 {
    points.windows(2).map(|pair| finite_nonneg(dist3(pair[0], pair[1]))).sum()
}

fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let dz = b[2] - a[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn finite_nonneg(value: f64) -> f64 {
    if value.is_finite() && value > 0.0 { value } else { 0.0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn demo() -> SamplePath {
        SamplePath::demo_twenty()
    }

    #[test]
    fn demo_has_twenty_ops_and_tool_change_markers() {
        let path = demo();
        assert_eq!(path.op_count(), 20);
        assert_eq!(path.ops[0].name, "Op 1");
        assert_eq!(path.ops[19].name, "Op 20");
        assert!(path.ops.iter().all(|op| (op.length_mm - 12.0).abs() < 1e-9));
        assert!((path.total_mm() - 240.0).abs() < 1e-6);
        let changes: Vec<usize> = (0..20).filter(|index| path.tool_change_before(*index)).collect();
        assert_eq!(changes, vec![5, 10, 15]);
        let spans = rail_spans(&path, 400.0, RAIL_GAP_PX);
        assert_eq!(spans.len(), 20);
        assert!(spans[0].marker_x.is_none());
        assert!(spans.iter().skip(1).all(|span| span.marker_x.is_some()));
        assert!(spans[5].tool_change && spans[10].tool_change && spans[15].tool_change);
        assert!(!spans[1].tool_change);
    }

    #[test]
    fn fraction_and_index_map_to_distance() {
        let path = demo();
        assert!((position_from_fraction(path.total_mm(), 0.0)).abs() < 1e-9);
        assert!((position_from_fraction(path.total_mm(), 0.5) - 120.0).abs() < 1e-6);
        assert!((position_from_fraction(path.total_mm(), 2.0) - 240.0).abs() < 1e-6);
        assert!((fraction_from_position(path.total_mm(), 120.0) - 0.5).abs() < 1e-9);
        assert!((fraction_from_position(0.0, 10.0)).abs() < 1e-12);
        assert_eq!(path.jump_to_op(0), Some(0.0));
        assert_eq!(path.jump_to_op(5).map(|value| (value - 60.0).abs() < 1e-6), Some(true));
        assert_eq!(path.jump_to_op(19).map(|value| (value - 228.0).abs() < 1e-6), Some(true));
        assert_eq!(path.jump_to_op(20), None);
    }

    #[test]
    fn marker_hit_jumps_and_segment_click_scrubs() {
        let path = demo();
        let width = 400.0;
        let spans = rail_spans(&path, width, RAIL_GAP_PX);
        let marker = spans[5].marker_x.unwrap_or(-1.0);
        assert!(marker >= 0.0);
        assert_eq!(hit_test(&path, width, RAIL_GAP_PX, RAIL_HIT_PX, marker), RailHit::Marker { op_index: 5 });
        let jumped = path.jump_to_op(5).unwrap_or(-1.0);
        assert!((jumped - 60.0).abs() < 1e-6);
        let mid_x = (spans[0].x0 + spans[0].x1) * 0.5;
        let hit = hit_test(&path, width, RAIL_GAP_PX, RAIL_HIT_PX, mid_x);
        assert!(matches!(hit, RailHit::Scrub { position_mm } if (position_mm - 6.0).abs() < 0.5));
    }

    #[test]
    fn midpoint_round_trips_through_the_rail() {
        let path = demo();
        let width = 400.0;
        let position = 6.0;
        let x = x_from_position(&path, width, RAIL_GAP_PX, position);
        let hit = hit_test(&path, width, RAIL_GAP_PX, RAIL_HIT_PX, x);
        assert!(matches!(hit, RailHit::Scrub { position_mm } if (position_mm - position).abs() < 0.5));
    }

    #[test]
    fn prefix_and_end_mill_follow_the_scrub_position() {
        let path = demo();
        let prefix = prefix_points(&path, 6.0);
        assert!(prefix.len() >= 2);
        assert!((prefix[0][0]).abs() < 1e-6);
        let end = prefix.last().copied().unwrap_or([f64::NAN, 0.0, 0.0]);
        assert!((end[0] - 6.0).abs() < 1e-6);
        let pose = path.pose_at(6.0).unwrap_or(PathPose { point: [f64::NAN, 0.0, 0.0], tool: PathTool::Unspecified, op_index: 99 });
        assert_eq!(pose.op_index, 0);
        assert_eq!(pose.tool, PathTool::EndMill { diameter_mm: 8.0, length_mm: 20.0 });
        assert!((pose.point[0] - 6.0).abs() < 1e-6);
        let later = path.pose_at(path.jump_to_op(5).unwrap_or(0.0));
        assert_eq!(later.map(|pose| pose.op_index), Some(5));
        assert_eq!(later.map(|pose| pose.tool), Some(PathTool::Unspecified));
        let mut scrub = ScrubState::default();
        scrub.seek(&path, 6.0);
        assert!((scrub.position_mm - 6.0).abs() < 1e-9);
        scrub.seek(&path, 10_000.0);
        assert!((scrub.position_mm - path.total_mm()).abs() < 1e-6);
    }
}
