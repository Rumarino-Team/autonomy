//! Hue-saturation histogram tracking (CAMShift-style mean shift).
const std = @import("std");
const ColorTrack = @import("ColorTrack.zig");

pub const hue_bins: usize = 16;
pub const sat_bins: usize = 8;
pub const hist_len: usize = hue_bins * sat_bins;
pub const min_side: f32 = 0.04;
pub const min_lock_pixels: usize = 64;
pub const min_confidence: f32 = 0.12;
pub const max_mean_shift_iters: usize = 4;
const smooth_alpha: f32 = 0.28;
const max_step_norm: f32 = 0.035;
const mean_shift_weight_floor: f64 = 0.025;
const region_weight_floor: f64 = 0.04;

pub const Lock = struct {
    hist: [hist_len]f32 = @splat(0),
    cx: f32 = 0.5,
    cy: f32 = 0.5,
    side: f32 = 0.1,
    init_side: f32 = 0.1,
    smooth_cx: f32 = 0.5,
    smooth_cy: f32 = 0.5,
    /// VLM square on the propose snapshot (unchanged while mean-shift runs).
    init_box: [4]f32 = .{ 0, 0, 0, 0 },

    pub fn boxNorm(self: *const Lock) [4]f32 {
        const h = self.side * 0.5;
        return .{
            std.math.clamp(self.cx - h, 0, 1),
            std.math.clamp(self.cy - h, 0, 1),
            std.math.clamp(self.cx + h, 0, 1),
            std.math.clamp(self.cy + h, 0, 1),
        };
    }
};

pub fn validateSquare(cx: f32, cy: f32, side: f32) !void {
    if (!std.math.isFinite(cx) or !std.math.isFinite(cy) or !std.math.isFinite(side)) return error.InvalidSquare;
    if (side < min_side or side > 1) return error.InvalidSquare;
    const h = side * 0.5;
    if (cx - h < 0 or cx + h > 1 or cy - h < 0 or cy + h > 1) return error.InvalidSquare;
}

/// Re-build histogram on a new frame using the frozen VLM `init_box`.
pub fn relockFromInit(image: ColorTrack.Image, state: *Lock) !void {
    const b = state.init_box;
    if (b[2] <= b[0] or b[3] <= b[1]) return error.InvalidSquare;
    const cx = (b[0] + b[2]) * 0.5;
    const cy = (b[1] + b[3]) * 0.5;
    const side = state.init_side;
    const frozen = state.init_box;
    var fresh = try lock(image, cx, cy, side);
    fresh.init_box = frozen;
    state.hist = fresh.hist;
    state.cx = fresh.cx;
    state.cy = fresh.cy;
    state.side = fresh.side;
    state.smooth_cx = cx;
    state.smooth_cy = cy;
}

pub fn lock(image: ColorTrack.Image, cx: f32, cy: f32, side: f32) !Lock {
    try validateSquare(cx, cy, side);
    var out: Lock = .{ .cx = cx, .cy = cy, .side = side };
    const count = try fillHistogram(image, &out.hist, cx, cy, side);
    if (count < min_lock_pixels) return error.WeakLock;
    normalizeHist(&out.hist);
    out.init_side = side;
    out.smooth_cx = cx;
    out.smooth_cy = cy;
    out.init_box = out.boxNorm();
    return out;
}

pub fn track(image: ColorTrack.Image, state: *Lock) ?ColorTrack.TrackResult {
    const wf: f32 = @floatFromInt(image.width);
    const hf: f32 = @floatFromInt(image.height);
    state.side = state.init_side;
    const pad = state.side * 0.25;
    const x0 = @max(0, @as(i32, @intFromFloat((state.cx - pad - state.side * 0.5) * wf)));
    const y0 = @max(0, @as(i32, @intFromFloat((state.cy - pad - state.side * 0.5) * hf)));
    const x1 = @min(@as(i32, @intCast(image.width)) - 1, @as(i32, @intFromFloat((state.cx + pad + state.side * 0.5) * wf)));
    const y1 = @min(@as(i32, @intCast(image.height)) - 1, @as(i32, @intFromFloat((state.cy + pad + state.side * 0.5) * hf)));
    if (x1 <= x0 or y1 <= y0) return null;

    var cx = state.smooth_cx * wf;
    var cy = state.smooth_cy * hf;
    const win_w = state.side * wf;
    const win_h = state.side * hf;

    var iter: usize = 0;
    while (iter < max_mean_shift_iters) : (iter += 1) {
        const wx0 = @max(x0, @as(i32, @intFromFloat(cx - win_w * 0.5)));
        const wy0 = @max(y0, @as(i32, @intFromFloat(cy - win_h * 0.5)));
        const wx1 = @min(x1, @as(i32, @intFromFloat(cx + win_w * 0.5)));
        const wy1 = @min(y1, @as(i32, @intFromFloat(cy + win_h * 0.5)));
        if (wx1 <= wx0 or wy1 <= wy0) return null;

        var sum_w: f64 = 0;
        var sum_x: f64 = 0;
        var sum_y: f64 = 0;
        var y: i32 = wy0;
        while (y <= wy1) : (y += 1) {
            var x: i32 = wx0;
            while (x <= wx1) : (x += 1) {
                const w = histWeight(image, &state.hist, @intCast(x), @intCast(y));
                if (w < mean_shift_weight_floor) continue;
                sum_w += w;
                sum_x += w * @as(f64, @floatFromInt(x));
                sum_y += w * @as(f64, @floatFromInt(y));
            }
        }
        if (sum_w < 8) return null;
        const new_cx = @as(f32, @floatCast(sum_x / sum_w));
        const new_cy = @as(f32, @floatCast(sum_y / sum_w));
        if (@abs(new_cx - cx) < 0.5 and @abs(new_cy - cy) < 0.5) break;
        cx = new_cx;
        cy = new_cy;
    }

    var raw_cx = std.math.clamp(cx / wf, 0, 1);
    var raw_cy = std.math.clamp(cy / hf, 0, 1);
    raw_cx = clampStep(state.smooth_cx, raw_cx, max_step_norm);
    raw_cy = clampStep(state.smooth_cy, raw_cy, max_step_norm);
    state.smooth_cx = state.smooth_cx * (1 - smooth_alpha) + raw_cx * smooth_alpha;
    state.smooth_cy = state.smooth_cy * (1 - smooth_alpha) + raw_cy * smooth_alpha;
    state.cx = state.smooth_cx;
    state.cy = state.smooth_cy;

    const mass = regionMass(image, &state.hist, state.cx, state.cy, state.side);
    if (mass.count < 16) return null;
    const conf = @as(f32, @floatCast(mass.mean_weight));
    if (conf < min_confidence) return null;

    const area_ratio = @as(f32, @floatFromInt(mass.count)) / (wf * hf);

    const b = state.boxNorm();
    for (b) |v| if (!std.math.isFinite(v) or v < 0 or v > 1) return null;
    if (b[0] >= b[2] or b[1] >= b[3]) return null;

    return .{
        .box = b,
        .confidence = conf,
        .centroid = .{ state.cx, state.cy },
        .area = area_ratio,
    };
}

const RegionMass = struct {
    count: usize,
    mean_weight: f64,
    span_w: f32,
    span_h: f32,
};

fn regionMass(image: ColorTrack.Image, hist: *const [hist_len]f32, cx: f32, cy: f32, side: f32) RegionMass {
    const wf: f32 = @floatFromInt(image.width);
    const hf: f32 = @floatFromInt(image.height);
    const h = side * 0.5;
    const x0 = @as(i32, @intFromFloat(std.math.clamp(cx - h, 0, 1) * wf));
    const y0 = @as(i32, @intFromFloat(std.math.clamp(cy - h, 0, 1) * hf));
    const x1 = @as(i32, @intFromFloat(std.math.clamp(cx + h, 0, 1) * wf));
    const y1 = @as(i32, @intFromFloat(std.math.clamp(cy + h, 0, 1) * hf));
    var count: usize = 0;
    var sum: f64 = 0;
    var min_x: i32 = x1;
    var max_x: i32 = x0;
    var min_y: i32 = y1;
    var max_y: i32 = y0;
    var y: i32 = y0;
    while (y <= y1) : (y += 1) {
        var x: i32 = x0;
        while (x <= x1) : (x += 1) {
            const w = histWeight(image, hist, @intCast(x), @intCast(y));
            if (w < region_weight_floor) continue;
            count += 1;
            sum += w;
            min_x = @min(min_x, x);
            max_x = @max(max_x, x);
            min_y = @min(min_y, y);
            max_y = @max(max_y, y);
        }
    }
    return .{
        .count = count,
        .mean_weight = if (count == 0) 0 else sum / @as(f64, @floatFromInt(count)),
        .span_w = @as(f32, @floatFromInt(@max(0, max_x - min_x + 1))),
        .span_h = @as(f32, @floatFromInt(@max(0, max_y - min_y + 1))),
    };
}

fn fillHistogram(image: ColorTrack.Image, hist: *[hist_len]f32, cx: f32, cy: f32, side: f32) !usize {
    @memset(hist, 0);
    const wf: f32 = @floatFromInt(image.width);
    const hf: f32 = @floatFromInt(image.height);
    const h = side * 0.5;
    const x0 = @as(usize, @intFromFloat(std.math.clamp(cx - h, 0, 1) * wf));
    const y0 = @as(usize, @intFromFloat(std.math.clamp(cy - h, 0, 1) * hf));
    const x1 = @min(image.width, @as(usize, @intFromFloat(std.math.clamp(cx + h, 0, 1) * wf)));
    const y1 = @min(image.height, @as(usize, @intFromFloat(std.math.clamp(cy + h, 0, 1) * hf)));
    if (x1 <= x0 or y1 <= y0) return error.WeakLock;
    var count: usize = 0;
    var y = y0;
    while (y < y1) : (y += 1) {
        var x = x0;
        while (x < x1) : (x += 1) {
            const i = (y * image.width + x) * 3;
            const hsv = ColorTrack.bgrToHsv(.{ image.bgr[i], image.bgr[i + 1], image.bgr[i + 2] });
            if (hsv[1] < 12 and hsv[2] < 40) continue;
            const bin = hueSatBin(hsv[0], hsv[1], hsv[2]);
            hist[bin] += 1;
            count += 1;
        }
    }
    return count;
}

fn normalizeHist(hist: *[hist_len]f32) void {
    var sum: f32 = 0;
    for (hist) |v| sum += v;
    if (sum <= 1e-6) return;
    for (hist) |*v| v.* /= sum;
}

/// Low-saturation pixels (white/gray) bucket by brightness so hats and bottles still lock.
fn hueSatBin(h: u8, s: u8, v: u8) usize {
    const hi = @min(@as(usize, h) * hue_bins / 180, hue_bins - 1);
    const si = if (s >= 40)
        @min(@as(usize, s) * sat_bins / 256, sat_bins - 1)
    else
        @min(@as(usize, v) * sat_bins / 256, sat_bins - 1);
    return hi * sat_bins + si;
}

fn clampStep(prev: f32, next: f32, max_step: f32) f32 {
    const d = next - prev;
    if (d > max_step) return prev + max_step;
    if (d < -max_step) return prev - max_step;
    return next;
}

fn histWeight(image: ColorTrack.Image, hist: *const [hist_len]f32, x: usize, y: usize) f64 {
    if (x >= image.width or y >= image.height) return 0;
    const i = (y * image.width + x) * 3;
    const hsv = ColorTrack.bgrToHsv(.{ image.bgr[i], image.bgr[i + 1], image.bgr[i + 2] });
    const bin = hueSatBin(hsv[0], hsv[1], hsv[2]);
    return hist[bin];
}

test "lock shift and dimming" {
    var buf_a: [160 * 120 * 3]u8 = undefined;
    var buf_b: [160 * 120 * 3]u8 = undefined;
  var buf_c: [160 * 120 * 3]u8 = undefined;
    @memset(&buf_a, 64);
    @memset(&buf_b, 64);
    @memset(&buf_c, 64);
    ColorTrack.fillRect(&buf_a, 160, 120, 50, 40, 90, 90, 0, 0, 255);
    ColorTrack.fillRect(&buf_b, 160, 120, 80, 40, 120, 90, 0, 0, 255);
    ColorTrack.fillRect(&buf_c, 160, 120, 50, 40, 90, 90, 0, 0, 180);

    const image_a: ColorTrack.Image = .{ .width = 160, .height = 120, .bgr = &buf_a };
    var lock_state = try lock(image_a, 0.4375, 0.375, 0.25);

    const image_b: ColorTrack.Image = .{ .width = 160, .height = 120, .bgr = &buf_b };
    var hit_b: ?ColorTrack.TrackResult = null;
    var t: usize = 0;
    while (t < 12) : (t += 1) {
        hit_b = track(image_b, &lock_state);
        if (hit_b) |h| {
            if (@abs(h.centroid[0] - 0.625) < 0.12) break;
        }
    }
    try std.testing.expect(hit_b != null);
    try std.testing.expect(@abs(hit_b.?.centroid[0] - 0.625) < 0.12);

    const image_c: ColorTrack.Image = .{ .width = 160, .height = 120, .bgr = &buf_c };
    const hit_c = track(image_c, &lock_state);
    try std.testing.expect(hit_c != null);
    try std.testing.expect(hit_c.?.confidence >= min_confidence);

    @memset(&buf_b, 0);
    const image_empty: ColorTrack.Image = .{ .width = 160, .height = 120, .bgr = &buf_b };
    try std.testing.expect(track(image_empty, &lock_state) == null);
}

test "purple bottle on floor still tracks the lock frame" {
    const w: usize = 160;
    const h: usize = 120;
    var buf: [w * h * 3]u8 = undefined;
    // Beige tile floor (low saturation, bright) plus a purple bottle.
    ColorTrack.fillRect(&buf, w, h, 0, 0, w, h, 180, 190, 200);
    ColorTrack.fillRect(&buf, w, h, 70, 50, 100, 100, 180, 40, 140);
    const image: ColorTrack.Image = .{ .width = w, .height = h, .bgr = &buf };
    // Square covers bottle and a lot of floor, like the viewer LOCK box.
    var lock_state = try lock(image, 0.53, 0.62, 0.45);
    const hit = track(image, &lock_state);
    try std.testing.expect(hit != null);
    try std.testing.expect(hit.?.confidence >= min_confidence);
    try std.testing.expect(@abs(hit.?.centroid[0] - 0.53) < 0.2);
}

test "same pixels after camera tune still track; tune after lock does not" {
    const ImageTune = @import("ImageTune.zig");
    const w: usize = 160;
    const h: usize = 120;
    var raw: [w * h * 3]u8 = undefined;
    ColorTrack.fillRect(&raw, w, h, 0, 0, w, h, 180, 190, 200);
    ColorTrack.fillRect(&raw, w, h, 70, 50, 100, 100, 180, 40, 140);
    const tuned_params: ImageTune.VisionFilters = .{
        .brightness = 0.69,
        .contrast = 1.33,
        .saturation = 1.21,
        .hue = 15,
        .gamma = 1,
    };
    var tuned: [w * h * 3]u8 = undefined;
    ImageTune.apply(&tuned, &raw, w, h, tuned_params);

    const raw_image: ColorTrack.Image = .{ .width = w, .height = h, .bgr = &raw };
    const tuned_image: ColorTrack.Image = .{ .width = w, .height = h, .bgr = &tuned };

    var locked_before = try lock(raw_image, 0.53, 0.62, 0.45);
    const stale = track(tuned_image, &locked_before);
    try std.testing.expect(stale == null);

    var locked_after = try lock(tuned_image, 0.53, 0.62, 0.45);
    const fresh = track(tuned_image, &locked_after);
    try std.testing.expect(fresh != null);
    try std.testing.expect(fresh.?.confidence >= min_confidence);
}