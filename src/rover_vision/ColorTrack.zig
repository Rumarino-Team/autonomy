//! HSV color blob scoring and tracking (OpenCV hue 0-179).
const std = @import("std");

pub const min_occupancy: f32 = 0.002;
pub const max_occupancy: f32 = 0.45;
pub const min_confidence: f32 = 0.12;

pub const Bounds = struct {
    h_min: u8,
    h_max: u8,
    s_min: u8,
    s_max: u8,
    v_min: u8,
    v_max: u8,
};

pub const Candidate = struct {
    name: []const u8 = "",
    bounds: Bounds,
};

pub const Pick = struct {
    index: usize,
    name: []const u8,
    bounds: Bounds,
    occupancy: f32,
    compactness: f32,
    score: f32,
};

pub const TrackResult = struct {
    box: [4]f32,
    confidence: f32,
    centroid: [2]f32,
    area: f32,
};

pub const Image = struct {
    width: usize,
    height: usize,
    bgr: []const u8,
};

pub fn fillRect(bgr: []u8, width: usize, height: usize, x0: usize, y0: usize, x1: usize, y1: usize, b: u8, g: u8, r: u8) void {
    const ymax = @min(y1, height);
    const xmax = @min(x1, width);
    var y = y0;
    while (y < ymax) : (y += 1) {
        var x = x0;
        while (x < xmax) : (x += 1) {
            const i = (y * width + x) * 3;
            bgr[i] = b;
            bgr[i + 1] = g;
            bgr[i + 2] = r;
        }
    }
}

pub fn validateBounds(bounds: Bounds) !Bounds {
    if (bounds.h_min > bounds.h_max) return error.InvalidHueRange;
    if (bounds.s_min > bounds.s_max or bounds.v_min > bounds.v_max) return error.InvalidSatValueRange;
    if (bounds.h_max > 179) return error.InvalidHue;
    if (bounds.s_max > 255 or bounds.v_max > 255) return error.InvalidSatValue;
    return bounds;
}

pub fn scoreMask(image: Image, bounds: Bounds) !struct { occupancy: f32, compactness: f32 } {
    const mask = try std.heap.page_allocator.alloc(u8, image.width * image.height);
    defer std.heap.page_allocator.free(mask);
    try buildMask(image, bounds, mask);
    const area = @as(f32, @floatFromInt(image.width * image.height));
    var occupied: usize = 0;
    for (mask) |v| {
        if (v != 0) occupied += 1;
    }
    if (occupied == 0) return .{ .occupancy = 0, .compactness = 0 };
    const occupancy = @as(f32, @floatFromInt(occupied)) / area;
    const region = largestRegion(mask, image.width, image.height) orelse return .{ .occupancy = occupancy, .compactness = 0 };
    if (region.area < 16) return .{ .occupancy = occupancy, .compactness = 0 };
    const w = region.max_x - region.min_x + 1;
    const h = region.max_y - region.min_y + 1;
    if (w < 1 or h < 1) return .{ .occupancy = occupancy, .compactness = 0 };
    return .{
        .occupancy = occupancy,
        .compactness = @as(f32, @floatFromInt(region.area)) / @as(f32, @floatFromInt(w * h)),
    };
}

pub fn combinedScore(occupancy: f32, compactness: f32) f32 {
    if (occupancy < min_occupancy or occupancy > max_occupancy) return 0;
    if (compactness < 0.15) return 0;
    const size_term = 1.0 - @abs(occupancy - 0.06) / 0.3;
    const clipped = std.math.clamp(size_term, 0, 1);
    return clipped * compactness;
}

pub fn pickBestCandidate(image: Image, candidates: []const Candidate) ?Pick {
    var best: ?Pick = null;
    var best_score: f32 = 0;
    for (candidates, 0..) |candidate, index| {
        const scores = scoreMask(image, candidate.bounds) catch continue;
        const score = combinedScore(scores.occupancy, scores.compactness);
        if (score > best_score) {
            best_score = score;
            best = .{
                .index = index,
                .name = candidate.name,
                .bounds = candidate.bounds,
                .occupancy = scores.occupancy,
                .compactness = scores.compactness,
                .score = score,
            };
        }
    }
    return best;
}

pub fn track(image: Image, bounds: Bounds) !?TrackResult {
    const scores = try scoreMask(image, bounds);
    if (scores.occupancy < min_occupancy) return null;
    const mask = try std.heap.page_allocator.alloc(u8, image.width * image.height);
    defer std.heap.page_allocator.free(mask);
    try buildMask(image, bounds, mask);
    const region = largestRegion(mask, image.width, image.height) orelse return null;
    if (region.area < 16) return null;
    const w = region.max_x - region.min_x + 1;
    const h = region.max_y - region.min_y + 1;
    if (w < 4 or h < 4) return null;
    const confidence = combinedScore(scores.occupancy, scores.compactness);
    if (confidence < min_confidence) return null;
    const wf: f32 = @floatFromInt(image.width);
    const hf: f32 = @floatFromInt(image.height);
    const box = [4]f32{
        @as(f32, @floatFromInt(region.min_x)) / wf,
        @as(f32, @floatFromInt(region.min_y)) / hf,
        @as(f32, @floatFromInt(region.max_x + 1)) / wf,
        @as(f32, @floatFromInt(region.max_y + 1)) / hf,
    };
    for (box) |v| if (!std.math.isFinite(v) or v < 0 or v > 1) return null;
    if (box[0] >= box[2] or box[1] >= box[3]) return null;
    return .{
        .box = box,
        .confidence = confidence,
        .centroid = .{ @floatCast(region.cx / @as(f64, @floatFromInt(image.width))), @floatCast(region.cy / @as(f64, @floatFromInt(image.height))) },
        .area = @as(f32, @floatFromInt(region.area)) / (wf * hf),
    };
}

const Region = struct {
    area: usize,
    min_x: usize,
    min_y: usize,
    max_x: usize,
    max_y: usize,
    cx: f64,
    cy: f64,
};

fn largestRegion(mask: []const u8, width: usize, height: usize) ?Region {
    var labels = std.heap.page_allocator.alloc(u32, mask.len) catch return null;
    defer std.heap.page_allocator.free(labels);
    @memset(labels, 0);
    var current_label: u32 = 0;
    var best: ?Region = null;
    var stack: std.ArrayList(usize) = .empty;
    defer stack.deinit(std.heap.page_allocator);
    var y: usize = 0;
    while (y < height) : (y += 1) {
        var x: usize = 0;
        while (x < width) : (x += 1) {
            const idx = y * width + x;
            if (mask[idx] == 0 or labels[idx] != 0) continue;
            current_label += 1;
            stack.clearRetainingCapacity();
            stack.append(std.heap.page_allocator, idx) catch return null;
            labels[idx] = current_label;
            var area: usize = 0;
            var min_x = x;
            var min_y = y;
            var max_x = x;
            var max_y = y;
            var sum_x: f64 = 0;
            var sum_y: f64 = 0;
            while (stack.pop()) |cur| {
                const cy = cur / width;
                const cx = cur - cy * width;
                area += 1;
                sum_x += @as(f64, @floatFromInt(cx));
                sum_y += @as(f64, @floatFromInt(cy));
                min_x = @min(min_x, cx);
                min_y = @min(min_y, cy);
                max_x = @max(max_x, cx);
                max_y = @max(max_y, cy);
                if (cx > 0) tryPush(mask, labels, &stack, cur - 1, current_label);
                if (cx + 1 < width) tryPush(mask, labels, &stack, cur + 1, current_label);
                if (cy > 0) tryPush(mask, labels, &stack, cur - width, current_label);
                if (cy + 1 < height) tryPush(mask, labels, &stack, cur + width, current_label);
            }
            const region: Region = .{
                .area = area,
                .min_x = min_x,
                .min_y = min_y,
                .max_x = max_x,
                .max_y = max_y,
                .cx = sum_x / @as(f64, @floatFromInt(area)),
                .cy = sum_y / @as(f64, @floatFromInt(area)),
            };
            if (best == null or region.area > best.?.area) best = region;
        }
    }
    return best;
}

fn tryPush(mask: []const u8, labels: []u32, stack: *std.ArrayList(usize), idx: usize, label: u32) void {
    if (mask[idx] == 0 or labels[idx] != 0) return;
    labels[idx] = label;
    stack.append(std.heap.page_allocator, idx) catch {};
}

fn fillInRange(image: Image, bounds: Bounds, mask: []u8) void {
    var y: usize = 0;
    while (y < image.height) : (y += 1) {
        var x: usize = 0;
        while (x < image.width) : (x += 1) {
            const i = (y * image.width + x) * 3;
            const hsv = bgrToHsv(.{ image.bgr[i], image.bgr[i + 1], image.bgr[i + 2] });
            const hit = hsv[0] >= bounds.h_min and hsv[0] <= bounds.h_max and
                hsv[1] >= bounds.s_min and hsv[1] <= bounds.s_max and
                hsv[2] >= bounds.v_min and hsv[2] <= bounds.v_max;
            mask[y * image.width + x] = if (hit) 255 else 0;
        }
    }
}

fn buildMask(image: Image, bounds: Bounds, mask: []u8) !void {
    _ = try validateBounds(bounds);
    fillInRange(image, bounds, mask);
    morphOpenClose(mask, image.width, image.height);
}

fn maskOccupancy(mask: []const u8) f32 {
    var on: usize = 0;
    for (mask) |v| {
        if (v != 0) on += 1;
    }
    return @as(f32, @floatFromInt(on)) / @as(f32, @floatFromInt(mask.len));
}

pub fn bgrToHsv(bgr: [3]u8) [3]u8 {
    const bf = @as(f32, @floatFromInt(bgr[0])) / 255;
    const gf = @as(f32, @floatFromInt(bgr[1])) / 255;
    const rf = @as(f32, @floatFromInt(bgr[2])) / 255;
    const maxv = @max(rf, @max(gf, bf));
    const minv = @min(rf, @min(gf, bf));
    const delta = maxv - minv;
    var h_deg: f32 = 0;
    if (delta > 1e-6) {
        if (maxv == rf) {
            h_deg = (gf - bf) / delta * 60;
            if (h_deg < 0) h_deg += 360;
        } else if (maxv == gf) {
            h_deg = ((bf - rf) / delta + 2) * 60;
        } else {
            h_deg = ((rf - gf) / delta + 4) * 60;
        }
    }
    const s: f32 = if (maxv <= 1e-6) 0 else delta / maxv;
    return .{
        @intFromFloat(std.math.clamp(h_deg / 2, 0, 179)),
        @intFromFloat(std.math.clamp(s * 255, 0, 255)),
        @intFromFloat(std.math.clamp(maxv * 255, 0, 255)),
    };
}

fn morphOpenClose(mask: []u8, width: usize, height: usize) void {
    const tmp = std.heap.page_allocator.alloc(u8, mask.len) catch return;
    defer std.heap.page_allocator.free(tmp);
    boxMorph(mask, tmp, width, height, false);
    boxMorph(tmp, mask, width, height, true);
    boxMorph(mask, tmp, width, height, true);
    boxMorph(tmp, mask, width, height, false);
}

fn boxMorph(src: []const u8, dst: []u8, width: usize, height: usize, dilate: bool) void {
    var y: usize = 0;
    while (y < height) : (y += 1) {
        var x: usize = 0;
        while (x < width) : (x += 1) {
            var hit = if (dilate) false else true;
            var dy: isize = -1;
            while (dy <= 1) : (dy += 1) {
                var dx: isize = -1;
                while (dx <= 1) : (dx += 1) {
                    const py = @as(isize, @intCast(y)) + dy;
                    const px = @as(isize, @intCast(x)) + dx;
                    if (py < 0 or px < 0 or py >= @as(isize, @intCast(height)) or px >= @as(isize, @intCast(width))) {
                        if (!dilate) hit = false;
                        continue;
                    }
                    const on = src[@as(usize, @intCast(py)) * width + @as(usize, @intCast(px))] != 0;
                    if (dilate and on) hit = true;
                    if (!dilate and !on) hit = false;
                }
            }
            dst[y * width + x] = if (hit) 255 else 0;
        }
    }
}

test "validate bounds" {
    _ = try validateBounds(.{ .h_min = 0, .h_max = 10, .s_min = 100, .s_max = 255, .v_min = 100, .v_max = 255 });
    try std.testing.expectError(error.InvalidHueRange, validateBounds(.{
        .h_min = 20,
        .h_max = 10,
        .s_min = 0,
        .s_max = 255,
        .v_min = 0,
        .v_max = 255,
    }));
}

test "red hsv convention" {
    const hsv = bgrToHsv(.{ 0, 0, 255 });
    try std.testing.expect(hsv[0] <= 10);
    try std.testing.expect(hsv[1] >= 100);
    try std.testing.expect(hsv[2] >= 100);
}

test "red blob scores and tracks" {
    var buf: [320 * 240 * 3]u8 = undefined;
    const image: Image = .{ .width = 320, .height = 240, .bgr = &buf };
    @memset(&buf, 0);
    fillRect(&buf, 320, 240, 120, 80, 200, 160, 0, 0, 255);
    const bounds: Bounds = .{ .h_min = 0, .h_max = 10, .s_min = 120, .s_max = 255, .v_min = 120, .v_max = 255 };
    var raw_mask: [320 * 240]u8 = undefined;
    fillInRange(image, bounds, &raw_mask);
    try std.testing.expect(maskOccupancy(&raw_mask) > 0.01);
    const scored = try scoreMask(image, bounds);
    try std.testing.expect(scored.occupancy > 0.01);
    try std.testing.expect(scored.compactness > 0.3);
    try std.testing.expect(combinedScore(scored.occupancy, scored.compactness) > 0.1);
    const result = try track(image, bounds);
    try std.testing.expect(result != null);
    try std.testing.expect(result.?.confidence > 0.1);
    try std.testing.expect(@abs(result.?.centroid[0] - 0.5) < 0.2);
}

test "pick best candidate" {
    var buf: [320 * 240 * 3]u8 = undefined;
    const image: Image = .{ .width = 320, .height = 240, .bgr = &buf };
    @memset(&buf, 0);
    fillRect(&buf, 320, 240, 40, 100, 90, 150, 0, 255, 0);
    fillRect(&buf, 320, 240, 200, 90, 280, 170, 0, 0, 255);
    const candidates = [_]Candidate{
        .{ .name = "green", .bounds = .{ .h_min = 35, .h_max = 85, .s_min = 80, .s_max = 255, .v_min = 80, .v_max = 255 } },
        .{ .name = "red", .bounds = .{ .h_min = 0, .h_max = 10, .s_min = 120, .s_max = 255, .v_min = 120, .v_max = 255 } },
    };
    const best = pickBestCandidate(image, &candidates);
    try std.testing.expect(best != null);
    try std.testing.expectEqual(@as(usize, 1), best.?.index);
}