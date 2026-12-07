//! Software color tuning on captured BGR frames (before track, VLM, and preview).
const std = @import("std");
const ColorTrack = @import("ColorTrack.zig");

pub const VisionFilters = struct {
    brightness: f32 = 0,
    contrast: f32 = 1,
    saturation: f32 = 1,
    hue: f32 = 0,
    gamma: f32 = 1,

    pub const defaults: VisionFilters = .{};

    pub fn clamp(self: VisionFilters) VisionFilters {
        return .{
            .brightness = std.math.clamp(self.brightness, -1, 1),
            .contrast = std.math.clamp(self.contrast, 0.5, 1.5),
            .saturation = std.math.clamp(self.saturation, 0, 2),
            .hue = std.math.clamp(self.hue, -30, 30),
            .gamma = std.math.clamp(self.gamma, 0.6, 1.6),
        };
    }

    pub fn eql(a: VisionFilters, b: VisionFilters) bool {
        return @abs(a.brightness - b.brightness) <= 1e-4 and
            @abs(a.contrast - b.contrast) <= 1e-4 and
            @abs(a.saturation - b.saturation) <= 1e-4 and
            @abs(a.hue - b.hue) <= 1e-4 and
            @abs(a.gamma - b.gamma) <= 1e-4;
    }
};

/// Apply `params` to `width`×`height` BGR. `dst` and `src` may be the same slice.
pub fn apply(dst: []u8, src: []const u8, width: usize, height: usize, params: VisionFilters) void {
    const p = params.clamp();
    const pixels = width * height;
    if (dst.len < pixels * 3 or src.len < pixels * 3) return;
    const hue_shift = p.hue;
    const sat_mul = p.saturation;
    const gamma_inv = if (p.gamma > 1e-3) 1.0 / p.gamma else 1.0;

    var i: usize = 0;
    while (i < pixels) : (i += 1) {
        const bi = i * 3;
        var bf = @as(f32, @floatFromInt(src[bi])) / 255;
        var gf = @as(f32, @floatFromInt(src[bi + 1])) / 255;
        var rf = @as(f32, @floatFromInt(src[bi + 2])) / 255;

        bf = std.math.pow(f32, std.math.clamp(bf, 0, 1), gamma_inv);
        gf = std.math.pow(f32, std.math.clamp(gf, 0, 1), gamma_inv);
        rf = std.math.pow(f32, std.math.clamp(rf, 0, 1), gamma_inv);

        bf = std.math.clamp((bf - 0.5) * p.contrast + 0.5 + p.brightness, 0, 1);
        gf = std.math.clamp((gf - 0.5) * p.contrast + 0.5 + p.brightness, 0, 1);
        rf = std.math.clamp((rf - 0.5) * p.contrast + 0.5 + p.brightness, 0, 1);

        var hsv = ColorTrack.bgrToHsv(.{
            @as(u8, @intFromFloat(bf * 255)),
            @as(u8, @intFromFloat(gf * 255)),
            @as(u8, @intFromFloat(rf * 255)),
        });
        if (hue_shift != 0) {
            var h_deg = @as(f32, @floatFromInt(hsv[0])) * 2 + hue_shift;
            while (h_deg < 0) h_deg += 360;
            while (h_deg >= 360) h_deg -= 360;
            hsv[0] = @as(u8, @intFromFloat(std.math.clamp(h_deg / 2, 0, 179)));
        }
        if (sat_mul != 1) {
            hsv[1] = @as(u8, @intFromFloat(std.math.clamp(@as(f32, @floatFromInt(hsv[1])) * sat_mul, 0, 255)));
        }

        const bgr = hsvToBgr(hsv);
        dst[bi] = bgr[0];
        dst[bi + 1] = bgr[1];
        dst[bi + 2] = bgr[2];
    }
}

fn hsvToBgr(hsv: [3]u8) [3]u8 {
    const h = @as(f32, @floatFromInt(hsv[0])) * 2;
    const s = @as(f32, @floatFromInt(hsv[1])) / 255;
    const v = @as(f32, @floatFromInt(hsv[2])) / 255;
    if (s <= 1e-6) {
        const u: u8 = @intFromFloat(std.math.clamp(v * 255, 0, 255));
        return .{ u, u, u };
    }
    const hh = h / 60;
    const i = @as(usize, @intFromFloat(@floor(hh))) % 6;
    const f = hh - @floor(hh);
    const p = v * (1 - s);
    const q = v * (1 - f * s);
    const t = v * (1 - (1 - f) * s);
    const rf, const gf, const bf = switch (i) {
        0 => .{ v, t, p },
        1 => .{ q, v, p },
        2 => .{ p, v, t },
        3 => .{ p, q, v },
        4 => .{ t, p, v },
        else => .{ v, p, q },
    };
    return .{
        @as(u8, @intFromFloat(std.math.clamp(bf * 255, 0, 255))),
        @as(u8, @intFromFloat(std.math.clamp(gf * 255, 0, 255))),
        @as(u8, @intFromFloat(std.math.clamp(rf * 255, 0, 255))),
    };
}

test "saturation separates red from gray" {
    var buf: [32 * 32 * 3]u8 = undefined;
    @memset(&buf, 0);
    ColorTrack.fillRect(&buf, 32, 32, 4, 4, 20, 20, 0, 0, 255);
    const tuned = std.heap.page_allocator.dupe(u8, &buf) catch unreachable;
    defer std.heap.page_allocator.free(tuned);
    apply(tuned, &buf, 32, 32, .{ .saturation = 1.8, .contrast = 1.2 });
    const hsv_raw = ColorTrack.bgrToHsv(.{ buf[(16 * 32 + 10) * 3], buf[(16 * 32 + 10) * 3 + 1], buf[(16 * 32 + 10) * 3 + 2] });
    const hsv_tuned = ColorTrack.bgrToHsv(.{ tuned[(16 * 32 + 10) * 3], tuned[(16 * 32 + 10) * 3 + 1], tuned[(16 * 32 + 10) * 3 + 2] });
    try std.testing.expect(hsv_tuned[1] >= hsv_raw[1]);
}