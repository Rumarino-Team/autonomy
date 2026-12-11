//! Object detection from rectified left RGB8. Links tinygrad-exported C when built with `-Dnn`.
const std = @import("std");
const Auv = @import("../Auv.zig");
const ObjectMap = @import("../vision/ObjectMap.zig");

const nn_enabled = @import("build_options").nn;
const Compiled = if (nn_enabled) @import("Compiled.zig") else void;

pub const State = struct {
    enabled: bool,
    width: u32 = 640,
    height: u32 = 640,

    pub fn init() State {
        return .{ .enabled = nn_enabled };
    }

    pub fn detect(
        self: *const State,
        left_rgb: []const u8,
        image_width: u32,
        image_height: u32,
        fx: f32,
        baseline_m: f32,
        out: *[32]ObjectMap.Detection,
    ) usize {
        if (!self.enabled or left_rgb.len == 0) return 0;
        if (!nn_enabled) return 0;
        return Compiled.runYolo(left_rgb, image_width, image_height, fx, baseline_m, out);
    }
};