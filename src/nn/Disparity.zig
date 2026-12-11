//! Stereo disparity from rectified RGB pairs. Links tinygrad-exported C when built with `-Dnn`.
const nn_enabled = @import("build_options").nn;
const Compiled = if (nn_enabled) @import("Compiled.zig") else void;

pub const State = struct {
    enabled: bool,

    pub fn init() State {
        return .{ .enabled = nn_enabled };
    }

    pub fn infer(self: *const State, left: []const u8, right: []const u8, width: u32, height: u32, disparity: []f32) bool {
        if (!self.enabled or left.len == 0 or right.len == 0) return false;
        if (!nn_enabled) return false;
        return Compiled.runStereo(left, right, width, height, disparity);
    }
};