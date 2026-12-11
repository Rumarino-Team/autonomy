//! Stand-in when the binary is built without `-Dzed-camera`.
const Sample = @import("Sample.zig");

pub const ZedV4l2 = struct {
    pub fn open(_: []const u8) !ZedV4l2 {
        return error.ZedCameraNotBuilt;
    }

    pub fn deinit(_: *ZedV4l2) void {}

    pub fn capture(_: *ZedV4l2, _: *Sample.Sample) !void {
        return error.ZedCameraNotBuilt;
    }
};