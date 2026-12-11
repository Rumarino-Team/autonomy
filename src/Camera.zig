//! Raw stereo capture and IMU samples. No detection or pose estimation.
const std = @import("std");
const Auv = @import("Auv.zig");

const simulator_enabled = @import("build_options").simulator;
const SimSession = if (simulator_enabled) @import("simulator/Session.zig") else void;

const zed_enabled = @import("build_options").zed_camera;
const ZedV4l2 = if (zed_enabled) @import("camera/ZedV4l2.zig").ZedV4l2 else @import("camera/ZedStub.zig").ZedV4l2;

const sample_mod = @import("camera/Sample.zig");
pub const max_rgb_bytes = sample_mod.max_rgb_bytes;
pub const Sample = sample_mod.Sample;
pub const GroundTruth = sample_mod.GroundTruth;

pub const Device = struct {
    backend: Backend = .none,
    simulator: if (simulator_enabled) ?*SimSession else ?*u8 = null,
    zed: ?*ZedV4l2 = null,

    pub const Backend = enum {
        none,
        simulator,
        zed_v4l2,
    };

    pub fn initZed(allocator: std.mem.Allocator, device_path: []const u8) !Device {
        if (!zed_enabled) return error.ZedCameraNotBuilt;
        const cam = try allocator.create(ZedV4l2);
        cam.* = try ZedV4l2.open(device_path);
        return .{ .backend = .zed_v4l2, .zed = cam };
    }

    pub fn deinit(self: *Device, allocator: std.mem.Allocator) void {
        if (self.zed) |cam| {
            cam.deinit();
            allocator.destroy(cam);
        }
        self.* = .{};
    }

    pub fn getFrame(self: *Device, io: std.Io, sample: *Sample) !void {
        sample.* = .{};
        switch (self.backend) {
            .none => return error.CameraNotConfigured,
            .simulator => {
                if (!simulator_enabled) return error.CameraNotConfigured;
                const session = self.simulator orelse return error.CameraNotConfigured;
                try session.fillCameraSample(sample);
                _ = io;
            },
            .zed_v4l2 => {
                if (!zed_enabled) return error.CameraNotConfigured;
                const cam = self.zed orelse return error.CameraNotConfigured;
                try cam.capture(sample);
            },
        }
    }
};