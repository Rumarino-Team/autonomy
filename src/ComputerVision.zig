//! Fuses [Camera](Camera.zig) samples into [Auv.Frame](Auv.zig) perception output.
const std = @import("std");
const Auv = @import("Auv.zig");
const Camera = @import("Camera.zig");
const Vio = @import("vision/Vio.zig");
const ObjectMap = @import("vision/ObjectMap.zig");
const Detector = @import("nn/Detector.zig");
const Disparity = @import("nn/Disparity.zig");

pub const State = struct {
    vio: Vio.State = .{},
    object_map: ObjectMap.State,
    detector: Detector.State,
    disparity: Disparity.State,
  /// Factory focal length in pixels and stereo baseline in meters (ZED 2i default).
    fx: f32 = 700,
    baseline_m: f32 = 0.12,
    scratch_detections: [32]ObjectMap.Detection = undefined,
    scratch_disparity: []f32,
    allocator: std.mem.Allocator,

    pub fn init(allocator: std.mem.Allocator) !State {
        const disparity_len = 1920 * 1200;
        return .{
            .object_map = ObjectMap.State.init(allocator),
            .detector = Detector.State.init(),
            .disparity = Disparity.State.init(),
            .scratch_disparity = try allocator.alloc(f32, disparity_len),
            .allocator = allocator,
        };
    }

    pub fn deinit(self: *State) void {
        self.allocator.free(self.scratch_disparity);
        self.object_map.deinit();
    }

    pub fn reset(self: *State) void {
        self.vio.reset();
        self.object_map.reset();
    }

    pub fn update(self: *State, sample: *const Camera.Sample, out: *Auv.Frame) !void {
        out.* = .{};
        out.timestamp = sample.timestamp;
        out.image_width = sample.image_width;
        out.image_height = sample.image_height;
        out.accel = sample.accel;
        out.gyro = sample.gyro;
        out.imu_quat = sample.imu_quat;
        out.pressure_depth = sample.pressure_depth;
        out.pressure_depth_ok = sample.pressure_depth_ok;

        if (sample.ground_truth.active) {
            out.camera_pose = sample.ground_truth.camera_pose;
            out.position_ok = sample.ground_truth.position_ok;
            out.attitude_ok = sample.ground_truth.attitude_ok;
            const n3d = @min(@as(usize, sample.ground_truth.objects_len), out.objects.len);
            @memcpy(out.objects[0..n3d], sample.ground_truth.objects[0..n3d]);
            out.objects_len = @intCast(n3d);
            const n2d = @min(@as(usize, sample.ground_truth.objects2d_len), out.objects2d.len);
            @memcpy(out.objects2d[0..n2d], sample.ground_truth.objects2d[0..n2d]);
            out.objects2d_len = @intCast(n2d);
            return;
        }

        self.vio.update(sample, &out.camera_pose, &out.position_ok, &out.attitude_ok);

        const half_len = sample.image_bytes_len / 2;
        const left = sample.image_bytes[0..half_len];
        const right = if (half_len < sample.image_bytes_len) sample.image_bytes[half_len..sample.image_bytes_len] else &.{};

        const w = sample.image_width;
        const h = sample.image_height;
        if (w > 0 and h > 0 and self.disparity.enabled) {
            const px_count = @as(usize, w) * @as(usize, h);
            if (px_count <= self.scratch_disparity.len) {
                const disp = self.scratch_disparity[0..px_count];
                _ = self.disparity.infer(left, right, w, h, disp);
            }
        }

        const det_count = self.detector.detect(left, w, h, self.fx, self.baseline_m, &self.scratch_detections);
        if (det_count > 0) {
            try self.object_map.ingest(self.scratch_detections[0..det_count]);
        }
        self.object_map.fillFrame(out);
    }
};