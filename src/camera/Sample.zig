//! Shared stereo sample layout for capture backends and ComputerVision.
const math = @import("../math.zig");
const Auv = @import("../Auv.zig");

pub const max_rgb_bytes: usize = 1920 * 1200 * 3;

pub const Sample = struct {
    timestamp: u64 = 0,
    image_width: u32 = 0,
    image_height: u32 = 0,
    accel: math.Vector3f = @splat(0),
    gyro: math.Vector3f = @splat(0),
    imu_quat: math.Quaternionf = .{ 0, 0, 0, 1 },
    pressure_depth: f64 = 0,
    pressure_depth_ok: bool = false,
    image_bytes: [max_rgb_bytes * 2]u8 = undefined,
    image_bytes_len: usize = 0,
    ground_truth: GroundTruth = .{},
};

pub const GroundTruth = struct {
    active: bool = false,
    camera_pose: math.Pose = .{ .pos = @splat(0), .quat = .{ 0, 0, 0, 1 } },
    position_ok: Auv.AxisOk = .{ .x = false, .y = false, .z = false },
    attitude_ok: Auv.AxisOk = .{ .x = false, .y = false, .z = false },
    objects_len: u8 = 0,
    objects: [Auv.Frame.max_objects]Auv.Object = undefined,
    objects2d_len: u8 = 0,
    objects2d: [Auv.Frame.max_objects]Auv.Object2d = undefined,
};