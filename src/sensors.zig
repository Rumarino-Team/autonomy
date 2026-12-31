//! Shared sensor layouts used by VIO, perception, and every platform IO layer.
const math = @import("math.zig");
const context = @import("Context.zig");

pub const imu_hz: usize = 400;
pub const imu_samples_per_tick = (imu_hz + context.mission_hz - 1) / context.mission_hz;
pub const imu_buffer_ticks: usize = 3;
pub const imu_buffer_capacity = imu_samples_per_tick * imu_buffer_ticks;

pub const ImuSample = struct {
    /// Body frame, m/s^2, gravity included.
    linear_acceleration: context.Vector3,
    /// Body frame, rad/s.
    angular_velocity: context.Vector3,
    /// Only present if the IMU fuses orientation onboard.
    orientation: ?context.Vector4,
    magnetic_field: ?context.Vector3,
    temperature_c: f32,
    timestamp_ns: u64,
};
pub const ImuNoise = struct {
    accel_noise_density: f64,
    accel_random_walk: f64,
    gyro_noise_density: f64,
    gyro_random_walk: f64,
};

pub const ImuBuffer = struct {
    items: [imu_buffer_capacity]ImuSample = undefined,
    len: usize = 0,

    pub fn append(self: *ImuBuffer, sample: ImuSample) !void {
        if (self.len == self.items.len)
            return error.ImuBuferFull;
        self.items[self.len] = sample;
        self.len += 1;
    }
    pub fn measurements(self: *const ImuBuffer) []const ImuSample {
        return self.items[0..self.len];
    }
    pub fn reset(self: *ImuBuffer) void {
        self.len = 0;
    }
};

pub const PixelFormat = enum(u8) { rgb8, bgr8, rgba8, mono8, yuyv, ba10 };
pub const DepthEncoding = enum(u8) { u16_mm, f32_m };
pub const DistortionModel = enum(u8) { none, plumb_bob, equidistant }; // radtan / fisheye
pub const CameraIntrinsics = struct {
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    distortion_model: DistortionModel,
    /// k1 k2 p1 p2 k3 for plumb_bob; k1..k4 for equidistant.
    distortion: [5]f64,
};
/// Sensor frame expressed in the body frame.
pub const Extrinsics = struct {
    translation: context.Vector3,
    rotation: context.Vector4,
};
pub const ImageFrame = struct {
    data: []const u8,
    width: u32,
    height: u32,
    /// Bytes per row; can be larger than width * bytes_per_pixel when rows are padded.
    stride: u32,
    format: PixelFormat,
    timestamp_ns: u64,
    sequence: u32,
};
pub const DepthFrame = struct {
    data: []const u8,
    width: u32,
    height: u32,
    stride: u32,
    encoding: DepthEncoding,
    /// Multiply the raw value by this to get meters (0.001 for u16_mm).
    depth_scale: f32,
    min_range_m: f32,
    max_range_m: f32,
    timestamp_ns: u64,
    sequence: u32,
};

/// Simulator ground truth carried with a sensor sample.
pub const GroundTruth = struct {
    active: bool = false,
    camera_pose: math.Pose = .{ .pos = @splat(0), .quat = .{ 0, 0, 0, 1 } },
    position_ok: context.AxisOk = @splat(false),
    attitude_ok: context.AxisOk = @splat(false),
    objects_len: u8 = 0,
    objects: [context.max_objects]context.Object = undefined,
};

pub const empty_image: ImageFrame = .{
    .data = &.{},
    .width = 0,
    .height = 0,
    .stride = 0,
    .format = .yuyv,
    .timestamp_ns = 0,
    .sequence = 0,
};

pub const empty_imu: ImuSample = .{
    .linear_acceleration = @splat(0),
    .angular_velocity = @splat(0),
    .orientation = null,
    .magnetic_field = null,
    .temperature_c = 0,
    .timestamp_ns = 0,
};

pub const max_rgb_bytes: usize = 1920 * 1200 * 3;

/// Shared stereo sample layout for capture backends and ComputerVision.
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

pub fn consumeImu(sensor: anytype) void {
    const samples = sensor.imu_buffer.measurements();

    sensor.imu_ok = samples.len != 0;

    if (!sensor.imu_ok) return;

    sensor.imu = samples[samples.len - 1];
}
