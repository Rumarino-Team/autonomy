//! Shared sensor layouts used by VIO, perception, Linux drivers, and simulated drivers.
const std = @import("std");
const math = @import("../math.zig");
const context = @import("../Context.zig");
const abi = @import("../simulator/Abi.zig");
const runtime = abi.runtime;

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

pub const CapturedFrame = struct {
    index: u32,
    image: ImageFrame,
};

pub const V4l2Data = struct {
    fd: c_int = -1,
    /// Full side-by-side width; the left eye is the first `width / 2` pixels of each row.
    width: u32 = 0,
    height: u32 = 0,
    /// Bytes per row. Can exceed `width * 2` because the driver may pad rows for alignment.
    stride: u32 = 0,
    /// Driver buffers mapped into this process; reading them needs no copy out of the kernel.
    buffers: [4][]align(std.heap.page_size_min) u8 = undefined,
    buffer_len: u32 = 0,
    /// Whether VIDIOC_STREAMON succeeded, so shutdown knows to call VIDIOC_STREAMOFF.
    streaming: bool = false,
    /// Buffer that `SensorContext.rgb` points into. The driver can't reuse it until it is queued again.
    held_index: ?u32 = null,
    pending: ?CapturedFrame = null,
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

pub const SensorSimulatedData = struct {
    timestamp_ns: u64 = 0,
    image_width: u32 = 0,
    image_height: u32 = 0,
    accel: context.Vector3 = @splat(0),
    gyro: context.Vector3 = @splat(0),
    imu_quat: context.Vector4 = .{ 0, 0, 0, 1 },
    pressure_depth: f64 = 0,
    pressure_depth_ok: bool = false,
    ground_truth: GroundTruth = .{},
    /// Last generated robot-sensor readings. Camera object slices point into `detections`.
    samples: []runtime.SensorSample = &.{},
    detections: []runtime.Detection = &.{},
};

pub const PlatformData = union(enum) {
    Linux: V4l2Data,
    Simulation: SensorSimulatedData,
};

pub const SensorContext = struct {
    platform_data: PlatformData,
    imu_buffer: ImuBuffer = .{},
    /// Latest RGB view; on Linux this may alias a mapped V4L2 buffer (see V4l2Data.held_index).
    rgb: ImageFrame = .{
        .data = &.{},
        .width = 0,
        .height = 0,
        .stride = 0,
        .format = .yuyv,
        .timestamp_ns = 0,
        .sequence = 0,
    },
    /// Latest IMU sample. Simulation fills this each tick; Linux stays `imu_ok = false` until a driver exists.
    imu: ImuSample = .{
        .linear_acceleration = @splat(0),
        .angular_velocity = @splat(0),
        .orientation = null,
        .magnetic_field = null,
        .temperature_c = 0,
        .timestamp_ns = 0,
    },
    imu_ok: bool = false,
    /// Linux ZED MCU hidraw fd. `-1` when the HID IMU is closed.
    imu_hid_fd: c_int = -1,
    /// Linux ZED X Nano right eye. `null` on ZED 2i and simulation.
    right: ?V4l2Data = null,
    /// Latest right-eye view; on Nano this aliases a mapped V4L2 buffer.
    rgb_right: ImageFrame = .{
        .data = &.{},
        .width = 0,
        .height = 0,
        .stride = 0,
        .format = .ba10,
        .timestamp_ns = 0,
        .sequence = 0,
    },
    /// Linux ZED X SPSC IMU fd. `-1` when the SPSC device is closed.
    imu_spsc_fd: c_int = -1,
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

pub fn consumeImu(state: *context.State) void {
    const sensor = &state.sensor;
    const samples = sensor.imu_buffer.measurements();

    sensor.imu_ok = samples.len != 0;

    if (!sensor.imu_ok) return;

    sensor.imu = samples[samples.len - 1];
}
