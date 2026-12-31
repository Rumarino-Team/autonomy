//! Simulated sensor context. Shared sample layouts live in `src/sensors.zig`.
const context = @import("../Context.zig");
const shared = @import("../sensors.zig");
const abi = @import("Abi.zig");
const runtime = abi.runtime;

pub const ImuSample = shared.ImuSample;
pub const ImuBuffer = shared.ImuBuffer;
pub const ImageFrame = shared.ImageFrame;
pub const GroundTruth = shared.GroundTruth;
pub const consumeImu = shared.consumeImu;

pub const SensorSimulatedData = struct {
    timestamp_ns: u64 = 0,
    tick_duration: f64 = 0,
    image_width: u32 = 0,
    image_height: u32 = 0,
    accel: context.Vector3 = @splat(0),
    gyro: context.Vector3 = @splat(0),
    imu_quat: context.Vector4 = .{ 0, 0, 0, 1 },
    linear_velocity: context.Vector3 = @splat(0),
    pressure_depth: f64 = 0,
    pressure_depth_ok: bool = false,
    ground_truth: GroundTruth = .{},
    /// Last generated robot-sensor readings. Camera object slices point into `detections`.
    samples: []runtime.SensorSample = &.{},
    detections: []runtime.Detection = &.{},
};

pub const SimulatedSensorContext = struct {
    data: SensorSimulatedData = .{},
    imu_buffer: ImuBuffer = .{},
    rgb: ImageFrame = shared.empty_image,
    imu: ImuSample = shared.empty_imu,
    imu_ok: bool = false,
};
