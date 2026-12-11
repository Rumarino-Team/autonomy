//! Stereo visual-inertial odometry shell: IMU propagation plus barometric Z.
//! Replace the placeholder translation track with feature tracks or Basalt.
const std = @import("std");
const math = @import("../math.zig");
const Auv = @import("../Auv.zig");
const Camera = @import("../Camera.zig");
const Coordinates = @import("Coordinates.zig");

pub const State = struct {
    initialized: bool = false,
    last_timestamp_ns: u64 = 0,
    position: math.Vector3f = @splat(0),
    velocity: math.Vector3f = @splat(0),
    orientation: math.Quaternionf = .{ 0, 0, 0, 1 },
    gyro_bias: math.Vector3f = @splat(0),

    pub fn reset(self: *State) void {
        self.* = .{};
        self.orientation = .{ 0, 0, 0, 1 };
    }

    pub fn update(self: *State, sample: *const Camera.Sample, pose: *math.Pose, position_ok: *Auv.AxisOk, attitude_ok: *Auv.AxisOk) void {
        if (!self.initialized) {
            self.initialized = true;
            self.last_timestamp_ns = sample.timestamp;
            self.orientation = Coordinates.imuQuatToAutonomy(sample.imu_quat);
            pose.pos = .{ 0, 0, if (sample.pressure_depth_ok) sample.pressure_depth else 0 };
            pose.quat = self.orientation;
            position_ok.* = .{ .x = false, .y = false, .z = sample.pressure_depth_ok };
            attitude_ok.* = .{ .x = true, .y = true, .z = true };
            return;
        }

        const dt_ns = sample.timestamp -% self.last_timestamp_ns;
        self.last_timestamp_ns = sample.timestamp;
        const dt: f64 = @max(@as(f64, @floatFromInt(dt_ns)) * 1e-9, 1e-6);

        const gyro = sample.gyro;
        const omega: math.Vector3f = .{
            gyro[0] - self.gyro_bias[0],
            gyro[1] - self.gyro_bias[1],
            gyro[2] - self.gyro_bias[2],
        };
        const angle = math.length3f(omega) * dt;
        if (angle > 1e-8) {
            const half = angle * 0.5;
            const s = std.math.sin(half);
            const c = std.math.cos(half);
            const axis = omega / @as(math.Vector3f, @splat(angle));
            const delta: math.Quaternionf = .{ axis[0] * s, axis[1] * s, axis[2] * s, c };
            self.orientation = math.normalize4f(math.quaternionMul(self.orientation, delta));
        }

        const accel_world = math.quaternionRotate(self.orientation, sample.accel);
        const gravity: math.Vector3f = .{ 0, 0, 9.81 };
        const linear_accel = accel_world + @as(math.Vector3f, @splat(-1)) * gravity;
        self.velocity += linear_accel * @as(math.Vector3f, @splat(dt));
        self.position += self.velocity * @as(math.Vector3f, @splat(dt));

        pose.quat = self.orientation;
        pose.pos = self.position;
        if (sample.pressure_depth_ok) pose.pos[2] = sample.pressure_depth;

        position_ok.* = .{
            .x = false,
            .y = false,
            .z = sample.pressure_depth_ok,
        };
        attitude_ok.* = .{ .x = true, .y = true, .z = true };
    }
};