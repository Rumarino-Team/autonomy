//! Forward-only Ackermann waypoint tracking for the MentorPi.
const std = @import("std");
const Io = std.Io;
const MissionConfig = @import("../MissionConfig.zig");
const MissionIO = @import("../MissionIO.zig");
const reflection = @import("../ReflectionWriter.zig");
const Serial = @import("Serial.zig");
pub const MobileFrame = @import("MobileFrame.zig");

const MobileRobot = @This();
const max_sample_age_ns = 250 * std.time.ns_per_ms;
const arrival_radius_m = 0.10;
const slowdown_radius_m = 0.30;

pub const Waypoint = struct {
    x_m: f64,
    y_m: f64,
};

pub const Motor = MissionConfig.RoverMotor;
pub const Steering = MissionConfig.RoverSteering;
pub const Config = MissionConfig.RoverChassis;

pub const DriveCommand = struct {
    speed_mps: f64,
    /// Effective front-wheel angle. Positive steers left.
    steering_rad: f64,
    steering_pulse_us: u16,
    motor_speeds: [2]Serial.MotorSpeed,
};

pub const StopReason = enum {
    idle,
    reached,
    canceled,
    invalid_waypoint,
    pose_unavailable,
    clearance_unavailable,
    blocked,
    unreachable_waypoint,
    serial_fault,
};

pub const Result = union(enum) {
    tracking: DriveCommand,
    stopped: StopReason,
};

config: Config,
waypoint: ?Waypoint = null,
stop_reason: StopReason = .idle,
heading_integral: f64 = 0,
heading_prev_error: f64 = 0,
heading_pid_ns: ?u64 = null,

pub fn init(config: Config) error{InvalidConfiguration}!MobileRobot {
    if (!config.valid()) return error.InvalidConfiguration;
    return .{ .config = config };
}

/// Replace the current waypoint. The mission caller advances its queue on arrival.
pub fn setWaypoint(self: *MobileRobot, waypoint: Waypoint) error{InvalidWaypoint}!void {
    if (!std.math.isFinite(waypoint.x_m) or !std.math.isFinite(waypoint.y_m)) {
        _ = self.stop(.invalid_waypoint);
        return error.InvalidWaypoint;
    }
    self.waypoint = waypoint;
    self.resetHeadingPid();
}

/// Clear the active goal. The next serial tick sends the zero-speed command.
pub fn cancelWaypoint(self: *MobileRobot) void {
    _ = self.stop(.canceled);
}

/// Advance waypoint control using injected observations. Performs no serial I/O.
pub fn update(self: *MobileRobot, frame: MobileFrame, now_ns: u64) Result {
    const waypoint = self.waypoint orelse return .{ .stopped = self.stop_reason };
    const pose = frame.pose orelse return self.stop(.pose_unavailable);
    if (!fresh(pose.sampled_at_ns, now_ns) or !std.math.isFinite(pose.x_m) or
        !std.math.isFinite(pose.y_m) or !std.math.isFinite(pose.yaw_rad))
        return self.stop(.pose_unavailable);

    const dx = waypoint.x_m - pose.x_m;
    const dy = waypoint.y_m - pose.y_m;
    const distance_m = std.math.hypot(dx, dy);
    if (!std.math.isFinite(distance_m)) return self.stop(.unreachable_waypoint);
    if (distance_m <= arrival_radius_m) return self.stop(.reached);

    const clearance = frame.clearance orelse return self.stop(.clearance_unavailable);
    if (!fresh(clearance.sampled_at_ns, now_ns)) return self.stop(.clearance_unavailable);
    if (!clearance.clear) return self.stop(.blocked);

    const cos_yaw = @cos(pose.yaw_rad);
    const sin_yaw = @sin(pose.yaw_rad);
    // Rotate the unit vector to the target into the rear-axle frame.
    const unit_x = dx / distance_m;
    const unit_y = dy / distance_m;
    const forward = unit_x * cos_yaw + unit_y * sin_yaw;
    const left = -unit_x * sin_yaw + unit_y * cos_yaw;
    if (forward <= 0) return self.stop(.unreachable_waypoint);

    const curvature = 2 * left / distance_m;
    var steering_rad = std.math.atan(self.config.wheelbase_m * curvature);
    steering_rad += self.headingTrim(std.math.atan2(left, forward), now_ns);
    if (!std.math.isFinite(steering_rad)) return self.stop(.unreachable_waypoint);
    const limit = if (steering_rad >= 0) self.config.steering.left else self.config.steering.right;
    if (@abs(steering_rad) > limit.angle_rad) return self.stop(.unreachable_waypoint);

    // These wheel speeds share one scale factor so limiting speed preserves the arc.
    const turn_ratio = curvature * (self.config.rear_track_m / 2);
    if (@abs(turn_ratio) > 1) return self.stop(.unreachable_waypoint);
    const circumference_m = self.config.wheel_diameter_m * std.math.pi;
    const left_rps_per_mps = (1 - turn_ratio) / circumference_m;
    const right_rps_per_mps = (1 + turn_ratio) / circumference_m;
    if (!std.math.isFinite(left_rps_per_mps) or !std.math.isFinite(right_rps_per_mps)) return self.stop(.unreachable_waypoint);

    const requested_speed = self.config.max_speed_mps * @min(1, distance_m / slowdown_radius_m);
    const speed_mps = @min(
        requested_speed,
        @as(f64, self.config.left_motor.max_rps) / left_rps_per_mps,
        @as(f64, self.config.right_motor.max_rps) / right_rps_per_mps,
    );
    const center_us: f64 = @floatFromInt(self.config.steering.center_us);
    const limit_us: f64 = @floatFromInt(limit.pulse_us);
    const pulse_us = center_us + (limit_us - center_us) * (@abs(steering_rad) / limit.angle_rad);
    return .{ .tracking = .{
        .speed_mps = speed_mps,
        .steering_rad = steering_rad,
        .steering_pulse_us = @intFromFloat(@round(pulse_us)),
        .motor_speeds = .{
            motorSpeed(self.config.left_motor, speed_mps * left_rps_per_mps),
            motorSpeed(self.config.right_motor, speed_mps * right_rps_per_mps),
        },
    } };
}

/// Update control and write this tick's result to a Serial.Port or compatible endpoint.
pub fn tickSerial(self: *MobileRobot, frame: MobileFrame, now_ns: u64, port: anytype) !Result {
    const result = self.update(frame, now_ns);
    errdefer {
        _ = self.stop(.serial_fault);
        port.stopMotors() catch {};
    }
    switch (result) {
        .tracking => |command| {
            const steering = self.config.steering;
            try port.setSteering(steering.servo_id, command.steering_pulse_us, steering.transition_ms);
            try port.setMotorSpeeds(&command.motor_speeds);
        },
        .stopped => try port.stopMotors(),
    }
    return result;
}

fn stop(self: *MobileRobot, reason: StopReason) Result {
    self.waypoint = null;
    self.stop_reason = reason;
    self.resetHeadingPid();
    return .{ .stopped = reason };
}

fn resetHeadingPid(self: *MobileRobot) void {
    self.heading_integral = 0;
    self.heading_prev_error = 0;
    self.heading_pid_ns = null;
}

/// Add `kp * error + ki * integral + kd * derivative` to the geometric steering angle.
/// Zero gains leave the angle unchanged and do not advance the integrator.
fn headingTrim(self: *MobileRobot, heading_error: f64, now_ns: u64) f64 {
    const pid = self.config.heading_pid;
    if (pid.kp == 0 and pid.ki == 0 and pid.kd == 0) return 0;
    var derivative: f64 = 0;
    if (self.heading_pid_ns) |previous| if (now_ns > previous) {
        const dt = @as(f64, @floatFromInt(now_ns - previous)) * 1e-9;
        self.heading_integral += heading_error * dt;
        derivative = (heading_error - self.heading_prev_error) / dt;
    };
    self.heading_prev_error = heading_error;
    self.heading_pid_ns = now_ns;
    const trim = pid.kp * heading_error + pid.ki * self.heading_integral + pid.kd * derivative;
    return if (std.math.isFinite(trim)) trim else 0;
}

fn fresh(sampled_at_ns: u64, now_ns: u64) bool {
    return sampled_at_ns <= now_ns and now_ns - sampled_at_ns <= max_sample_age_ns;
}

fn motorSpeed(motor: Motor, rps: f64) Serial.MotorSpeed {
    return .{ .id = motor.id, .rps = @floatCast(if (motor.direction == .reversed) -rps else rps) };
}

pub var shutdown_requested: std.atomic.Value(bool) = .init(false);

pub const DirectCommand = struct {
    /// Normalized chassis-forward motor speeds and steering, in [-1, 1].
    left: f32 = 0,
    right: f32 = 0,
    steering: f32 = 0,
};
pub const DirectDoc = struct { command: DirectCommand };
pub const WaypointState = enum(u8) { waiting, tracking, reached, blocked, failed };

pub const TelemetryDoc = struct {
    rover: struct {
        run_id: u64 = 0,
        timestamp_ns: u64 = 0,
        state: WaypointState = .waiting,
        pose_present: bool = false,
        pose: [3]f64 = .{ 0, 0, 0 },
        pose_timestamp_ns: u64 = 0,
        waypoint_present: bool = false,
        waypoint_xy: [2]f64 = .{ 0, 0 },
        speed_mps: f64 = 0,
        steering_rad: f64 = 0,
        direct: DirectCommand = .{},
        direct_active: bool = false,
    } = .{},
};

pub const FrameInput = struct {
    latest: MobileFrame = .{},
    line: [1024]u8 = undefined,
    len: usize = 0,
    discarding_line: bool = false,
    closed: bool = false,
    source: ?Io.File = null,
    provide: ?*const fn () MobileFrame = null,

    pub fn poll(self: *FrameInput, io: Io) !MobileFrame {
        const input = self.source orelse return self.latest;
        if (self.closed) return .{};
        var buf: [4096]u8 = undefined;
        const result = io.operateTimeout(.{
            .file_read_streaming = .{ .file = input, .data = &.{&buf} },
        }, .{ .duration = .{ .clock = .awake, .raw = .zero } }) catch |err| switch (err) {
            error.Timeout => return self.latest,
            else => return err,
        };
        const count = result.file_read_streaming catch |err| switch (err) {
            error.WouldBlock => return self.latest,
            error.EndOfStream => 0,
            else => return err,
        };
        if (count == 0) {
            self.closed = true;
            self.latest = .{};
        } else {
            self.consume(buf[0..count]);
        }
        return self.latest;
    }

    pub fn consume(self: *FrameInput, bytes: []const u8) void {
        for (bytes) |byte| {
            if (byte == '\n') {
                if (!self.discarding_line) {
                    var storage: [8192]u8 = undefined;
                    var scratch = std.heap.FixedBufferAllocator.init(&storage);
                    self.latest = std.json.parseFromSliceLeaky(MobileFrame, scratch.allocator(), self.line[0..self.len], .{}) catch .{};
                }
                self.len = 0;
                self.discarding_line = false;
            } else if (!self.discarding_line) {
                if (self.len == self.line.len) {
                    self.discarding_line = true;
                    self.latest = .{};
                } else {
                    self.line[self.len] = byte;
                    self.len += 1;
                }
            }
        }
    }
};

/// AUV-shaped robot used by `runtime.Vehicle`. `Port` is the serial endpoint.
pub fn VehicleRobot(comptime Port: type) type {
    return struct {
        const Self = @This();
        const RoverTelemetry = TelemetryDoc;

        pub const Observations = MobileFrame;
        pub const ActuatorCommand = struct {
            stop: bool = true,
            servo_id: u8 = 0,
            pulse_us: u16 = 0,
            transition_ms: u16 = 0,
            motors: [2]Serial.MotorSpeed = .{ .{ .id = 0, .rps = 0 }, .{ .id = 0, .rps = 0 } },
        };

        pub const Wire = struct {
            pub const TelemetryDoc = RoverTelemetry;

            pub fn emptyTelemetry() RoverTelemetry {
                return .{};
            }

            pub const SnapshotBuffers = struct {
                pub fn capture(
                    _: *SnapshotBuffers,
                    robot: *const Self,
                    _: *const MobileFrame,
                    _: *const MissionConfig.MissionConfig,
                    _: *const std.Deque(MissionIO.Goal),
                    _: []const u8,
                    _: *const ActuatorCommand,
                ) RoverTelemetry {
                    const frame = &robot.observed;
                    const pose = frame.pose;
                    const waypoint = robot.target;
                    return .{ .rover = .{
                        .run_id = robot.run_id,
                        .timestamp_ns = frame.timestamp,
                        .state = robot.waypoint_state,
                        .pose_present = pose != null,
                        .pose = if (pose) |sample| .{ sample.x_m, sample.y_m, sample.yaw_rad } else .{ 0, 0, 0 },
                        .pose_timestamp_ns = if (pose) |sample| sample.sampled_at_ns else 0,
                        .waypoint_present = waypoint != null,
                        .waypoint_xy = if (waypoint) |point| .{ point.x_m, point.y_m } else .{ 0, 0 },
                        .speed_mps = robot.speed_mps,
                        .steering_rad = robot.steering_rad,
                        .direct = robot.direct,
                        .direct_active = robot.direct_received != null,
                    } };
                }
            };
        };

        controller: MobileRobot = undefined,
        bound: bool = false,
        observed: MobileFrame = .{},
        /// Kept after arrival so telemetry can still show the last goal.
        target: ?Waypoint = null,
        waypoint_state: WaypointState = .waiting,
        direct: DirectCommand = .{},
        direct_received: ?Io.Clock.Timestamp = null,
        speed_mps: f64 = 0,
        steering_rad: f64 = 0,
        run_id: u64 = 0,
        port: ?*Port = null,
        owned: ?Port = null,
        input: FrameInput = .{},

        pub fn bind(self: *Self, io: Io, config: *const MissionConfig.MissionConfig) !void {
            if (config.runtime.mission_profile != .mentorpi_acker) return error.InvalidProfile;
            self.controller = try MobileRobot.init(config.rover);
            self.bound = true;
            if (self.writePort() == null) {
                if (comptime !@hasDecl(Port, "open")) return error.MissingOutput;
                const path = config.runtime.serial_port.sentinelSlice() catch return error.InvalidPath;
                self.owned = try Port.open(io, path);
                errdefer {
                    self.owned.?.close();
                    self.owned = null;
                }
                self.input.source = .stdin();
            }
            try self.writePort().?.stopMotors();
        }

        pub fn close(self: *Self) void {
            if (self.writePort()) |port| port.stopMotors() catch {};
            if (comptime @hasDecl(Port, "close")) {
                if (self.owned) |*port| port.close();
            }
            self.owned = null;
            self.port = null;
            self.input.source = null;
        }

        pub fn reset(self: *Self) void {
            if (self.bound) self.controller.cancelWaypoint();
            self.direct = .{};
            self.direct_received = null;
            self.waypoint_state = .waiting;
            self.target = null;
            self.speed_mps = 0;
            self.steering_rad = 0;
            if (self.writePort()) |port| port.stopMotors() catch {};
        }

        pub fn observe(self: *Self, frame: *const MobileFrame) void {
            self.observed = frame.*;
        }

        pub fn acceptDirect(self: *Self, io: Io, bytes: []const u8) void {
            if (!reflection.matchesDocument(DirectDoc, bytes)) return;
            const doc = reflection.read(DirectDoc, bytes) catch return;
            if (!validDirect(doc.command)) return;
            if (self.bound) self.controller.cancelWaypoint();
            self.target = null;
            self.waypoint_state = .waiting;
            self.direct = doc.command;
            self.direct_received = .now(io, .awake);
        }

        pub fn directActive(self: *const Self) bool {
            return self.direct_received != null;
        }

        pub fn fillDirect(self: *Self, io: Io, out: *ActuatorCommand) bool {
            const last = self.direct_received orelse return false;
            if (!self.bound or last.untilNow(io).raw.toMilliseconds() >= 500) {
                self.direct_received = null;
                self.direct = .{};
                out.* = .{ .stop = true };
                self.speed_mps = 0;
                self.steering_rad = 0;
                return false;
            }
            out.* = self.commandFromDirect();
            self.speed_mps = 0;
            self.steering_rad = 0;
            return true;
        }

        pub fn update(self: *Self, frame: *const MobileFrame, config: *const MissionConfig.MissionConfig, _: ?f64, out: *ActuatorCommand) void {
            if (!self.bound) {
                out.* = .{ .stop = true };
                return;
            }
            self.controller.config = config.rover;
            const result = self.controller.update(frame.*, frame.timestamp);
            switch (result) {
                .tracking => |drive| {
                    self.waypoint_state = .tracking;
                    self.speed_mps = drive.speed_mps;
                    self.steering_rad = drive.steering_rad;
                    out.* = self.commandFromTracking(drive);
                },
                .stopped => |reason| {
                    self.speed_mps = 0;
                    self.steering_rad = 0;
                    if (self.waypoint_state == .tracking) {
                        self.waypoint_state = switch (reason) {
                            .reached => .reached,
                            .blocked => .blocked,
                            else => .failed,
                        };
                    }
                    out.* = .{ .stop = true };
                },
            }
        }

        pub fn exchange(self: *Self, io: Io, out: *MobileFrame, command: *const ActuatorCommand, command_valid: bool) !void {
            if (command_valid) {
                const port = self.writePort() orelse return error.MissingOutput;
                self.apply(port, command) catch |err| {
                    if (self.bound) self.controller.cancelWaypoint();
                    self.waypoint_state = .failed;
                    self.target = null;
                    port.stopMotors() catch {};
                    return err;
                };
            }
            if (self.input.provide) |provide| {
                out.* = provide();
                return;
            }
            out.* = try self.input.poll(io);
            if (self.input.source != null) {
                out.timestamp = @intCast(Io.Clock.awake.now(io).toNanoseconds());
                try Io.sleep(io, .fromMilliseconds(20), .awake);
            }
        }

        fn apply(self: *Self, port: *Port, command: *const ActuatorCommand) !void {
            _ = self;
            if (command.stop) {
                try port.stopMotors();
                return;
            }
            try port.setSteering(command.servo_id, command.pulse_us, command.transition_ms);
            try port.setMotorSpeeds(&command.motors);
        }

        fn commandFromDirect(self: *const Self) ActuatorCommand {
            const config = self.controller.config;
            const steer = self.direct.steering;
            const limit = if (steer >= 0) config.steering.left else config.steering.right;
            const center: f32 = @floatFromInt(config.steering.center_us);
            const target: f32 = @floatFromInt(limit.pulse_us);
            const pulse: u16 = @intFromFloat(@round(center + (target - center) * @abs(steer)));
            return .{
                .stop = false,
                .servo_id = config.steering.servo_id,
                .pulse_us = pulse,
                .transition_ms = config.steering.transition_ms,
                .motors = .{
                    .{ .id = config.left_motor.id, .rps = self.direct.left * config.left_motor.max_rps * motorSign(config.left_motor) },
                    .{ .id = config.right_motor.id, .rps = self.direct.right * config.right_motor.max_rps * motorSign(config.right_motor) },
                },
            };
        }

        fn commandFromTracking(self: *const Self, drive: DriveCommand) ActuatorCommand {
            const steering = self.controller.config.steering;
            return .{
                .stop = false,
                .servo_id = steering.servo_id,
                .pulse_us = drive.steering_pulse_us,
                .transition_ms = steering.transition_ms,
                .motors = drive.motor_speeds,
            };
        }

        fn writePort(self: *Self) ?*Port {
            if (self.port) |port| return port;
            if (self.owned) |*port| return port;
            return null;
        }
    };
}

fn motorSign(motor: Motor) f32 {
    return if (motor.direction == .normal) 1 else -1;
}

fn validDirect(command: DirectCommand) bool {
    return std.math.isFinite(command.left) and std.math.isFinite(command.right) and std.math.isFinite(command.steering) and
        @abs(command.left) <= 1 and @abs(command.right) <= 1 and @abs(command.steering) <= 1;
}

pub const PortRobot = VehicleRobot(Serial.Port);

test "frame input preserves sensor timestamps across reads and drops malformed samples" {
    var input: FrameInput = .{};
    input.consume("{\"pose\":{\"x_m\":1,\"y_m\":0,\"yaw_rad\":0,");
    try std.testing.expect(input.latest.pose == null);
    input.consume("\"sampled_at_ns\":42},\"clearance\":{\"clear\":true,\"sampled_at_ns\":40}}\n");
    try std.testing.expectEqual(@as(u64, 42), input.latest.pose.?.sampled_at_ns);
    try std.testing.expectEqual(@as(u64, 40), input.latest.clearance.?.sampled_at_ns);
    input.consume("{bad input}\n");
    try std.testing.expect(input.latest.pose == null and input.latest.clearance == null);
}

const test_config: Config = MissionConfig.mission_profiles.mentorpi_acker.rover;

fn clearFrame(now_ns: u64) MobileFrame {
    return .{
        .pose = .{ .x_m = 0, .y_m = 0, .yaw_rad = 0, .sampled_at_ns = now_ns },
        .clearance = .{ .clear = true, .sampled_at_ns = now_ns },
    };
}

test "kinematic loop reaches a straight waypoint and then a gentle turn" {
    var robot = try MobileRobot.init(test_config);
    var now_ns: u64 = 0;
    var frame = clearFrame(now_ns);
    const pose = &frame.pose.?;
    const dt_ns = 20 * std.time.ns_per_ms;
    const dt_s = 0.020;
    const waypoints = [_]Waypoint{ .{ .x_m = 0.8, .y_m = 0 }, .{ .x_m = 1.6, .y_m = 0.3 } };

    for (waypoints, 0..) |waypoint, index| {
        try robot.setWaypoint(waypoint);
        var steered_left = false;
        const reason = for (0..1000) |_| {
            pose.sampled_at_ns = now_ns;
            frame.clearance.?.sampled_at_ns = now_ns;
            switch (robot.update(frame, now_ns)) {
                .stopped => |reason| break reason,
                .tracking => |command| {
                    steered_left = steered_left or command.steering_rad > 0.001;
                    const yaw_delta = command.speed_mps * @tan(command.steering_rad) * dt_s / test_config.wheelbase_m;
                    const mid_yaw = pose.yaw_rad + yaw_delta / 2;
                    pose.x_m += command.speed_mps * @cos(mid_yaw) * dt_s;
                    pose.y_m += command.speed_mps * @sin(mid_yaw) * dt_s;
                    pose.yaw_rad += yaw_delta;
                    now_ns += dt_ns;
                },
            }
        } else return error.WaypointTimeout;

        try std.testing.expectEqual(StopReason.reached, reason);
        try std.testing.expect(std.math.hypot(waypoint.x_m - pose.x_m, waypoint.y_m - pose.y_m) <= 0.10);
        try std.testing.expectEqual(index == 1, steered_left);
    }
}

test "steering uses the rover frame and the speed cap slows the final approach" {
    var robot = try MobileRobot.init(test_config);
    var frame = clearFrame(0);
    frame.pose.?.yaw_rad = std.math.pi * 0.5;
    try robot.setWaypoint(.{ .x_m = 0, .y_m = 1 });
    const straight = robot.update(frame, 0).tracking;
    try std.testing.expectApproxEqAbs(@as(f64, 0), straight.steering_rad, 1e-12);
    try std.testing.expectEqual(@as(u16, 1500), straight.steering_pulse_us);
    try std.testing.expectEqual(@as(f64, 0.15), straight.speed_mps);
    try std.testing.expect(straight.motor_speeds[0].rps > 0);
    try std.testing.expect(straight.motor_speeds[1].rps < 0);

    frame.pose.?.y_m = 0.8;
    const approach = robot.update(frame, 0).tracking;
    try std.testing.expect(approach.speed_mps > 0 and approach.speed_mps < straight.speed_mps);

    try robot.setWaypoint(.{ .x_m = 0.20, .y_m = 1.30 });
    const right = robot.update(frame, 0).tracking;
    try std.testing.expect(right.steering_rad < 0);
    try std.testing.expect(right.steering_pulse_us < test_config.steering.center_us);
    try std.testing.expect(right.motor_speeds[0].rps > -right.motor_speeds[1].rps);
}

test "heading pid adds to geometric steering and resets when the goal changes or stops" {
    var config = test_config;
    config.heading_pid = .{ .kp = 0.25, .ki = 0.5, .kd = 0 };
    var robot = try MobileRobot.init(config);
    var plain = try MobileRobot.init(test_config);
    const waypoint: Waypoint = .{ .x_m = 1, .y_m = 0.2 };
    try robot.setWaypoint(waypoint);
    try plain.setWaypoint(waypoint);
    const trimmed = robot.update(clearFrame(0), 0).tracking;
    const geometric = plain.update(clearFrame(0), 0).tracking;
    try std.testing.expect(trimmed.steering_rad > geometric.steering_rad);
    try std.testing.expect(trimmed.steering_pulse_us >= geometric.steering_pulse_us);
    try std.testing.expectEqual(@as(f64, 0), robot.heading_integral);

    _ = robot.update(clearFrame(std.time.ns_per_s), std.time.ns_per_s).tracking;
    try std.testing.expect(robot.heading_integral != 0);
    try robot.setWaypoint(.{ .x_m = 1.2, .y_m = 0.2 });
    try std.testing.expectEqual(@as(f64, 0), robot.heading_integral);
    try std.testing.expect(robot.heading_pid_ns == null);

    _ = robot.update(clearFrame(2 * std.time.ns_per_s), 2 * std.time.ns_per_s).tracking;
    _ = robot.update(clearFrame(3 * std.time.ns_per_s), 3 * std.time.ns_per_s).tracking;
    try std.testing.expect(robot.heading_integral != 0);
    robot.cancelWaypoint();
    try std.testing.expectEqual(@as(f64, 0), robot.heading_integral);
    try std.testing.expect(robot.heading_pid_ns == null);
}

test "wheel speed limit scales both motors while preserving steering" {
    var config = test_config;
    config.right_motor.max_rps = 0.3;
    var limited = try MobileRobot.init(config);
    var nominal = try MobileRobot.init(test_config);
    const waypoint: Waypoint = .{ .x_m = 0.50, .y_m = 0.20 };
    try limited.setWaypoint(waypoint);
    try nominal.setWaypoint(waypoint);
    const limited_drive = limited.update(clearFrame(0), 0).tracking;
    const nominal_drive = nominal.update(clearFrame(0), 0).tracking;

    try std.testing.expectEqual(nominal_drive.steering_rad, limited_drive.steering_rad);
    try std.testing.expect(limited_drive.steering_pulse_us > test_config.steering.center_us);
    try std.testing.expect(limited_drive.speed_mps < nominal_drive.speed_mps);
    try std.testing.expectApproxEqAbs(config.right_motor.max_rps, -limited_drive.motor_speeds[1].rps, 1e-6);
    try std.testing.expectApproxEqAbs(
        nominal_drive.motor_speeds[0].rps / nominal_drive.motor_speeds[1].rps,
        limited_drive.motor_speeds[0].rps / limited_drive.motor_speeds[1].rps,
        1e-6,
    );
}

test "stopped goals require a fresh waypoint even after observations recover" {
    const now_ns = max_sample_age_ns + 1;
    const good_frame = clearFrame(now_ns);
    const forward: Waypoint = .{ .x_m = 1, .y_m = 0 };
    var stale_pose = good_frame;
    stale_pose.pose.?.sampled_at_ns = 0;
    var invalid_pose = good_frame;
    invalid_pose.pose.?.yaw_rad = std.math.nan(f64);
    var future_pose = good_frame;
    future_pose.pose.?.sampled_at_ns = now_ns + 1;
    var stale_clearance = good_frame;
    stale_clearance.clearance.?.sampled_at_ns = 0;
    var blocked = good_frame;
    blocked.clearance.?.clear = false;
    const cases = [_]struct { waypoint: Waypoint, frame: MobileFrame, reason: StopReason }{
        .{ .waypoint = forward, .frame = .{}, .reason = .pose_unavailable },
        .{ .waypoint = forward, .frame = stale_pose, .reason = .pose_unavailable },
        .{ .waypoint = forward, .frame = invalid_pose, .reason = .pose_unavailable },
        .{ .waypoint = forward, .frame = future_pose, .reason = .pose_unavailable },
        .{ .waypoint = forward, .frame = .{ .pose = good_frame.pose }, .reason = .clearance_unavailable },
        .{ .waypoint = forward, .frame = stale_clearance, .reason = .clearance_unavailable },
        .{ .waypoint = forward, .frame = blocked, .reason = .blocked },
        .{ .waypoint = .{ .x_m = -1, .y_m = 0 }, .frame = good_frame, .reason = .unreachable_waypoint },
        .{ .waypoint = .{ .x_m = 0.1, .y_m = 0.2 }, .frame = good_frame, .reason = .unreachable_waypoint },
    };
    var robot = try MobileRobot.init(test_config);
    for (cases) |case| {
        try robot.setWaypoint(case.waypoint);
        try std.testing.expectEqual(case.reason, robot.update(case.frame, now_ns).stopped);
        try std.testing.expectEqual(case.reason, robot.update(good_frame, now_ns).stopped);
    }

    try robot.setWaypoint(forward);
    const oldest_allowed = clearFrame(now_ns - max_sample_age_ns);
    try std.testing.expect(robot.update(oldest_allowed, now_ns) == .tracking);
    try std.testing.expectError(error.InvalidWaypoint, robot.setWaypoint(.{ .x_m = std.math.inf(f64), .y_m = 0 }));
    try std.testing.expectEqual(StopReason.invalid_waypoint, robot.update(good_frame, now_ns).stopped);
}

const FakePort = struct {
    const Call = enum { steering, drive, stop };

    calls: [8]Call = undefined,
    calls_len: usize = 0,
    fail_on: ?Call = null,
    fail_stop: bool = false,

    fn record(self: *FakePort, call: Call) void {
        self.calls[self.calls_len] = call;
        self.calls_len += 1;
    }

    fn setSteering(self: *FakePort, id: u8, pulse_us: u16, duration_ms: u16) !void {
        self.record(.steering);
        try std.testing.expectEqual(test_config.steering.servo_id, id);
        try std.testing.expectEqual(test_config.steering.center_us, pulse_us);
        try std.testing.expectEqual(test_config.steering.transition_ms, duration_ms);
        if (self.fail_on == .steering) return error.SteeringWriteFailed;
    }

    fn setMotorSpeeds(self: *FakePort, speeds: []const Serial.MotorSpeed) !void {
        self.record(.drive);
        try std.testing.expectEqual(@as(usize, 2), speeds.len);
        try std.testing.expectEqual(test_config.left_motor.id, speeds[0].id);
        try std.testing.expectEqual(test_config.right_motor.id, speeds[1].id);
        if (self.fail_on == .drive) return error.DriveWriteFailed;
    }

    fn stopMotors(self: *FakePort) !void {
        self.record(.stop);
        if (self.fail_stop) return error.StopWriteFailed;
    }
};

test "serial tick sends steering before drive and only stop on cancellation or arrival" {
    var robot = try MobileRobot.init(test_config);
    var port: FakePort = .{};
    try robot.setWaypoint(.{ .x_m = 1, .y_m = 0 });
    try std.testing.expect(try robot.tickSerial(clearFrame(0), 0, &port) == .tracking);

    robot.cancelWaypoint();
    try std.testing.expectEqual(StopReason.canceled, (try robot.tickSerial(clearFrame(0), 0, &port)).stopped);
    try robot.setWaypoint(.{ .x_m = 0.10, .y_m = 0 });
    try std.testing.expectEqual(StopReason.reached, (try robot.tickSerial(clearFrame(0), 0, &port)).stopped);

    try robot.setWaypoint(.{ .x_m = 1, .y_m = 0 });
    var blocked = clearFrame(0);
    blocked.clearance.?.clear = false;
    try std.testing.expectEqual(StopReason.blocked, (try robot.tickSerial(blocked, 0, &port)).stopped);
    try std.testing.expectEqualSlices(FakePort.Call, &.{ .steering, .drive, .stop, .stop, .stop }, port.calls[0..port.calls_len]);
}

test "a failed serial write attempts a stop, retains the original error and clears the waypoint" {
    const cases = [_]struct { call: FakePort.Call, err: anyerror, calls: []const FakePort.Call }{
        .{ .call = .steering, .err = error.SteeringWriteFailed, .calls = &.{ .steering, .stop } },
        .{ .call = .drive, .err = error.DriveWriteFailed, .calls = &.{ .steering, .drive, .stop } },
        .{ .call = .stop, .err = error.StopWriteFailed, .calls = &.{ .stop, .stop } },
    };
    for (cases) |case| {
        var robot = try MobileRobot.init(test_config);
        var port: FakePort = .{ .fail_on = case.call, .fail_stop = true };
        if (case.call != .stop) try robot.setWaypoint(.{ .x_m = 1, .y_m = 0 });
        try std.testing.expectError(case.err, robot.tickSerial(clearFrame(0), 0, &port));
        try std.testing.expectEqualSlices(FakePort.Call, case.calls, port.calls[0..port.calls_len]);
        port.fail_on = null;
        port.fail_stop = false;
        try std.testing.expectEqual(StopReason.serial_fault, (try robot.tickSerial(clearFrame(0), 0, &port)).stopped);
        try std.testing.expectEqual(FakePort.Call.stop, port.calls[port.calls_len - 1]);

        try robot.setWaypoint(.{ .x_m = 1, .y_m = 0 });
        try std.testing.expect(try robot.tickSerial(clearFrame(0), 0, &port) == .tracking);
    }
}
