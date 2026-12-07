//! Forward-only Ackermann waypoint tracking for the MentorPi.
const std = @import("std");
const Io = std.Io;
const MissionConfig = @import("../MissionConfig.zig");
const MissionIO = @import("../MissionIO.zig");
const reflection = @import("../ReflectionWriter.zig");
const Serial = @import("Serial.zig");
pub const MobileFrame = @import("MobileFrame.zig");
pub const Follow = @import("Follow.zig");

const MobileRobot = @This();
const RoverSensorStack = @import("../sensors/RoverSensorStack.zig");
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
pub const TeleopCommand = struct {
    /// Rover-relative direction. Longitudinal input also sets the speed fraction.
    forward: f32 = 0,
    left: f32 = 0,
};
pub const TeleopDoc = struct { direction: TeleopCommand };
pub const ManualStopDoc = struct { stop_manual: bool = true };
pub const vlm_prompt_max = RoverSensorStack.prompt_max;
pub const VisionFilters = RoverSensorStack.VisionFilters;
pub const VlmPromptDoc = struct {
    len: u8 = 0,
    bytes: [vlm_prompt_max]u8 = @splat(0),
};
pub const VisionFilterDoc = struct {
    filters: VisionFilters = .{},
};
pub const FollowTuneDoc = struct {
    tune: Follow.FollowTune = .{},
};
pub const ManualMode = enum(u8) { none, actuators, teleop };
pub const WaypointState = enum(u8) { waiting, tracking, reached, blocked, failed };

// ReflectionWriter includes type names in the schema. A named row keeps the
// fingerprint stable across the viewer and runtime build roots.
pub const RoverTelemetryRow = struct {
    run_id: u64 = 0,
    runtime_state: MissionIO.RuntimeState = .idle,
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
    manual_mode: ManualMode = .none,
    vision_ready: bool = false,
    vision_filters: VisionFilters = .{},
    follow_tune: Follow.FollowTune = .{},
    detections: MobileFrame.DetectionFrame = .{},
    vision_clearance: MobileFrame.VisionClearance = .{},
    follow: Follow.Status = .{},
    footprint: [2]f32 = .{ 0, 0 },
    battery_mv: u16 = 0,
    battery_timestamp_ns: u64 = 0,
    lidar: MobileFrame.LidarScan = .{},
};
pub const TelemetryDoc = struct { rover: RoverTelemetryRow = .{} };

pub const FrameInput = struct {
    latest: MobileFrame = .{},
    line: [8192]u8 = undefined,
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

    pub fn mergeInto(self: *FrameInput, parsed: MobileFrame) void {
        if (parsed.pose) |pose| self.latest.pose = pose;
        if (parsed.clearance) |clearance| self.latest.clearance = clearance;
        if (parsed.lidar) |lidar| self.latest.lidar = lidar;
        if (parsed.vision_clearance) |vc| self.latest.vision_clearance = vc;
        if (parsed.detections) |detections| self.latest.detections = detections;
        if (parsed.timestamp != 0) self.latest.timestamp = parsed.timestamp;
    }

    pub fn consume(self: *FrameInput, bytes: []const u8) void {
        for (bytes) |byte| {
            if (byte == '\n') {
                if (!self.discarding_line) {
                    var storage: [8192]u8 = undefined;
                    var scratch = std.heap.FixedBufferAllocator.init(&storage);
                    const parsed = std.json.parseFromSliceLeaky(MobileFrame, scratch.allocator(), self.line[0..self.len], .{}) catch MobileFrame{};
                    self.mergeInto(parsed);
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
                    config: *const MissionConfig.MissionConfig,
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
                        .manual_mode = if (robot.direct_received == null) .none else if (robot.teleop != null) .teleop else .actuators,
                        .vision_ready = if (frame.detections) |d|
                            d.color_track_mode and
                                Follow.fresh(d.sampled_at_ns, frame.timestamp, Follow.detection_age)
                        else
                            false,
                        .vision_filters = if (robot.sensor_stack) |*stack| stack.visionFilters() else .{},
                        .follow_tune = robot.follow.tune,
                        .detections = frame.detections orelse .{},
                        .vision_clearance = frame.vision_clearance orelse .{},
                        .follow = robot.follow.status,
                        .footprint = .{ @floatCast(config.rover.wheelbase_m), @floatCast(config.rover.rear_track_m) },
                        .battery_mv = robot.battery_mv,
                        .battery_timestamp_ns = robot.battery_timestamp_ns,
                        .lidar = frame.lidar orelse .{},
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
        teleop: ?TeleopCommand = null,
        follow: Follow.Tracker = .{},
        stop_pending: bool = false,
        battery_mv: u16 = 0,
        battery_timestamp_ns: u64 = 0,
        direct_received: ?Io.Clock.Timestamp = null,
        speed_mps: f64 = 0,
        steering_rad: f64 = 0,
        run_id: u64 = 0,
        port: ?*Port = null,
        owned: ?Port = null,
        input: FrameInput = .{},
        sensor_stack: ?RoverSensorStack.Stack = null,
        use_stdin_frames: bool = false,

        pub fn bind(self: *Self, io: Io, config: *const MissionConfig.MissionConfig, allocator: std.mem.Allocator) !void {
            if (config.runtime.mission_profile != .mentorpi_acker) return error.InvalidProfile;
            self.controller = try MobileRobot.init(config.rover);
            const camera = try config.runtime.camera_device.sentinelSlice();
            if (camera.len != 0) {
                if (std.c.getenv("OPENAI_API_KEY") == null) return error.MissingApiKey;
                const preview_dest = try config.runtime.preview_dest.sentinelSlice();
                self.sensor_stack = try RoverSensorStack.Stack.open(allocator, io, .{
                    .device = camera,
                    .width = config.runtime.camera_width,
                    .height = config.runtime.camera_height,
                    .preview_dest = preview_dest,
                });
            }
            if (self.writePort() == null) {
                if (comptime !@hasDecl(Port, "open")) return error.MissingOutput;
                const path = config.runtime.serial_port.sentinelSlice() catch return error.InvalidPath;
                self.owned = try Port.open(io, path);
                errdefer {
                    self.owned.?.close();
                    self.owned = null;
                }
                try self.owned.?.configureMentorPiA1();
                if (self.use_stdin_frames and self.sensor_stack == null) self.input.source = .stdin();
            } else try self.writePort().?.stopMotors();
            if (self.use_stdin_frames and self.input.source == null) self.input.source = .stdin();
            self.bound = true;
        }

        pub fn requestVlmPrompt(self: *Self, text: []const u8) void {
            if (self.sensor_stack) |*stack| stack.requestVlm(text);
        }

        pub fn close(self: *Self) void {
            if (self.sensor_stack) |*stack| stack.close();
            self.sensor_stack = null;
            if (self.writePort()) |port| port.stopMotors() catch {};
            if (comptime @hasDecl(Port, "close")) {
                if (self.owned) |*port| port.close();
            }
            self.owned = null;
            self.port = null;
            self.battery_mv = 0;
            self.battery_timestamp_ns = 0;
            self.input.source = null;
            self.bound = false;
        }

        pub fn reset(self: *Self) void {
            if (self.bound) self.controller.cancelWaypoint();
            self.clearManual();
            self.follow = .{};
            self.stop_pending = false;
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
            if (reflection.matchesDocument(Follow.StartDoc, bytes)) {
                const doc = reflection.read(Follow.StartDoc, bytes) catch return;
                if (!doc.start_follow or self.follow.status.active) return;
                const batch = self.observed.detections orelse {
                    std.log.warn("rover follow: no detection frame yet", .{});
                    return;
                };
                if (!batch.color_track_mode) {
                    std.log.warn("rover follow: camera track mode off", .{});
                    return;
                }
                const target = batch.items[0];
                if (!target.validBox() or target.confidence < Follow.color_min_confidence) {
                    std.log.warn("rover follow: no histogram target (propose color first)", .{});
                    return;
                }
                const now: u64 = @intCast(Io.Clock.awake.now(io).toNanoseconds());
                self.follow.start(now);
                if (self.bound) self.controller.cancelWaypoint();
                self.target = null;
                self.waypoint_state = .waiting;
                self.clearManual();
                std.log.info("rover follow: started from viewer", .{});
                return;
            } else if (reflection.matchesDocument(Follow.CancelDoc, bytes)) {
                const doc = reflection.read(Follow.CancelDoc, bytes) catch return;
                if (doc.cancel_follow and self.follow.status.active) {
                    self.follow.cancel();
                    self.stop_pending = true;
                }
                return;
            } else if (reflection.matchesDocument(ManualStopDoc, bytes)) {
                const doc = reflection.read(ManualStopDoc, bytes) catch return;
                if (doc.stop_manual) self.clearManual();
                return;
            } else if (reflection.matchesDocument(DirectDoc, bytes)) {
                const doc = reflection.read(DirectDoc, bytes) catch return;
                if (!validDirect(doc.command)) return;
                self.direct = doc.command;
                self.teleop = null;
            } else if (reflection.matchesDocument(TeleopDoc, bytes)) {
                const doc = reflection.read(TeleopDoc, bytes) catch return;
                if (!unitInput(doc.direction.forward) or !unitInput(doc.direction.left)) return;
                self.teleop = doc.direction;
            } else if (reflection.matchesDocument(VlmPromptDoc, bytes)) {
                const doc = reflection.read(VlmPromptDoc, bytes) catch return;
                self.requestVlmPrompt(doc.bytes[0..doc.len]);
                std.log.info("rover color: prompt received ({d} bytes)", .{doc.len});
                return;
            } else if (reflection.matchesDocument(VisionFilterDoc, bytes)) {
                const doc = reflection.read(VisionFilterDoc, bytes) catch return;
                if (self.sensor_stack) |*stack| stack.setVisionFilters(doc.filters);
                return;
            } else if (reflection.matchesDocument(FollowTuneDoc, bytes)) {
                const doc = reflection.read(FollowTuneDoc, bytes) catch return;
                self.follow.setTune(doc.tune);
                return;
            } else return;
            if (self.follow.status.active) {
                self.follow.cancel();
                self.stop_pending = true;
            }
            if (self.bound) self.controller.cancelWaypoint();
            self.target = null;
            self.waypoint_state = .waiting;
            self.direct_received = .now(io, .awake);
        }

        pub fn clearManual(self: *Self) void {
            self.direct = .{};
            self.teleop = null;
            self.direct_received = null;
        }

        pub fn directActive(self: *const Self) bool {
            return self.direct_received != null;
        }

        pub fn fillDirect(self: *Self, io: Io, config: *const MissionConfig.MissionConfig, out: *ActuatorCommand) bool {
            const last = self.direct_received orelse return false;
            if (!self.bound or last.untilNow(io).raw.toMilliseconds() >= 500) {
                self.clearManual();
                out.* = .{ .stop = true };
                self.speed_mps = 0;
                self.steering_rad = 0;
                return true;
            }
            self.controller.config = config.rover;
            self.speed_mps = 0;
            self.steering_rad = 0;
            if (self.teleop) |direction| {
                const drive = teleopDrive(config.rover, direction);
                const steering = steeringLimit(config.rover.steering, drive.steering_rad);
                self.direct = .{
                    .left = normalizedMotor(config.rover.left_motor, drive.motor_speeds[0]),
                    .right = normalizedMotor(config.rover.right_motor, drive.motor_speeds[1]),
                    .steering = @floatCast(drive.steering_rad / steering.angle_rad),
                };
                self.speed_mps = drive.speed_mps;
                self.steering_rad = drive.steering_rad;
                out.* = if (drive.speed_mps == 0) .{ .stop = true } else self.commandFromTracking(drive);
            } else out.* = self.commandFromDirect();
            return true;
        }

        pub fn update(self: *Self, frame: *const MobileFrame, config: *const MissionConfig.MissionConfig, _: ?f64, out: *ActuatorCommand) void {
            if (!self.bound) {
                out.* = .{ .stop = true };
                return;
            }
            self.controller.config = config.rover;
            if (self.follow.status.active) {
                self.speed_mps = 0;
                self.steering_rad = 0;
                out.* = .{ .stop = true };
                if (self.follow.update(frame.*)) |demand| {
                    const requested = std.math.atan(config.rover.wheelbase_m * demand.curvature);
                    const limit = steeringLimit(config.rover.steering, requested);
                    const angle = std.math.clamp(requested, -limit.angle_rad, limit.angle_rad);
                    var drive = driveAtAngle(config.rover, angle, @min(demand.speed_mps, config.rover.max_speed_mps));
                    drive.motor_speeds[0].rps *= @floatCast(demand.left_scale);
                    drive.motor_speeds[1].rps *= @floatCast(demand.right_scale);
                    self.speed_mps = drive.speed_mps;
                    self.steering_rad = drive.steering_rad;
                    self.follow.status.curvature = @tan(drive.steering_rad) / config.rover.wheelbase_m;
                    self.follow.status.wheel_rps = .{
                        drive.motor_speeds[0].rps * motorSign(config.rover.left_motor),
                        drive.motor_speeds[1].rps * motorSign(config.rover.right_motor),
                    };
                    out.* = self.commandFromTracking(drive);
                }
                return;
            }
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
            if (command_valid or self.stop_pending) {
                const port = self.writePort() orelse return error.MissingOutput;
                const next = if (self.stop_pending) &ActuatorCommand{ .stop = true } else command;
                self.stop_pending = false;
                self.apply(port, next) catch |err| {
                    if (self.bound) self.controller.cancelWaypoint();
                    self.clearManual();
                    self.follow.cancel();
                    self.waypoint_state = .failed;
                    self.target = null;
                    port.stopMotors() catch {};
                    return err;
                };
            }
            if (comptime @hasDecl(Port, "pollImu") and @hasDecl(Port, "battery")) {
                if (self.writePort()) |port| {
                    _ = port.pollImu() catch null;
                    if (port.battery()) |sample| {
                        self.battery_mv = sample.millivolts;
                        self.battery_timestamp_ns = @intCast(@max(0, sample.received_at.raw.nanoseconds));
                    }
                }
            }
            const tick_ms: i64 = 20;
            if (self.input.provide) |provide| {
                out.* = provide();
                if (self.sensor_stack) |*stack| {
                    try stack.sample(null, out);
                } else {
                    try Io.sleep(io, .fromMilliseconds(tick_ms), .awake);
                }
                return;
            }
            _ = try self.input.poll(io);
            out.* = self.input.latest;
            if (self.sensor_stack) |*stack| {
                try stack.sample(&self.input.latest, out);
            } else if (self.input.source != null) {
                out.timestamp = @intCast(Io.Clock.awake.now(io).toNanoseconds());
            }
            try Io.sleep(io, .fromMilliseconds(tick_ms), .awake);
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
    return unitInput(command.left) and unitInput(command.right) and unitInput(command.steering);
}

fn unitInput(value: f32) bool {
    return std.math.isFinite(value) and @abs(value) <= 1;
}

fn clearanceMatches(config: Config, clearance: MobileFrame.VisionClearance) bool {
    return clearance.matchesChassis(config.wheelbase_m, @max(config.steering.left.angle_rad, config.steering.right.angle_rad));
}

fn normalizedMotor(motor: Motor, speed: Serial.MotorSpeed) f32 {
    return speed.rps * motorSign(motor) / motor.max_rps;
}

fn steeringLimit(steering: Steering, angle_rad: f64) Steering.Limit {
    return if (angle_rad >= 0) steering.left else steering.right;
}

/// Follow an arc toward the requested direction in rover coordinates.
fn teleopDrive(config: Config, direction: TeleopCommand) DriveCommand {
    // A fixed lookahead of two wheelbases makes curvature scale with the lateral
    // component of the unit direction. Ackermann steering cannot move sideways.
    const norm = std.math.hypot(@as(f64, direction.forward), @as(f64, direction.left));
    const lateral: f64 = if (direction.forward == 0) 0 else @as(f64, direction.left) / norm;
    const requested_angle = std.math.atan(lateral);
    const limit = steeringLimit(config.steering, requested_angle);
    return driveAtAngle(config, std.math.clamp(requested_angle, -limit.angle_rad, limit.angle_rad), direction.forward * config.max_speed_mps);
}

pub const PortRobot = VehicleRobot(Serial.Port);

fn driveAtAngle(config: Config, angle: f64, requested_speed: f64) DriveCommand {
    const max_turn_angle = std.math.atan(config.wheelbase_m / (config.rear_track_m * 0.5));
    const steering_rad = std.math.clamp(angle, -max_turn_angle, max_turn_angle);
    const limit = steeringLimit(config.steering, steering_rad);
    const turn_ratio = std.math.clamp(@tan(steering_rad) * (config.rear_track_m * 0.5 / config.wheelbase_m), -1, 1);
    const circumference_m = config.wheel_diameter_m * std.math.pi;
    const left_ratio = 1 - turn_ratio;
    const right_ratio = 1 + turn_ratio;
    const speed_mps = @min(
        @abs(requested_speed),
        @as(f64, config.left_motor.max_rps) * circumference_m / left_ratio,
        @as(f64, config.right_motor.max_rps) * circumference_m / right_ratio,
    ) * (if (requested_speed < 0) @as(f64, -1) else 1);
    const center: f64 = @floatFromInt(config.steering.center_us);
    const endpoint: f64 = @floatFromInt(limit.pulse_us);
    return .{
        .speed_mps = speed_mps,
        .steering_rad = steering_rad,
        .steering_pulse_us = @intFromFloat(@round(center + (endpoint - center) * @abs(steering_rad) / limit.angle_rad)),
        .motor_speeds = .{
            motorSpeed(config.left_motor, speed_mps / circumference_m * left_ratio),
            motorSpeed(config.right_motor, speed_mps / circumference_m * right_ratio),
        },
    };
}
