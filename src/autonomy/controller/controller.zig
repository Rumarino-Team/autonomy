const std = @import("std");
const context = @import("../../Context.zig");
const math = @import("../../math.zig");
const perception_mod = @import("../perception/perception.zig");

pub const Vector2 = context.Vector2;
pub const Vector3 = context.Vector3;
pub const Vector4 = context.Vector4;
pub const Vector6 = context.Vector6;

pub const ControlVariables = 3 + 3 + 3 + 3; // Positions xyz, Rotations rpy, velocities dxdydz, angular velocities drdpdy

pub const OdometryPid = struct {
    rotation_gate: f64,
    kp: Vector6,
    ki: Vector6,
    kd: Vector6,
};

/// Inner loop of the cascade. Lanes 0..3 are body linear velocity (force out),
/// lanes 3..6 are body angular velocity (torque out).
pub const VelocityPid = struct {
    kp: Vector6,
    ki: Vector6,
    kd: Vector6,
    /// Clamp on the setpoint the outer position/attitude loop asks for (m/s, rad/s).
    max_velocity: Vector6,
};

pub const PidConstants = [ControlVariables]f32;

pub const Ibvs_vector = struct {
    cx: f64,
    cy: f64,
    height: f64,
};

const IbvsCommandResult = struct {
    translation: Vector3,
    rotation: Vector3,
    ok: context.AxisOk,
};

const SlamCommandResult = struct {
    translation: Vector3,
    rotation: Vector3,
    target_velocity_body: Vector3,
    estimated_velocity_body: Vector3,
    position_ok: context.AxisOk,
    attitude_ok: context.AxisOk,
};

/// Body-frame command after IBVS, SLAM, and direct inputs are composed.
const BodyCommand = struct {
    translation: Vector3,
    rotation: Vector3,
    target_velocity_body: Vector3,
    estimated_velocity_body: Vector3,
    position_ok: context.AxisOk,
    attitude_ok: context.AxisOk,
    ibvs_ok: context.AxisOk,
    velocity_ok: context.AxisOk,
};

const CoverageResult = struct {
    force: Vector3,
    desired_tilt: Vector3,
};

const TiltResult = struct {
    force: Vector3,
    attitude_error: Vector3,
};

pub fn ControlContext(comptime thruster_count: usize) type {
    return struct {
        target_position: Vector3,
        target_velocity: Vector3,
        target_ibvs_camera_vector: Ibvs_vector,
        target_orientation: Vector4,
        target_angular_velocity: Vector3,
        direct_controlled_translation: ?Vector3,

        odometry: OdometryPid,
        pose_sum_err: Vector6,
        pose_prev_err: Vector6,
        velocity_pid: VelocityPid,
        velocity_sum_err: Vector6,
        velocity_prev_err: Vector6,

        current_ibvs_state: Ibvs_vector,
        ibvs_center_deadband: f32,

        available_vioslam_degress: [context.DOF6]bool,

        tilt_correction: Vector3,
        force_error: Vector3,
        pose_prev_timestamp_ns: ?u64,
        rotation_limit: Vector3,
        camera_forward: Vector3,

        /// Row i maps the body wrench {Fx, Fy, Fz, Mx, My, Mz} to thruster i. Unused rows stay zero.
        tam: [thruster_count]Vector6,
        force_directions: ThrustDirections,
        moment_directions: ThrustDirections,
        ibvs_interaction: [ControlVariables][context.IBVSDOF]f64,
        goal_dist_threshold: f64,
        thrustor_saturate: f64,
        /// Written by a peer. Copied onto `thrusters` while the mission is `thruster_control`.
        commanded_thrusters: [thruster_count]f64,
        thrusters: [thruster_count]f64,
    };
}

const zero3: math.Vector3f = @splat(0);
const linear_lanes = [3]i32{ 0, 1, 2 };
const angular_lanes = [3]i32{ 3, 4, 5 };
const vec_eps: f32 = 1e-6;

fn IbvsCommand(control_ctx: anytype, perception: *const perception_mod.PerceptionContext) IbvsCommandResult {
    const desired: math.Quaternionf = .{
        @floatCast(control_ctx.target_ibvs_camera_vector.cx),
        @floatCast(control_ctx.target_ibvs_camera_vector.cy),
        @floatCast(control_ctx.target_ibvs_camera_vector.height),
        0,
    };
    const measured: math.Quaternionf = .{
        @floatCast(control_ctx.current_ibvs_state.cx),
        @floatCast(control_ctx.current_ibvs_state.cy),
        @floatCast(control_ctx.current_ibvs_state.height),
        0,
    };
    const deadband: math.Quaternionf = .{
        control_ctx.ibvs_center_deadband,
        control_ctx.ibvs_center_deadband,
        -1,
        0,
    };
    const err = desired - measured;
    const image_error = @select(f32, @abs(err) <= deadband, @as(math.Quaternionf, @splat(0)), err);
    const ibvs_err: [context.IBVSDOF]f32 = .{ image_error[0], image_error[1], image_error[2] };
    var mapped: [interaction_output_len]f64 = undefined;
    inline for (0..interaction_output_len) |i| {
        var sum: f64 = 0;
        inline for (control_ctx.ibvs_interaction[i], ibvs_err) |gain, err_i| sum += gain * @as(f64, err_i);
        mapped[i] = sum;
    }
    return .{
        .translation = .{ @floatCast(mapped[0]), @floatCast(mapped[1]), @floatCast(mapped[2]) },
        .rotation = .{ @floatCast(mapped[3]), @floatCast(mapped[4]), @floatCast(mapped[5]) },
        .ok = @splat(perception.seen_objects_len > 0),
    };
}

fn SlamCommand(control_ctx: anytype, perception: *const perception_mod.PerceptionContext) SlamCommandResult {
    const world_to_body = math.quaternionConjugate(perception.estimated_attitude);
    return .{
        .translation = math.quaternionRotate(world_to_body, control_ctx.target_position - perception.estimated_position),
        .rotation = math.quaternionToRotationVector(math.quaternionMul(world_to_body, control_ctx.target_orientation)),
        .target_velocity_body = math.quaternionRotate(world_to_body, control_ctx.target_velocity),
        .estimated_velocity_body = math.quaternionRotate(world_to_body, perception.estimated_velocity),
        .position_ok = perception.position_ok,
        .attitude_ok = perception.attitude_ok,
    };
}

fn ComposeCommand(
    control_ctx: anytype,
    perception: *const perception_mod.PerceptionContext,
    ibvs: IbvsCommandResult,
    slam: SlamCommandResult,
) BodyCommand {
    _ = perception;
    const direct_ok: context.AxisOk = @splat(control_ctx.direct_controlled_translation != null);
    const direct_translation = control_ctx.direct_controlled_translation orelse zero3;
    return .{
        .translation = @select(f32, direct_ok, direct_translation, @select(f32, slam.position_ok, slam.translation, @select(f32, ibvs.ok, ibvs.translation, zero3))),
        .rotation = @select(f32, slam.attitude_ok, slam.rotation, @select(f32, ibvs.ok, ibvs.rotation, zero3)),
        .target_velocity_body = slam.target_velocity_body,
        .estimated_velocity_body = slam.estimated_velocity_body,
        .position_ok = slam.position_ok,
        .attitude_ok = slam.attitude_ok,
        .ibvs_ok = ibvs.ok,
        .velocity_ok = @select(bool, direct_ok, @as(context.AxisOk, @splat(false)), slam.position_ok),
    };
}

fn TranslationControl(
    control_ctx: anytype,
    perception: *const perception_mod.PerceptionContext,
    command: BodyCommand,
) Vector3 {
    const thrust_direction = control_ctx.force_directions;
    const odom = control_ctx.odometry;
    const vel = control_ctx.velocity_pid;
    const dt = perception.delta_time;
    const dt_v: math.Vector3f = @splat(if (dt > 0) @as(f32, @floatCast(dt)) else 0);
    const translation = command.translation;

    control_ctx.force_error = translation;
    const position_kp = @shuffle(f32, odom.kp, undefined, linear_lanes);
    const position_ki = @shuffle(f32, odom.ki, undefined, linear_lanes);
    const position_kd = @shuffle(f32, odom.kd, undefined, linear_lanes);
    const velocity_kp = @shuffle(f32, vel.kp, undefined, linear_lanes);
    const velocity_ki = @shuffle(f32, vel.ki, undefined, linear_lanes);
    const velocity_kd = @shuffle(f32, vel.kd, undefined, linear_lanes);
    const max_velocity = @shuffle(f32, vel.max_velocity, undefined, linear_lanes);

    const velocity_setpoint = @max(@min(command.target_velocity_body + position_kp * translation, max_velocity), -max_velocity);
    const velocity_error = @select(f32, command.velocity_ok, velocity_setpoint - command.estimated_velocity_body, zero3);
    const velocity_prev = @shuffle(f32, control_ctx.velocity_prev_err, undefined, linear_lanes);
    const velocity_sum = @select(f32, command.velocity_ok, @shuffle(f32, control_ctx.velocity_sum_err, undefined, linear_lanes) + thrust_direction.alongThrust(velocity_error) * dt_v, zero3);
    const velocity_rate: math.Vector3f = if (dt > 0) (velocity_error - velocity_prev) / dt_v else zero3;
    const cascade_force = velocity_kp * velocity_error + velocity_ki * velocity_sum + velocity_kd * velocity_rate;

    const position_prev = @shuffle(f32, control_ctx.pose_prev_err, undefined, linear_lanes);
    const position_sum = @select(f32, command.velocity_ok, zero3, @shuffle(f32, control_ctx.pose_sum_err, undefined, linear_lanes) + thrust_direction.alongThrust(translation) * dt_v);
    const position_rate: math.Vector3f = if (dt > 0) (translation - position_prev) / dt_v else zero3;
    const position_force = position_kp * translation + position_ki * position_sum + position_kd * position_rate;

    var pose_sum_err: [context.DOF6]f32 = control_ctx.pose_sum_err;
    var pose_prev_err: [context.DOF6]f32 = control_ctx.pose_prev_err;
    var velocity_sum_err: [context.DOF6]f32 = control_ctx.velocity_sum_err;
    var velocity_prev_err: [context.DOF6]f32 = control_ctx.velocity_prev_err;
    pose_sum_err[0..3].* = position_sum;
    pose_prev_err[0..3].* = translation;
    velocity_sum_err[0..3].* = velocity_sum;
    velocity_prev_err[0..3].* = velocity_error;
    control_ctx.pose_sum_err = pose_sum_err;
    control_ctx.pose_prev_err = pose_prev_err;
    control_ctx.velocity_sum_err = velocity_sum_err;
    control_ctx.velocity_prev_err = velocity_prev_err;

    return @select(f32, command.velocity_ok, cascade_force, position_force);
}

fn CoverMissingForce(control_ctx: anytype, force: Vector3) CoverageResult {
    const coverage = coverForce(
        control_ctx.force_directions,
        control_ctx.moment_directions,
        force,
        control_ctx.rotation_limit,
        control_ctx.camera_forward,
    );
    return .{
        .force = coverage.force,
        .desired_tilt = if (coverage.tilt) |tilt|
            tilt.axis * @as(math.Vector3f, @splat(tilt.angle))
        else
            zero3,
    };
}

fn ApplyTilt(
    control_ctx: anytype,
    perception: *const perception_mod.PerceptionContext,
    command: BodyCommand,
    coverage: CoverageResult,
) TiltResult {
    const dt = perception.delta_time;
    if (dt > 0) {
        const tilt_step: f32 = @floatCast(0.8 * dt);
        const tilt_delta = coverage.desired_tilt - control_ctx.tilt_correction;
        const tilt_delta_len = math.length3f(tilt_delta);
        control_ctx.tilt_correction = if (tilt_delta_len <= tilt_step or tilt_delta_len <= 1e-6)
            coverage.desired_tilt
        else
            control_ctx.tilt_correction + tilt_delta * @as(math.Vector3f, @splat(tilt_step / tilt_delta_len));
    }

    const rotation_ok = @select(bool, command.attitude_ok, command.attitude_ok, command.ibvs_ok);
    var attitude_error = command.rotation;
    const tilt_len = math.length3f(control_ctx.tilt_correction);
    if (tilt_len > 1e-4) {
        const tilt_q = math.forwardRotation(control_ctx.tilt_correction, tilt_len) catch math.identity;
        const rotation_len = math.length3f(command.rotation);
        const error_q = if (rotation_len > 1e-9)
            math.forwardRotation(command.rotation, rotation_len) catch math.identity
        else
            math.identity;
        attitude_error = math.quaternionToRotationVector(math.quaternionMul(error_q, tilt_q));
    }
    attitude_error = @select(f32, rotation_ok, attitude_error, zero3);

    var force = control_ctx.force_directions.alongThrust(coverage.force);
    if (math.length3f(attitude_error) > control_ctx.odometry.rotation_gate) {
        force[0] = 0;
        force[1] = 0;
    }
    return .{ .force = force, .attitude_error = attitude_error };
}

fn AttitudeControl(
    control_ctx: anytype,
    perception: *const perception_mod.PerceptionContext,
    attitude_error: Vector3,
) Vector3 {
    const moments = control_ctx.moment_directions;
    const odom = control_ctx.odometry;
    const vel = control_ctx.velocity_pid;
    const dt = perception.delta_time;
    const dt_v: math.Vector3f = @splat(if (dt > 0) @as(f32, @floatCast(dt)) else 0);

    const attitude_kp = @shuffle(f32, odom.kp, undefined, angular_lanes);
    const rate_kp = @shuffle(f32, vel.kp, undefined, angular_lanes);
    const rate_ki = @shuffle(f32, vel.ki, undefined, angular_lanes);
    const rate_kd = @shuffle(f32, vel.kd, undefined, angular_lanes);
    const max_rate = @shuffle(f32, vel.max_velocity, undefined, angular_lanes);

    const rate_setpoint = @max(@min(control_ctx.target_angular_velocity + attitude_kp * attitude_error, max_rate), -max_rate);
    const rate_error = rate_setpoint - perception.estimated_angular_velocity;
    const rate_prev = @shuffle(f32, control_ctx.velocity_prev_err, undefined, angular_lanes);
    const rate_sum = @shuffle(f32, control_ctx.velocity_sum_err, undefined, angular_lanes) + moments.alongThrust(rate_error) * dt_v;
    const rate_rate: math.Vector3f = if (dt > 0) (rate_error - rate_prev) / dt_v else zero3;

    var pose_sum_err: [context.DOF6]f32 = control_ctx.pose_sum_err;
    var pose_prev_err: [context.DOF6]f32 = control_ctx.pose_prev_err;
    var velocity_sum_err: [context.DOF6]f32 = control_ctx.velocity_sum_err;
    var velocity_prev_err: [context.DOF6]f32 = control_ctx.velocity_prev_err;
    pose_sum_err[3..6].* = zero3;
    pose_prev_err[3..6].* = attitude_error;
    velocity_sum_err[3..6].* = rate_sum;
    velocity_prev_err[3..6].* = rate_error;
    control_ctx.pose_sum_err = pose_sum_err;
    control_ctx.pose_prev_err = pose_prev_err;
    control_ctx.velocity_sum_err = velocity_sum_err;
    control_ctx.velocity_prev_err = velocity_prev_err;

    return rate_kp * rate_error + rate_ki * rate_sum + rate_kd * rate_rate;
}

fn AllocateThrusters(control_ctx: anytype, force: Vector3, torque: Vector3) []f64 {
    const wrench: math.Vector6f = .{
        force[0],  force[1],  force[2],
        torque[0], torque[1], torque[2],
    };
    return tamToThrusters(&control_ctx.tam, wrench, control_ctx.thrustor_saturate, 5.0, &control_ctx.thrusters);
}

/// Body X, Y, Z, roll, pitch, yaw.
pub const interaction_output_len = 6;

pub fn tamMul(tam: []const Vector6, v: Vector6, out: []f64) []f64 {
    const result = out[0..tam.len];

    for (tam, result) |row, *r| {
        r.* = @floatCast(@reduce(.Add, row * v));
    }

    return result;
}

/// Linear map from 6-DOF command to per-thruster values: t_i = dot(tam[i], input).
/// Clamps to ±`thrustor_saturate`, then divides by `output_scale`.
/// `out` must be at least `tam.len` elements; returns `out[0..tam.len]`.
/// Mixed thruster commands; narrow to f32 only at the hardware / telemetry boundary.
pub fn tamToThrusters(
    tam: []const Vector6,
    input: Vector6,
    thrustor_saturate: f64,
    output_scale: f64,
    out: []f64,
) []f64 {
    std.debug.assert(out.len >= tam.len);
    std.debug.assert(output_scale > 0);
    const thruster_values = tamMul(tam, input, out);
    for (thruster_values) |*value| {
        value.* = std.math.clamp(value.*, -thrustor_saturate, thrustor_saturate);
        value.* /= output_scale;
    }
    return thruster_values;
}

/// Body directions this vehicle can thrust along. Position commands off these
/// directions are dropped, so an omitted axis (Proteus body X) never moves.
/// Stored as an orthonormal basis of the directions you pass in.
pub const ThrustDirections = struct {
    basis: [3]Vector3 = .{ .{ 0, 0, 0 }, .{ 0, 0, 0 }, .{ 0, 0, 0 } },
    rank: usize = 0,

    /// `directions` are body-frame thrust axes, such as sway `.{0,1,0}` and heave `.{0,0,1}`.
    /// Zero directions are ignored. A direction already covered by an earlier one is ignored
    /// when the leftover fraction of its length is below `distinct_direction_tolerance`.
    /// Use 1e-5 for ordinary f32 axis directions.
    pub fn fromBodyDirections(directions: []const Vector3, distinct_direction_tolerance: f32) math.Error!ThrustDirections {
        if (!std.math.isFinite(distinct_direction_tolerance) or distinct_direction_tolerance <= 0 or distinct_direction_tolerance >= 1)
            return error.InvalidTolerance;
        var thrust: ThrustDirections = .{};
        for (directions) |direction| {
            const n = math.length3f(direction);
            if (!std.math.isFinite(n)) return error.InvalidVector;
            if (n <= vec_eps) continue;
            var v = direction * @as(Vector3, @splat(1 / n));
            for (0..2) |_| {
                for (thrust.basis[0..thrust.rank]) |b| v -= b * @as(Vector3, @splat(math.dot3f(b, v)));
            }
            const r = math.length3f(v);
            if (r > distinct_direction_tolerance and thrust.rank < 3) {
                thrust.basis[thrust.rank] = v * @as(Vector3, @splat(1 / r));
                thrust.rank += 1;
            }
        }
        return thrust;
    }
    /// Part of a body-frame vector the thrusters can produce. The rest becomes zero.
    pub fn alongThrust(self: ThrustDirections, body: Vector3) Vector3 {
        var result: Vector3 = .{ 0, 0, 0 };
        for (self.basis[0..self.rank]) |b| result += b * @as(Vector3, @splat(math.dot3f(b, body)));
        return result;
    }

    /// Body axes the TAM actually mixes into thruster force. Each row is one thruster,
    /// columns are Fx, Fy, Fz, Mx, My, Mz. A force column whose energy is below 1e-3 of
    /// the strongest force column is unused, so a zero surge column never commands body X.
    pub fn fromTamLinearForces(rows: []const Vector6) math.Error!ThrustDirections {
        return fromColumns(rows, 0);
    }

    /// Body axes the TAM can torque about. Columns Mx, My, Mz, same energy test as `fromTamLinearForces`.
    pub fn fromTamMoments(rows: []const Vector6) math.Error!ThrustDirections {
        return fromColumns(rows, 3);
    }

    fn fromColumns(rows: []const Vector6, comptime first_column: usize) math.Error!ThrustDirections {
        const relative_tolerance: f32 = 1e-3;
        var energy: [3]f32 = .{ 0, 0, 0 };
        for (rows) |row| {
            inline for (0..3) |axis| {
                const gain = row[first_column + axis];
                if (!std.math.isFinite(gain)) return error.InvalidVector;
                energy[axis] += gain * gain;
            }
        }
        var strongest: f32 = 0;
        for (energy) |e| strongest = @max(strongest, e);
        const axis_directions = [3]Vector3{
            .{ 1, 0, 0 },
            .{ 0, 1, 0 },
            .{ 0, 0, 1 },
        };
        var directions: [3]Vector3 = undefined;
        var count: usize = 0;
        if (strongest > 0) {
            const cutoff = relative_tolerance * relative_tolerance * strongest;
            for (energy, 0..) |e, axis| {
                if (e > cutoff) {
                    directions[count] = axis_directions[axis];
                    count += 1;
                }
            }
        }
        return fromBodyDirections(directions[0..count], 1e-5);
    }
};

pub const Tilt = struct { axis: Vector3, angle: f32 };

pub const ForceCoverage = struct {
    force: Vector3,
    tilt: ?Tilt = null,
};

/// Swing one available thruster onto the part of `force` the map cannot produce.
/// `sideways = F_thruster * tan(angle)`, and `angle` stays inside `rotation_limit`.
/// A request past that is cut. A thruster force near zero cannot buy sideways force,
/// so that part is dropped and no tilt is commanded.
/// Among thrusters that can hold the tilt, the one that keeps the most sideways force wins.
pub fn coverForce(
    force_dirs: ThrustDirections,
    moment_dirs: ThrustDirections,
    force: Vector3,
    rotation_limit: Vector3,
    camera_forward: Vector3,
) ForceCoverage {
    const available = force_dirs.alongThrust(force);
    const missing = force - available;
    const missing_len = math.length3f(missing);
    if (missing_len <= vec_eps) return .{ .force = force };

    const Candidate = struct {
        axis: Vector3,
        angle: f32,
        force: Vector3,
        delivered: f32,
        alignment: f32,
    };
    var best: ?Candidate = null;
    const half_pi: f32 = std.math.pi / 2.0;
    const missing_hat = missing / @as(Vector3, @splat(missing_len));
    for (force_dirs.basis[0..force_dirs.rank]) |thrust| {
        const axis_raw = math.cross3f(thrust, missing);
        const axis_len = math.length3f(axis_raw);
        if (axis_len <= vec_eps) continue;
        const axis = axis_raw / @as(Vector3, @splat(axis_len));
        const held = moment_dirs.alongThrust(axis);
        if (math.length3f(axis - held) > 0.25) continue;
        var room: f32 = std.math.inf(f32);
        inline for (0..3) |i| {
            const component = @abs(axis[i]);
            if (component > 1e-4) room = @min(room, @abs(rotation_limit[i]) / component);
        }
        const theta_max = @min(room, half_pi - 0.05);
        if (!(theta_max > 1e-4)) continue;
        const along = math.dot3f(force, thrust);
        if (@abs(along) <= 1e-4) continue;
        const capacity = @abs(along) * @tan(theta_max);
        if (!std.math.isFinite(capacity) or capacity <= 1e-4) continue;
        const clamped = @min(missing_len, capacity);
        if (clamped <= 1e-4) continue;
        var angle = std.math.atan2(clamped, along);
        if (angle > half_pi) angle -= std.math.pi;
        if (angle < -half_pi) angle += std.math.pi;
        angle = std.math.clamp(angle, -theta_max, theta_max);
        if (@abs(angle) <= 1e-4) continue;
        const reshaped = available + missing_hat * @as(Vector3, @splat(clamped));
        const alignment = @abs(math.dot3f(axis, camera_forward));
        const take = if (best) |chosen|
            clamped > chosen.delivered + 1e-3 or (@abs(clamped - chosen.delivered) <= 1e-3 and alignment > chosen.alignment)
        else
            true;
        if (take) best = .{
            .axis = axis,
            .angle = angle,
            .force = reshaped,
            .delivered = clamped,
            .alignment = alignment,
        };
    }
    const chosen = best orelse return .{ .force = available };
    return .{ .force = chosen.force, .tilt = .{ .axis = chosen.axis, .angle = chosen.angle } };
}



pub fn control(
    control_ctx: anytype,
    perception: *const perception_mod.PerceptionContext,
    thruster_control: bool,
) !void {
    // Direct Control of the Thusters bypass Controller algoritms
    if (thruster_control) {
        control_ctx.thrusters = control_ctx.commanded_thrusters;
    } else {
        _ = controlUpdate(control_ctx, perception);
    }
}

/// Updates the controller state and writes `control_ctx.thrusters`.
pub fn controlUpdate(control_ctx: anytype, perception: *const perception_mod.PerceptionContext) []f64 {
    const ibvs = IbvsCommand(control_ctx, perception);
    const slam = SlamCommand(control_ctx, perception);
    const command = ComposeCommand(control_ctx, perception, ibvs, slam);
    const force = TranslationControl(control_ctx, perception, command);
    const coverage = CoverMissingForce(control_ctx, force);
    const tilted = ApplyTilt(control_ctx, perception, command, coverage);
    const torque = AttitudeControl(control_ctx, perception, tilted.attitude_error);
    return AllocateThrusters(control_ctx, tilted.force, torque);
}

