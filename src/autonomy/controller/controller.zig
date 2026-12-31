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

pub const Ibvs_vector =  struct {
    cx: f64,
    cy: f64,
    height: f64, 
};

/// Body-frame translation toward a target, plus the orientation to hold.
const BodyCommand = struct {
    translation: Vector3,
    orientation: Vector4,
    velocity:   Vector3,
    angular_velocity: Vector3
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
        force_directions: math.ThrustDirections,
        moment_directions: math.ThrustDirections,
        ibvs_interaction: [ControlVariables][context.IBVSDOF]f64,
        goal_dist_threshold: f64,
        thrustor_saturate: f64,
        /// Written by a peer. Copied onto `thrusters` while the mission is `thruster_control`.
        commanded_thrusters: [thruster_count]f64,
        thrusters: [thruster_count]f64,
    };
}




const zero3: math.Vector3f = @splat(0);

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

    // VisualCommand
    //VECTORIZATION OF THE DATA
    const desired: math.Quaternionf = .{ //TODO this is not a quaternion but is a f32 simd vector we need to change the type
        control_ctx.target_ibvs_camera_vector.cx,
        control_ctx.target_ibvs_camera_vector.cy,
        control_ctx.target_ibvs_camera_vector.height,
        0,
    };
    const measured: math.Quaternionf = .{ //TODO same thing
        control_ctx.current_ibvs_state.cx,
        control_ctx.current_ibvs_state.cy,
        control_ctx.current_ibvs_state.height,
        0,
    };
    const deadband: math.Quaternionf = .{ //TODO: Same Thing
        control_ctx.ibvs_center_deadband,
        control_ctx.ibvs_center_deadband,
        -1,
        0,
    };
    const err = desired - measured;
    const image_error = @select(f64, @abs(err) <= deadband, @as(math.Quaternionf, @splat(0)), err);
    //
    const ibvs_err: [context.IBVSDOF]f64 = .{ image_error[0], image_error[1], image_error[2] };
    var ibvs_rows: [math.interaction_output_len][]const f64 = undefined;
    inline for (0..math.interaction_output_len) |i| {
        ibvs_rows[i] = control_ctx.ibvs_interaction[i][0..context.IBVSDOF];
    }
    const mapped = math.mapInteraction(&ibvs_rows, &ibvs_err) catch unreachable;

    //CONTINUE THE VISUAL COMMAND FUNCTION
    // IBVS body command from the interaction map: X Y Z roll pitch yaw
    const ibvs_translation: math.Vector3f = .{ mapped[0], mapped[1], mapped[2] };
    const ibvs_rotation: math.Vector3f = .{ mapped[3], mapped[4], mapped[5] };
    const ibvs_ok: context.AxisOk = @splat(perception.seen_objects_len > 0);

    // SLAM tracking error, body frame
    const world_to_body = math.quaternionConjugate(perception.estimated_attitude);
    const slam_translation = math.quaternionRotate(world_to_body, control_ctx.target_position - perception.estimated_position);
    const slam_rotation = math.quaternionToRotationVector(math.quaternionMul(world_to_body, control_ctx.target_orientation));
    const target_velocity_body = math.quaternionRotate(world_to_body, control_ctx.target_velocity);
    const estimated_velocity_body = math.quaternionRotate(world_to_body, perception.estimated_velocity);
    const position_ok = perception.position_ok;
    const attitude_ok = perception.attitude_ok;

    // Direct translation command
    const direct_ok: context.AxisOk = @splat(control_ctx.direct_controlled_translation != null);
    const direct_translation = control_ctx.direct_controlled_translation orelse zero3;

    // Greedy per-axis composition, highest priority first: direct > SLAM > IBVS > 0
    const translation = @select(f64, direct_ok, direct_translation,
        @select(f64, position_ok, slam_translation,
        @select(f64, ibvs_ok, ibvs_translation, zero3)));
    const rotation = @select(f64, attitude_ok, slam_rotation,
        @select(f64, ibvs_ok, ibvs_rotation, zero3));
    // SLAM axes have a measured velocity; direct and IBVS axes do not.
    const velocity_ok = @select(bool, direct_ok, @as(context.AxisOk, @splat(false)), position_ok);

    const thrust_direction = control_ctx.force_directions;
    const moments = control_ctx.moment_directions;
    const odom = control_ctx.odometry;
    const vel = control_ctx.velocity_pid;
    // Zero on the first frame: no integral, no derivative.
    const dt = perception.delta_time;
    const dt_v: math.Vector3f = @splat(if (dt > 0) dt else 0);
    const linear_lanes = [3]i32{ 0, 1, 2 };
    const angular_lanes = [3]i32{ 3, 4, 5 };

    // Translation. Axes with a measured velocity run the cascade: odometry.kp turns position error into a
    // velocity setpoint around target_velocity, and velocity_pid turns the velocity error into force.
    // Axes without one keep the position PID straight to force. Integrals only accumulate what the thrusters can produce.
    control_ctx.force_error = translation;
    const translation_pid_result: math.Vector3f = blk: {
        const position_kp = @shuffle(f64, odom.kp, undefined, linear_lanes);
        const position_ki = @shuffle(f64, odom.ki, undefined, linear_lanes);
        const position_kd = @shuffle(f64, odom.kd, undefined, linear_lanes);
        const velocity_kp = @shuffle(f64, vel.kp, undefined, linear_lanes);
        const velocity_ki = @shuffle(f64, vel.ki, undefined, linear_lanes);
        const velocity_kd = @shuffle(f64, vel.kd, undefined, linear_lanes);
        const max_velocity = @shuffle(f64, vel.max_velocity, undefined, linear_lanes);

        // Cascade
        const velocity_setpoint = @max(@min(target_velocity_body + position_kp * translation, max_velocity), -max_velocity);
        const velocity_error = @select(f64, velocity_ok, velocity_setpoint - estimated_velocity_body, zero3);
        const velocity_prev = @shuffle(f64, control_ctx.velocity_prev_err, undefined, linear_lanes);
        const velocity_sum = @select(f64, velocity_ok,
            @shuffle(f64, control_ctx.velocity_sum_err, undefined, linear_lanes) + thrust_direction.alongThrust(velocity_error) * dt_v,
            zero3);
        const velocity_rate: math.Vector3f = if (dt > 0) (velocity_error - velocity_prev) / dt_v else zero3;
        const cascade_force = velocity_kp * velocity_error + velocity_ki * velocity_sum + velocity_kd * velocity_rate;

        // Position PID for axes without velocity
        const position_prev = @shuffle(f64, control_ctx.pose_prev_err, undefined, linear_lanes);
        const position_sum = @select(f64, velocity_ok,
            zero3,
            @shuffle(f64, control_ctx.pose_sum_err, undefined, linear_lanes) + thrust_direction.alongThrust(translation) * dt_v);
        const position_rate: math.Vector3f = if (dt > 0) (translation - position_prev) / dt_v else zero3;
        const position_force = position_kp * translation + position_ki * position_sum + position_kd * position_rate;

        var pose_sum_err: [context.DOF6]f64 = control_ctx.pose_sum_err;
        var pose_prev_err: [context.DOF6]f64 = control_ctx.pose_prev_err;
        var velocity_sum_err: [context.DOF6]f64 = control_ctx.velocity_sum_err;
        var velocity_prev_err: [context.DOF6]f64 = control_ctx.velocity_prev_err;
        pose_sum_err[0..3].* = position_sum;
        pose_prev_err[0..3].* = translation;
        velocity_sum_err[0..3].* = velocity_sum;
        velocity_prev_err[0..3].* = velocity_error;
        control_ctx.pose_sum_err = pose_sum_err;
        control_ctx.pose_prev_err = pose_prev_err;
        control_ctx.velocity_sum_err = velocity_sum_err;
        control_ctx.velocity_prev_err = velocity_prev_err;

        break :blk @select(f64, velocity_ok, cascade_force, position_force);
    };

    // coverForce reshapes the PID force and asks for a tilt when a component has no thruster.
    const coverage = math.coverForce(
        thrust_direction,
        moments,
        translation_pid_result,
        control_ctx.rotation_limit,
        control_ctx.camera_forward,
    );
    const desired_tilt: math.Vector3f = if (coverage.tilt) |tilt|
        tilt.axis * @as(math.Vector3f, @splat(tilt.angle))
    else
        zero3;

    // Slew tilt_correction at 0.8 rad/s so the attitude loop does not see a step. No dt means hold.
    if (dt > 0) {
        const tilt_step = 0.8 * dt;
        const tilt_delta = desired_tilt - control_ctx.tilt_correction;
        const tilt_delta_len = math.length3f(tilt_delta);
        control_ctx.tilt_correction = if (tilt_delta_len <= tilt_step or tilt_delta_len <= 1e-6)
            desired_tilt
        else
            control_ctx.tilt_correction + tilt_delta * @as(math.Vector3f, @splat(tilt_step / tilt_delta_len));
    }

    // Compose the slewed tilt onto the attitude error: q_err' = q_err * q_tilt, both body frame.
    const rotation_ok = @select(bool, attitude_ok, attitude_ok, ibvs_ok);
    var attitude_error = rotation;
    const tilt_len = math.length3f(control_ctx.tilt_correction);
    if (tilt_len > 1e-4) {
        const tilt_q = math.forwardRotation(control_ctx.tilt_correction, tilt_len) catch math.identity;
        const rotation_len = math.length3f(rotation);
        const error_q = if (rotation_len > 1e-9)
            math.forwardRotation(rotation, rotation_len) catch math.identity
        else
            math.identity;
        attitude_error = math.quaternionToRotationVector(math.quaternionMul(error_q, tilt_q));
    }
    attitude_error = @select(f64, rotation_ok, attitude_error, zero3);

    // Drop Fx and Fy when the attitude error is past the rotation gate. Keep Fz.
    var force = thrust_direction.alongThrust(coverage.force);
    if (math.length3f(attitude_error) > odom.rotation_gate) {
        force[0] = 0;
        force[1] = 0;
    }//TODO : WE WILL NEED TO DELETE THIS WHEN WE IMPLEMENT THE PATH FOLLOWING TRAJECTORY based on BodyCommands

    // Attitude cascade. odometry.kp turns attitude error into an angular-rate setpoint around
    // target_angular_velocity; velocity_pid turns the rate error into torque. The gyro always
    // measures rate, so the inner loop runs on every axis and still damps axes without attitude.
    const rotation_command: math.Vector3f = blk: {
        const attitude_kp = @shuffle(f64, odom.kp, undefined, angular_lanes);
        const rate_kp = @shuffle(f64, vel.kp, undefined, angular_lanes);
        const rate_ki = @shuffle(f64, vel.ki, undefined, angular_lanes);
        const rate_kd = @shuffle(f64, vel.kd, undefined, angular_lanes);
        const max_rate = @shuffle(f64, vel.max_velocity, undefined, angular_lanes);

        const rate_setpoint = @max(@min(control_ctx.target_angular_velocity + attitude_kp * attitude_error, max_rate), -max_rate);
        const rate_error = rate_setpoint - perception.estimated_angular_velocity;
        const rate_prev = @shuffle(f64, control_ctx.velocity_prev_err, undefined, angular_lanes);
        const rate_sum = @shuffle(f64, control_ctx.velocity_sum_err, undefined, angular_lanes) + moments.alongThrust(rate_error) * dt_v;
        const rate_rate: math.Vector3f = if (dt > 0) (rate_error - rate_prev) / dt_v else zero3;

        var pose_sum_err: [context.DOF6]f64 = control_ctx.pose_sum_err;
        var pose_prev_err: [context.DOF6]f64 = control_ctx.pose_prev_err;
        var velocity_sum_err: [context.DOF6]f64 = control_ctx.velocity_sum_err;
        var velocity_prev_err: [context.DOF6]f64 = control_ctx.velocity_prev_err;
        pose_sum_err[3..6].* = zero3;
        pose_prev_err[3..6].* = attitude_error;
        velocity_sum_err[3..6].* = rate_sum;
        velocity_prev_err[3..6].* = rate_error;
        control_ctx.pose_sum_err = pose_sum_err;
        control_ctx.pose_prev_err = pose_prev_err;
        control_ctx.velocity_sum_err = velocity_sum_err;
        control_ctx.velocity_prev_err = velocity_prev_err;

        break :blk rate_kp * rate_error + rate_ki * rate_sum + rate_kd * rate_rate;
    };

    // Body wrench to thrusters: each TAM row dots with the wrench, then saturates and scales.
    const wrench: math.Vector6f = .{
        force[0],            force[1],            force[2],
        rotation_command[0], rotation_command[1], rotation_command[2],
    };
    return math.tamToThrusters(&control_ctx.tam, wrench, control_ctx.thrustor_saturate, 5.0, &control_ctx.thrusters);
}