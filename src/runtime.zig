
const Auv = @import("Auv.zig");
const math = @import("math.zig");
const std = @import("std");

const Scalar = @import("build_options").Scalar;

pub const Access = enum {
    controllable,
    runtime,
    private,
};

pub const FieldMetadata = struct {
    access: Access,

    publish: bool = true,
};

pub const Vector3 = @Vector(3,Scalar);
pub const Vector2 = @Vector(2, Scalar);
pub const Vector6 = @Vector(6, Scalar);

pub const OdometryPid = struct {
    rotation_gate: f64,
    kp: Vector6,
    ki: Vector6,
    kd: Vector6,
};

const DOF6 = 6;
const DOF3  = 3;
const ControlContext = struct{
    seen_objects:[Auv.Frame.max_objects]Auv.Object,
    seen_objects_len: u8,
    target_position: Vector3,
    target_orientation: Vector3,
    translation : ?Vector3,

    targer_velocity: Vector3,
    target_angular_velocity: Vector3,
    derivative: ?Vector3,
    
    pose_sum_err : Vector6,
    pose_prev_err: Vector6,



    available_pose_axes :[6]bool,




    tilt_correction: Vector3,
    force_error: Vector3,
    pose_prev_timestamp_ns: ?u64,

    seen_objects2d: [Auv.Frame.max_objects]Auv.Object2d,
    seen_objects2d_len: u8,
    desired_2d_position: Vector2,
    desired_2d_object_height: Scalar,
    rotation_limit: Vector3,
    camera_forward: Vector3,

    tam: [8]Vector6,
    odometry: struct{
    rotation_gate: f64,
    kp: Vector6,
    ki: Vector6,
    kd: Vector6,
    },



    ibvs_center_deadband: f64,
    ibvs_target_height: f64,
    ibvs_interaction_cols: u8,
    ibvs_interaction: [DOF6][DOF3]f64,
    goal_dist_threshold: f64,
    thrustor_saturate: f64,


};
const Goal = struct {
    position: Vector3,
    look_at: Vector3
};
pub const MissionId = enum(u8){ 
    prequalify_coco,
    prequalify_robosub,
    teleop,
    mission_control,
    thruster_control
    };
const MissionContext = struct {
    step: []const u8,
    goal_queue_buf: [100]Goal = @splat(std.mem.zeroes(Goal)),
    queue: std.Deque(Goal) = undefined,
    mission_id : MissionId,
};


fn controlUpdate(ctx: *MissionContext, control_ctx: * ControlContext, sensor_ctx: *Auv.Frame) void{
    const body_error = ctx.bodyError();


//Stage 1: Calculate the Error based on Sensors Data
    // Stage 1.1: Calculate the Visual Error 
    const visual_error  = blk: {
        const image_metrics = math.boxMetrics(
        sensor_ctx.image_width,
        sensor_ctx.image_height,
        .{sensor_ctx.objects2d[0].top_left.x, sensor_ctx.objects2d[0].top_left.y},
        .{sensor_ctx.objects2d[0].bottom_right.x, sensor_ctx.objects2d[0].bottom_right.y}
        );
       const image_error = [3]Scalar{
        math.withinDeadband(control_ctx.desired_2d_position[0], image_metrics.cx),
        math.withinDeadband(control_ctx.desired_2d_position[1], image_metrics.cy),
        (control_ctx.desired_2d_object_height  - image_metrics.height)
       };
       const  mapped = math.mapInteraction(control_ctx.ibvs_interaction, image_error) catch{
        return null;
       };
        const current_quaternions = bc.normializedQuat(sensor_ctx.camera_pose.quat) catch return null;
        const current_yaw = math.quaternionToEuler(current)[2] + mapped[5];
        const look_q = math.clampRotationQuaternion(
            control_ctx.camera_forward,
            lookAtHeading(current_yaw),
            bc.identity,
            control_ctx.rotation_limit,
        )
    };  
    // Stage 1.2: Calcualte the  poseError
    var position_error = blk: {poseError()};// TODO
    //Stage 1.3 Calculate the Greedy Combination of Visual Data And Positional Data
    // Positional > VisualData > Default Zero value
    var final_body_error: Vector6  = inline for (0..DOF3) |i| {
        if (control_ctx.available_pose_axes[i]) {
            out[i] = position[i];
        } else if (visual) |vis| {
            out[i] = vis[i];
        } else {
            out[i] = 0;
        }
    }





    













    const timestamp_ns = ctx.frame.timestamp;
    const dt: ?f64 = if (ctx.pid_prev_timestamp_ns) |previous| blk: {
        const elapsed_ns = if (timestamp_ns >= previous) timestamp_ns - previous else 0;
        ctx.pid_prev_timestamp_ns = timestamp_ns;
        break :blk @as(f64, @floatFromInt(elapsed_ns)) * 1e-9;
    } else blk: {
        ctx.pid_prev_timestamp_ns = timestamp_ns;
        break :blk null;
    };

    const tam_len = ctx.config.tam_len;
    const tam_rows = ctx.config.tam[0..tam_len];
    const camera_forward = ctx.config.camera_forward;
    const rotation_limit = ctx.config.rotation_limit;
    const thrust_direction = bc.ThrustDirections.fromTamLinearForces(tam_rows) catch unreachable;
    const current = ctx.frame.camera_pose.quat;
    const error_body: math.Vector3f = .{ body_error[0], body_error[1], body_error[2] };
    const rot: math.Vector3f = .{ body_error[3], body_error[4], body_error[5] };
    const delta = quaternionFromRotationVector(rot);
    const current_q = bc.normalizedQuat(current) catch bc.identity;
    var target_q = bc.normalizedQuat(math.quaternionMul(current_q, delta)) catch current_q;
    const odom = ctx.config.odometry;
    var desired_tilt: math.Vector3f = .{ 0, 0, 0 };
    var force_error: math.Vector3f = .{ 0, 0, 0 };
    const moments = bc.ThrustDirections.fromTamMoments(tam_rows) catch unreachable;
    // Coverage swings a thruster onto a force component the map cannot produce.
    const translation_command: math.Vector3f = blk: {
        force_error = error_body;
        const available = thrust_direction.alongThrust(error_body);
        var force_body: math.Vector3f = .{ 0, 0, 0 };
        inline for (0..3) |i| {
            var rate: f64 = 0;
            if (dt) |t| {
                ctx.pid_sum_err[i] += available[i] * t;
                rate = (error_body[i] - ctx.pid_prev_err[i]) / t;
            }
            force_body[i] = odom.kp[i] * error_body[i] + odom.ki[i] * ctx.pid_sum_err[i] + odom.kd[i] * rate;
            ctx.pid_prev_err[i] = error_body[i];
        }
        const coverage = bc.coverForce(thrust_direction, moments, force_body, rotation_limit, camera_forward);
        if (coverage.tilt) |tilt| desired_tilt = tilt.axis * @as(math.Vector3f, @splat(tilt.angle));
        break :blk coverage.force;
    };
    // The tilt follows the reshaped force. Slew it so the attitude loop does not see a step.
    const tilt_step = if (dt) |t| 0.8 * t else 0;
    ctx.tilt_correction = slew3(ctx.tilt_correction, desired_tilt, tilt_step);
    const tilt_len = math.length3f(ctx.tilt_correction);
    if (tilt_len > 1e-4) {
        const tilt_q = bc.forwardRotation(ctx.tilt_correction, tilt_len) catch bc.identity;
        target_q = bc.normalizedQuat(math.quaternionMul(target_q, tilt_q)) catch target_q;
    }
    var attitude_error = bc.attitudeError(current_q, target_q) catch math.Vector3f{ 0, 0, 0 };
    const attitude_axis = [3]bool{ ctx.frame.attitude_ok.x, ctx.frame.attitude_ok.y, ctx.frame.attitude_ok.z };
    inline for (0..3) |i| {
        if (!attitude_axis[i]) attitude_error[i] = 0;
    }
    const translation_body: math.Vector3f = blk: {
        var force = thrust_direction.alongThrust(translation_command);
        if (math.length3f(attitude_error) > odom.rotation_gate) {
            force[0] = 0;
            force[1] = 0;
            //we doing zero out force[2] beause we always want to maintain the z axis.
        }
        break :blk force;
    };
    ctx.force_error = force_error;

    var rotation: math.Vector3f = .{ 0, 0, 0 };
    inline for (0..3) |i| {
        const lane = i + 3;
        if (attitude_axis[i]) {
            var rate: f64 = 0;
            if (dt) |t| {
                rate = (attitude_error[i] - ctx.pid_prev_err[lane]) / t;
                ctx.pid_sum_err[lane] += attitude_error[i] * t;
            }
            ctx.pid_prev_err[lane] = attitude_error[i];
            rotation[i] = odom.kp[lane] * attitude_error[i] + odom.ki[lane] * ctx.pid_sum_err[lane] + odom.kd[lane] * rate;
        } else {
            ctx.pid_sum_err[lane] = 0;
            ctx.pid_prev_err[lane] = 0;
        }
    }
    const input: math.Vector6f = .{
        translation_body[0], translation_body[1], translation_body[2],
        rotation[0],         rotation[1],         rotation[2],
    };
    var thruster_math: [MissionConfig.thruster_count]f64 = undefined;
    _ = math.tamToThrusters(
        tam_rows,
        input,
        ctx.config.thrustor_saturate,
        5.0,
        thruster_math[0..tam_len],
    );
    for (thruster_math[0..tam_len], thruster_buffer[0..tam_len]) |value, *out| out.* = @floatCast(value);
    telemetry_frame.clear_screen = ctx.config.clear_print_stuff;
    telemetry_frame.has_dt = dt != null;
    telemetry_frame.dt = MissionIO.telemetryFloat(dt orelse 0);
    telemetry_frame.kp = MissionIO.telemetryVec6(odom.kp);
    telemetry_frame.ki = MissionIO.telemetryVec6(odom.ki);
    telemetry_frame.kd = MissionIO.telemetryVec6(odom.kd);
    var telemetry_tam: [MissionConfig.thruster_count][MissionConfig.tam_cols]f32 = @splat(@splat(0));
    for (ctx.config.tam[0..tam_len], 0..) |row, index| {
        telemetry_tam[index] = MissionIO.telemetryVec6(row);
    }
    telemetry_frame.tam = telemetry_tam;
    telemetry_frame.tam_len = @intCast(tam_len);
    telemetry_frame.control_pose = MissionIO.telemetryVec6(math.poseTo6f(ctx.frame.camera_pose));
    telemetry_frame.translation_error = MissionIO.telemetryVec3(error_body);
    telemetry_frame.target_orientation = MissionIO.telemetryQuat(ctx.target_orientation);
    telemetry_frame.target_quaternion = MissionIO.telemetryQuat(target_q);
    telemetry_frame.attitude_error = MissionIO.telemetryVec3(attitude_error);
    telemetry_frame.rotation_limit = MissionIO.telemetryVec3(rotation_limit);
    telemetry_frame.input = MissionIO.telemetryVec6(input);
    return thruster_buffer[0..tam_len];
}


pub fn init() void{

}

pub fn SuperLoop() void {

    while(true){

        try io.receiveControls(&context , &config);
        try io.receiveSensorFrames(&context, &config);
        try controlUpdate(&context, &config);

        try io.publish(&context, &config);

    }

}