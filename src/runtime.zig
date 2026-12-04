
const Auv = @import("Auv.zig");
const math = @import("math.zig");
const std = @import("std");
const bc = @import("BodyControl.zig");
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

pub const Vector3 = @Vector(3,Scalar); // Position and Rotation
pub const Vector2 = @Vector(2, Scalar);// 2d Image Points
pub const Vector4 = @Vector(4, Scalar);// Quaternions
pub const Vector6 = @Vector(6, Scalar);// Odometry Pose







pub const Point2u = extern struct {
    x: u32,
    y: u32,
};


const Object2d = struct{
    top_left: Point2u,
    bottom_right : Point2u,
    id: u32,
    cls: u8
};

const IMUFrame = struct{
    accel: Vector3,
    gyro: Vector3,
    imu_quat: Vector4,
};




const PerceptionContext: struct {
    persistent_objects_array: [Auv.Frame.max_objects]Auv.Object,  
    seen_objects_len: u8, // TODO: Can we replace this with a slice?
    persistent_2d_objects_array:[Auv.Frame.max_objects]Auv.Object2d,
    seen_objects2d_len: u8,
};

pub const OdometryPid = struct {
    rotation_gate: f64,
    kp: Vector6,
    ki: Vector6,
    kd: Vector6,
};

const DOF6 = 6;
const DOF3  = 3;
const ControlContext = struct{
    target_position: Vector3,
    target_orientation: Vector4,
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


/// Body-frame translation toward a target, plus the orientation to hold.
const BodyCommand = struct {
    translation: Vector3,
    orientation: Vector4,
};

/// World direction of body +Y at a level heading. Yaw 0 looks along +Y.
fn lookAtHeading(heading: f64) Vector3 {
    return .{ -@sin(heading), @cos(heading), 0 };
}

fn quaternionFromRotationVector(rot: Vector3) Vector4 {
    const angle = math.length3f(rot);
    if (angle <= 1e-6) return bc.identity;
    return bc.forwardRotation(rot, angle) catch bc.identity;
}

/// Visual translation and the look quaternion. Image roll and pitch are applied once, in the tangent space.
/// Null when the frame has no box or the interaction matrix does not match the image error.
fn visualCommand(control_ctx: *const ControlContext, sensor_ctx: *const Auv.Frame, current: Vector4) ?BodyCommand {
    if (sensor_ctx.objects2d_len == 0) return null;
    const object = sensor_ctx.objects2d[0];
    const image_metrics = math.boxMetrics(
        sensor_ctx.image_width,
        sensor_ctx.image_height,
        .{ object.top_left.x, object.top_left.y },
        .{ object.bottom_right.x, object.bottom_right.y },
    );
    const image_error = [3]f64{
        math.withinDeadband(control_ctx.desired_2d_position[0] - image_metrics.cx, control_ctx.ibvs_center_deadband),
        math.withinDeadband(control_ctx.desired_2d_position[1] - image_metrics.cy, control_ctx.ibvs_center_deadband),
        control_ctx.desired_2d_object_height - image_metrics.height,
    };
    var interaction_rows: [DOF6][]const f64 = undefined;
    const cols: usize = @min(control_ctx.ibvs_interaction_cols, DOF3);
    for (&interaction_rows, &control_ctx.ibvs_interaction) |*row, interaction_row| {
        row.* = interaction_row[0..cols];
    }
    const mapped = math.mapInteraction(interaction_rows[0..], &image_error) catch return null;
    const yaw = math.quaternionToEuler(current)[2] + mapped[5];
    const look_q = bc.lookWithinLimits(
        control_ctx.camera_forward,
        lookAtHeading(yaw),
        bc.identity,
        control_ctx.rotation_limit,
    ) catch return null;
    var rot = bc.attitudeError(current, look_q) catch return null;
    rot[0] += mapped[3];
    rot[1] += mapped[4];
    const orientation = bc.normalizedQuat(math.quaternionMul(current, quaternionFromRotationVector(rot))) catch current;
    return .{
        .translation = .{ mapped[0], mapped[1], mapped[2] },
        .orientation = orientation,
    };
}

/// Masked body translation toward `target_position`, and the stored target quaternion.
fn poseCommand(control_ctx: *const ControlContext, sensor_ctx: *const Auv.Frame, current: Vector4) BodyCommand {
    var world = bc.positionError(sensor_ctx.camera_pose.pos, control_ctx.target_position) catch Vector3{ 0, 0, 0 };
    inline for (0..DOF3) |i| {
        if (!control_ctx.available_pose_axes[i]) world[i] = 0;
    }
    return .{
        .translation = math.quaternionRotate(math.quaternionConjugate(current), world),
        .orientation = control_ctx.target_orientation,
    };
}

const ControlUpdate = struct {
    translation: Vector3,
    attitude_error: Vector3,
};

fn controlUpdate(ctx: *MissionContext, control_ctx: *ControlContext, sensor_ctx: *Auv.Frame) ControlUpdate {
    _ = ctx;
    // Stage 1: translation error and one target quaternion.
    const current = bc.normalizedQuat(sensor_ctx.camera_pose.quat) catch bc.identity;
    const visual = visualCommand(control_ctx, sensor_ctx, current);
    const pose = poseCommand(control_ctx, sensor_ctx, current);

    // Pose translation wins per axis. Orientation is one quaternion: pose, else visual, else the current attitude.
    var translation: Vector3 = .{ 0, 0, 0 };
    inline for (0..DOF3) |i| {
        if (control_ctx.available_pose_axes[i]) {
            translation[i] = pose.translation[i];
        } else if (visual) |command| {
            translation[i] = command.translation[i];
        }
    }
    const pose_attitude = control_ctx.available_pose_axes[3] or control_ctx.available_pose_axes[4] or control_ctx.available_pose_axes[5];
    const orientation = if (pose_attitude)
        pose.orientation
    else if (visual) |command|
        command.orientation
    else
        current;

    // Stage 2: tilt that quaternion, then take the attitude error once.
    var target_q = bc.normalizedQuat(orientation) catch current;
    const tilt_len = math.length3f(control_ctx.tilt_correction);
    if (tilt_len > 1e-4) {
        const tilt_q = bc.forwardRotation(control_ctx.tilt_correction, tilt_len) catch bc.identity;
        target_q = bc.normalizedQuat(math.quaternionMul(target_q, tilt_q)) catch target_q;
    }
    var attitude_error = bc.attitudeError(current, target_q) catch Vector3{ 0, 0, 0 };
    const attitude_axis = [3]bool{
        sensor_ctx.attitude_ok.x,
        sensor_ctx.attitude_ok.y,
        sensor_ctx.attitude_ok.z,
    };
    inline for (0..DOF3) |i| {
        if (!attitude_axis[i]) attitude_error[i] = 0;
    }

    // Stage 3: TAM maps `translation` and `attitude_error` to thrusters.
    // TODO: thrust coverage updates tilt_correction before the multiply above.
    return .{ .translation = translation, .attitude_error = attitude_error };
}

fn perceptionProcessing()void {

}

var controller_context : ControlContext = undefined;
var sensor_context : Auv.Frame = undefined;
var mission_context : MissionContext = undefined;
pub fn init() void{
//TODO initialize all the contexts
}


pub fn Runtime(comptime Platform: type) type{
    return struct{
        platform: Platform,


        fn SuperLoop() void{
            while(true){
                try io.receiveControls(&context , &config);
                try io.receiveSensorFrames(&context, &config);
                try perceptionProcessing(&context)
                try controlUpdate(*mission_context,controller_context, sensor_context);
                try io.publish(&context, &config);

    }


        }

    }
}


pub fn SuperLoop() void {

    while(true){

        try io.receiveControls(&context , &config);
        try io.receiveSensorFrames(&context, &config);
        try perceptionProcessing(&context)
        try controlUpdate(*mission_context,controller_context, sensor_context);

        try io.publish(&context, &config);

    }

}