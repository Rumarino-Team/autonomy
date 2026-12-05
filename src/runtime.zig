
const Auv = @import("Auv.zig");
const math = @import("math.zig");
const std = @import("std");
const bc = @import("BodyControl.zig");
const IO = @import("IoInterface.zig");

pub const Vector3 = math.Vector3f; // Position and rotation
pub const Vector2 = math.Vector2f; // 2d image points
pub const Vector4 = math.Quaternionf; // Quaternions
pub const Vector6 = math.Vector6f; // Odometry pose







const IMUFrame = struct {
    accel: Vector3,
    gyro: Vector3,
    imu_quat: Vector4,
};

const CameraFrame = struct {
    buff: []u8,
};

const SensorContext = struct {
    imu_frame: IMUFrame,
    camera_frame: CameraFrame,
    pub const io = .{
        .imu_frame = IO.Access.runtime,
    };
};

const PerceptionContext = struct {
    persistent_objects_array: [Auv.Frame.max_objects]Auv.Object,
    seen_objects_len: u8, // TODO: Can we replace this with a slice?
    persistent_2d_objects_array: [Auv.Frame.max_objects]Auv.Object2d,
    seen_objects2d_len: u8,
    pub const io = .{
        .persistent_objects_array = IO.Access.runtime,
        .seen_objects_len = IO.Access.runtime,
        .persistent_2d_objects_array = IO.Access.runtime,
        .seen_objects2d_len = IO.Access.runtime,
    };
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
    desired_2d_object_height: f64,
    rotation_limit: Vector3,
    camera_forward: Vector3,

    tam: [8]Vector6,
    tam_len: u8,
    odometry: OdometryPid,



    ibvs_center_deadband: f64,
    ibvs_target_height: f64,
    ibvs_interaction_cols: u8,
    ibvs_interaction: [DOF6][DOF3]f64,
    goal_dist_threshold: f64,
    thrustor_saturate: f64,
    thrusters: [8]f64,

    pub const io = .{
        .target_position = IO.Access.controllable,
        .target_orientation = IO.Access.controllable,
        .desired_2d_position = IO.Access.controllable,
        .desired_2d_object_height = IO.Access.controllable,
        .available_pose_axes = IO.Access.controllable,
        .odometry = IO.Access.controllable,
        .force_error = IO.Access.runtime,
        .thrusters = IO.Access.runtime,
    };
};

const Goal = struct {
    position: Vector3,
    look_at: Vector3,
};

pub const MissionId = enum(u8) {
    prequalify_coco,
    prequalify_robosub,
    teleop,
    mission_control,
    thruster_control,
};

const MissionContext = struct {
    step: []const u8,
    goal_queue_buf: [100]Goal = @splat(std.mem.zeroes(Goal)),
    queue: std.Deque(Goal) = undefined,
    mission_id: MissionId,
    pub const io = .{
        .mission_id = IO.Access.controllable,
    };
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

fn slew3(current: Vector3, desired: Vector3, max_step: f64) Vector3 {
    if (max_step <= 0) return current;
    const delta = desired - current;
    const len = math.length3f(delta);
    if (len <= max_step or len <= 1e-6) return desired;
    return current + delta / @as(Vector3, @splat(len / max_step));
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

const thruster_count = 8;

const ControlUpdate = struct {
    wrench: Vector6,
    thrusters: [thruster_count]f64,
    thruster_len: u8,
};

pub fn controlUpdate(control_ctx: *ControlContext, sensor_ctx: *Auv.Frame) ControlUpdate {
    // Body translation from pose or vision. Orientation stays one quaternion.
    const current = bc.normalizedQuat(sensor_ctx.camera_pose.quat) catch bc.identity;
    const visual = visualCommand(control_ctx, sensor_ctx, current);
    const pose = poseCommand(control_ctx, sensor_ctx, current);

    // Pose translation wins per axis. The merged quaternion is pose, else visual, else current.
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

    // Elapsed time for the derivative, the integral, and the tilt slew. The first frame has none.
    const timestamp_ns = sensor_ctx.timestamp;
    const dt: ?f64 = if (control_ctx.pose_prev_timestamp_ns) |previous| blk: {
        const elapsed_ns = if (timestamp_ns >= previous) timestamp_ns - previous else 0;
        control_ctx.pose_prev_timestamp_ns = timestamp_ns;
        break :blk @as(f64, @floatFromInt(elapsed_ns)) * 1e-9;
    } else blk: {
        control_ctx.pose_prev_timestamp_ns = timestamp_ns;
        break :blk null;
    };

    // Axes the active TAM rows can actually force and torque.
    const tam_len: usize = @min(@as(usize, control_ctx.tam_len), control_ctx.tam.len);
    const tam_rows = control_ctx.tam[0..tam_len];
    const thrust_direction = bc.ThrustDirections.fromTamLinearForces(tam_rows) catch unreachable;
    const moments = bc.ThrustDirections.fromTamMoments(tam_rows) catch unreachable;
    const odom = control_ctx.odometry;

    // Force PID on the body translation. The integral only accumulates error the thrusters can produce.
    control_ctx.force_error = translation;
    const translation_command: Vector3 = blk: {
        const available = thrust_direction.alongThrust(translation);
        var force_body: Vector3 = .{ 0, 0, 0 };
        inline for (0..DOF3) |i| {
            var rate: f64 = 0;
            if (dt) |t| {
                control_ctx.pose_sum_err[i] += available[i] * t;
                rate = (translation[i] - control_ctx.pose_prev_err[i]) / t;
            }
            force_body[i] = odom.kp[i] * translation[i] + odom.ki[i] * control_ctx.pose_sum_err[i] + odom.kd[i] * rate;
            control_ctx.pose_prev_err[i] = translation[i];
        }
        // coverForce reshapes that force and asks for a tilt when a component has no thruster.
        const coverage = bc.coverForce(
            thrust_direction,
            moments,
            force_body,
            control_ctx.rotation_limit,
            control_ctx.camera_forward,
        );
        var desired_tilt: Vector3 = .{ 0, 0, 0 };
        if (coverage.tilt) |tilt| desired_tilt = tilt.axis * @as(Vector3, @splat(tilt.angle));
        // Slew tilt_correction so the attitude loop does not see a step. No dt means hold.
        const tilt_step = if (dt) |t| 0.8 * t else 0;
        control_ctx.tilt_correction = slew3(control_ctx.tilt_correction, desired_tilt, tilt_step);
        break :blk coverage.force;
    };

    // Multiply the slewed tilt onto the merged quaternion, then take the attitude error once.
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

    // Drop Fx and Fy when the attitude error is past the rotation gate. Keep Fz.
    var force = thrust_direction.alongThrust(translation_command);
    if (math.length3f(attitude_error) > odom.rotation_gate) {
        force[0] = 0;
        force[1] = 0;
    }

    // Attitude PID. A failed attitude axis resets its integrator. The wrench is the gated force plus these torques.
    var rotation: Vector3 = .{ 0, 0, 0 };
    inline for (0..DOF3) |i| {
        const lane = i + 3;
        if (attitude_axis[i]) {
            var rate: f64 = 0;
            if (dt) |t| {
                rate = (attitude_error[i] - control_ctx.pose_prev_err[lane]) / t;
                control_ctx.pose_sum_err[lane] += attitude_error[i] * t;
            }
            control_ctx.pose_prev_err[lane] = attitude_error[i];
            rotation[i] = odom.kp[lane] * attitude_error[i] + odom.ki[lane] * control_ctx.pose_sum_err[lane] + odom.kd[lane] * rate;
        } else {
            control_ctx.pose_sum_err[lane] = 0;
            control_ctx.pose_prev_err[lane] = 0;
        }
    }
    const wrench: Vector6 = .{
        force[0], force[1], force[2],
        rotation[0], rotation[1], rotation[2],
    };
    // Each active TAM row dots with the wrench, then saturates and scales.
    var thrusters: [thruster_count]f64 = @splat(0);
    _ = math.tamToThrusters(tam_rows, wrench, control_ctx.thrustor_saturate, 5.0, thrusters[0..tam_len]);
    control_ctx.thrusters = thrusters;
    return .{
        .wrench = wrench,
        .thrusters = thrusters,
        .thruster_len = @intCast(tam_len),
    };
}



fn perceptionProcessing(sensor_ctx: *SensorContext, perception_ctx: *PerceptionContext)void {

    // Implement the transformation and computation of data 
    // to have the sensors data and convert them to high level perception data

}

fn NetworkControl(devices: Devices, mission_ctx: *MissionContext,
control_ctx: *ControlContext
) void{
    // Get the data from an endpoint and update the data of the context 
}


fn NetworkPublish(devices: Devices){
    // Publish the data to an sending endpoint
}


fn ReceiveSensorFrames()


pub const Devices = struct {

    front_camera: Camera(V4L2Driver),
    bottom_camera: Camera(V4L2Driver),

    arduino: Endpoint(
        SerialChannel,
        RoboticsProtocol,
        ActuatorCommand,
        SensorData,
        BinaryCodec,
    ),

    telemetry: Endpoint(
        UdpChannel,
        TelemetryProtocol,
        TelemetryData,
        ViewerCommand,
        BinaryCodec,
    ),
};


pub const DeviceOperation = union(enum) {
    standard: std.Io.Operation,

    spi_transfer: SpiTransfer,
    i2c_transfer: I2cTransfer,

    camera_acquire: CameraAcquire,
    camera_release: CameraRelease,

    gpio_read: GpioRead,
    gpio_write: GpioWrite,

    dma_transfer: DmaTransfer,
};

var controller_context : ControlContext = undefined;
var sensor_context : Auv.Frame = undefined;
var mission_context : MissionContext = undefined;



pub fn init() void{
//TODO initialize all the contexts
}



pub fn SuperLoop() void {

    while(true){

        try NetworkControl(&context , &config);
        try receiveSensorFrames(&context, &config);
        try perceptionProcessing(&context, );
        try controlUpdate(controller_context, sensor_context);
        try NetworkPublish(&context, &config);

    }

}


comptime {
    _ = IO.Schema(.{ .Data = SensorContext, .selection = .runtime }, .tx);
    _ = IO.Schema(.{ .Data = SensorContext, .selection = .runtime }, .rx);
    _ = IO.Schema(.{ .Data = PerceptionContext, .selection = .runtime }, .tx);
    _ = IO.Schema(.{ .Data = PerceptionContext, .selection = .runtime }, .rx);
    _ = IO.Schema(.{ .Data = ControlContext, .selection = .published }, .tx);
    _ = IO.Schema(.{ .Data = ControlContext, .selection = .controllable }, .rx);
    _ = IO.Schema(.{ .Data = MissionContext, .selection = .controllable }, .tx);
    _ = IO.Schema(.{ .Data = MissionContext, .selection = .controllable }, .rx);
}