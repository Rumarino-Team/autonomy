
const Auv = @import("Auv.zig");
const math = @import("math.zig");
const std = @import("std");
const bc = @import("BodyControl.zig");
const IO = @import("IoInterface.zig");

const simulator_enabled = @import("build_options").simulator;
const SimSession = if (simulator_enabled) @import("simulator/Session.zig") else StubSession;

const StubSession = struct {
    pub fn setThrusters(_: *@This(), _: *const [thruster_count]f32) !void {
        return error.SimulatorNotBuilt;
    }
    pub fn nextFrame(_: *@This(), _: *Auv.Frame) !void {
        return error.SimulatorNotBuilt;
    }
};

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

pub const PerceptionContext = struct {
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

pub const ControlContext = struct {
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
    /// Written by a peer. Copied onto `thrusters` while the mission is `thruster_control`.
    commanded_thrusters: [8]f64,
    thrusters: [8]f64,
    /// Copied from the sensor frame each publish so a peer can draw the vehicle.
    camera_pose: math.Pose,
    position_ok: Auv.AxisOk,
    attitude_ok: Auv.AxisOk,
    depth: f64,
    depth_ok: bool,

    pub const io = .{
        .target_position = IO.Access.controllable,
        .target_orientation = IO.Access.controllable,
        .translation = IO.Access.controllable,
        .desired_2d_position = IO.Access.controllable,
        .desired_2d_object_height = IO.Access.controllable,
        .available_pose_axes = IO.Access.controllable,
        .odometry = IO.Access.controllable,
        .commanded_thrusters = IO.Access.controllable,
        .force_error = IO.Access.runtime,
        .tam_len = IO.Access.runtime,
        .thrusters = IO.Access.runtime,
        .camera_pose = IO.Access.runtime,
        .position_ok = IO.Access.runtime,
        .attitude_ok = IO.Access.runtime,
        .depth = IO.Access.runtime,
        .depth_ok = IO.Access.runtime,
    };
};

pub const Goal = struct {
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

pub const MissionKind = enum(u8) {
    point,
    object,
};

pub const MissionManeuver = enum(u8) {
    move,
    pass,
    circle,
};

/// One operator request. No `io` of its own, so the mission endpoint carries it as a single field.
pub const MissionRequest = struct {
    kind: MissionKind,
    maneuver: MissionManeuver,
    position: Vector3,
    look_direction: Vector3,
    object_class: u8,
    pending: bool,
};

pub const step_text_len = 64;
pub const goal_snapshot_len = 100;

pub const MissionContext = struct {
    step: []const u8,
    goal_queue_buf: [goal_snapshot_len]Goal = @splat(std.mem.zeroes(Goal)),
    queue: std.Deque(Goal) = undefined,
    mission_id: MissionId,
    request: MissionRequest,
    /// Published copy of `step` and `queue`. The deque stays the mission's queue.
    step_text: [step_text_len]u8 = @splat(0),
    step_len: u8 = 0,
    goals: [goal_snapshot_len]Goal = @splat(std.mem.zeroes(Goal)),
    goals_len: u8 = 0,
    pub const io = .{
        .mission_id = IO.Access.controllable,
        .request = IO.Access.controllable,
        .step_text = IO.Access.runtime,
        .step_len = IO.Access.runtime,
        .goals = IO.Access.runtime,
        .goals_len = IO.Access.runtime,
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

    // A commanded body translation replaces pose and vision. Otherwise pose wins per axis.
    var translation: Vector3 = .{ 0, 0, 0 };
    if (control_ctx.translation) |command| {
        translation = command;
    } else {
        inline for (0..DOF3) |i| {
            if (control_ctx.available_pose_axes[i]) {
                translation[i] = pose.translation[i];
            } else if (visual) |command| {
                translation[i] = command.translation[i];
            }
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



pub const Context = struct {
    sensor: SensorContext,
    perception: PerceptionContext,
    control: ControlContext,
    mission: MissionContext,
};

const Protocol = IO.RoboticsProtocol;

fn packetCapacity(comptime tx: type, comptime rx: type) usize {
    const tx_bytes: usize = tx.encoded_size;
    const rx_bytes: usize = rx.encoded_size;
    const payload = if (tx_bytes > rx_bytes) tx_bytes else rx_bytes;
    return Protocol.header_size + payload + Protocol.trailer_size;
}

const control_tx = IO.Schema(.{ .Data = ControlContext, .selection = .published }, .tx);
const control_rx = IO.Schema(.{ .Data = ControlContext, .selection = .controllable }, .rx);
pub const control_packet_capacity = packetCapacity(control_tx, control_rx);
pub const ControlChannel = IO.LocalChannel(control_packet_capacity);
/// Vehicle side. Publishes control and receives the controllable fields.
pub const ControlEndpoint = IO.Endpoint(IO.AnyChannel, Protocol,
    .{ .Data = ControlContext, .selection = .published },
    .{ .Data = ControlContext, .selection = .controllable });
/// Laptop side. The published fields are an unannotated struct so the schema matches.
pub const PublishedControl = struct {
    target_position: Vector3,
    target_orientation: Vector4,
    translation: ?Vector3,
    available_pose_axes: [6]bool,
    force_error: Vector3,
    desired_2d_position: Vector2,
    desired_2d_object_height: f64,
    tam_len: u8,
    odometry: OdometryPid,
    commanded_thrusters: [8]f64,
    thrusters: [8]f64,
    camera_pose: math.Pose,
    position_ok: Auv.AxisOk,
    attitude_ok: Auv.AxisOk,
    depth: f64,
    depth_ok: bool,
};

pub const PublishedMission = struct {
    mission_id: MissionId,
    request: MissionRequest,
    step_text: [step_text_len]u8,
    step_len: u8,
    goals: [goal_snapshot_len]Goal,
    goals_len: u8,
};
pub const PeerControlEndpoint = IO.Endpoint(IO.AnyChannel, Protocol,
    .{ .Data = ControlContext, .selection = .controllable },
    .{ .Data = PublishedControl });
/// Vehicle binds these. The viewer binds the matching `viewer_*` port and sends here.
pub const PeerPorts = struct {
    pub const control: u16 = 7101;
    pub const mission: u16 = 7102;
    pub const perception: u16 = 7103;
    pub const viewer_control: u16 = 7111;
    pub const viewer_mission: u16 = 7112;
    pub const viewer_perception: u16 = 7113;
};

const mission_tx = IO.Schema(.{ .Data = MissionContext, .selection = .published }, .tx);
const mission_rx = IO.Schema(.{ .Data = MissionContext, .selection = .controllable }, .rx);
pub const mission_packet_capacity = packetCapacity(mission_tx, mission_rx);
pub const MissionChannel = IO.LocalChannel(mission_packet_capacity);
/// Vehicle side. Publishes the mission picture and receives operator commands.
pub const MissionEndpoint = IO.Endpoint(IO.AnyChannel, Protocol,
    .{ .Data = MissionContext, .selection = .published },
    .{ .Data = MissionContext, .selection = .controllable });
/// Laptop side. Sends commands and receives the published mission picture.
pub const PeerMissionEndpoint = IO.Endpoint(IO.AnyChannel, Protocol,
    .{ .Data = MissionContext, .selection = .controllable },
    .{ .Data = PublishedMission });

const perception_schema = IO.Schema(.{ .Data = PerceptionContext, .selection = .runtime }, .tx);
pub const perception_packet_capacity = packetCapacity(perception_schema, perception_schema);
pub const PerceptionChannel = IO.LocalChannel(perception_packet_capacity);
pub const PerceptionEndpoint = IO.Endpoint(IO.AnyChannel, Protocol,
    .{ .Data = PerceptionContext, .selection = .runtime },
    .{ .Data = PerceptionContext, .selection = .runtime });

pub const PresentFn = *const fn (*State, *anyopaque) anyerror!void;

pub const Devices = struct {
    simulator: ?*SimSession = null,
    control: ?*ControlEndpoint = null,
    mission: ?*MissionEndpoint = null,
    perception: ?*PerceptionEndpoint = null,
    /// Draws the frame after it is published. Absent when the process is headless.
    present: ?PresentFn = null,
    present_ctx: ?*anyopaque = null,
};

pub const State = struct {
    io: std.Io,
    devices: Devices,
    context: Context,
    /// Latest sensor frame. Perception and control read it after `receiveSensorFrames`.
    frame: Auv.Frame,
};

pub fn init(io: std.Io) State {
    var state: State = .{
        .io = io,
        .devices = .{},
        .context = std.mem.zeroes(Context),
        .frame = std.mem.zeroes(Auv.Frame),
    };
    state.context.mission.step = "";
    state.context.mission.queue = .initBuffer(&state.context.mission.goal_queue_buf);
    return state;
}

fn networkControl(state: *State) !void {
    if (state.devices.control) |endpoint| {
        _ = try endpoint.receiveInto(state.io, &state.context.control);
    }
    if (state.devices.mission) |endpoint| {
        _ = try endpoint.receiveInto(state.io, &state.context.mission);
    }
}

fn receiveSensorFrames(state: *State) !void {
    if (state.devices.simulator) |session| {
        var command: [thruster_count]f32 = @splat(0);
        for (state.context.control.thrusters, &command) |value, *out| out.* = @floatCast(value);
        try session.setThrusters(&command);
        try session.nextFrame(&state.frame);
    }
    const frame = &state.frame;
    state.context.sensor.imu_frame = .{
        .accel = frame.accel,
        .gyro = frame.gyro,
        .imu_quat = frame.imu_quat,
    };
}

fn rememberById(comptime T: type, stored: []T, len: *u8, incoming: T) void {
    const count: usize = len.*;
    for (stored[0..count]) |*seen| {
        if (seen.id == incoming.id) {
            seen.* = incoming;
            return;
        }
    }
    if (count < stored.len) {
        stored[count] = incoming;
        len.* += 1;
    }
}

fn perceptionProcessing(state: *State) !void {
    const frame = &state.frame;
    const perception = &state.context.perception;
    const objects_len = @min(@as(usize, frame.objects_len), frame.objects.len);
    const boxes_len = @min(@as(usize, frame.objects2d_len), frame.objects2d.len);
    for (frame.objects[0..objects_len]) |object| {
        rememberById(Auv.Object, &perception.persistent_objects_array, &perception.seen_objects_len, object);
    }
    for (frame.objects2d[0..boxes_len]) |object| {
        rememberById(Auv.Object2d, &perception.persistent_2d_objects_array, &perception.seen_objects2d_len, object);
    }
}

fn control(state: *State) !void {
    if (state.context.mission.mission_id == .thruster_control) {
        state.context.control.thrusters = state.context.control.commanded_thrusters;
        return;
    }
    _ = controlUpdate(&state.context.control, &state.frame);
}

fn publish(endpoint: anytype, io: std.Io, source: anytype) !void {
    endpoint.send(io, source) catch |err| switch (err) {
        error.WouldBlock => {},
        else => return err,
    };
}

fn publishPicture(state: *State) void {
    const frame = &state.frame;
    const control_ctx = &state.context.control;
    control_ctx.camera_pose = frame.camera_pose;
    control_ctx.position_ok = frame.position_ok;
    control_ctx.attitude_ok = frame.attitude_ok;
    control_ctx.depth = frame.pressure_depth;
    control_ctx.depth_ok = frame.pressure_depth_ok;

    const mission = &state.context.mission;
    const step_len = @min(mission.step.len, mission.step_text.len);
    @memset(mission.step_text[step_len..], 0);
    @memcpy(mission.step_text[0..step_len], mission.step[0..step_len]);
    mission.step_len = @intCast(step_len);
    const goal_count = @min(mission.queue.len, mission.goals.len);
    mission.goals_len = @intCast(goal_count);
    for (0..goal_count) |index| mission.goals[index] = mission.queue.at(index);
}

fn networkPublish(state: *State) !void {
    publishPicture(state);
    if (state.devices.control) |endpoint| try publish(endpoint, state.io, &state.context.control);
    if (state.devices.mission) |endpoint| try publish(endpoint, state.io, &state.context.mission);
    if (state.devices.perception) |endpoint| try publish(endpoint, state.io, &state.context.perception);
    if (state.devices.present) |present| {
        if (state.devices.present_ctx) |ctx| try present(state, ctx);
    }
}

pub fn tick(state: *State) !void {
    try networkControl(state);
    try receiveSensorFrames(state);
    try perceptionProcessing(state);
    try control(state);
    try networkPublish(state);
}

pub fn exampleMission(state: *State) !void {
    while (true) try tick(state);
}

test "tick keeps seen objects and thrusts toward the target" {
    var state = init(std.testing.io);
    state.frame.accel = .{ 1, 2, 3 };
    state.frame.gyro = .{ 4, 5, 6 };
    state.frame.imu_quat = .{ 0, 0, 0, 1 };
    state.frame.camera_pose = .{ .pos = .{ 0, 0, 0 }, .quat = .{ 0, 0, 0, 1 } };
    state.frame.attitude_ok = .{ .x = true, .y = true, .z = true };
    state.frame.objects_len = 1;
    state.frame.objects[0] = .{
        .bbox = .{
            .pose = .{ .pos = .{ 2, 0, 0 }, .quat = .{ 0, 0, 0, 1 } },
            .size = .{ 1, 1, 1 },
        },
        .id = 4,
        .cls = 2,
    };
    state.context.control.target_position = .{ 1, 0, 0 };
    state.context.control.target_orientation = .{ 0, 0, 0, 1 };
    state.context.control.available_pose_axes[0] = true;
    state.context.control.camera_forward = .{ 0, 1, 0 };
    state.context.control.rotation_limit = .{ 1, 1, 1 };
    state.context.control.thrustor_saturate = 5;
    state.context.control.odometry = .{
        .rotation_gate = 1,
        .kp = .{ 1, 1, 1, 0, 0, 0 },
        .ki = .{ 0, 0, 0, 0, 0, 0 },
        .kd = .{ 0, 0, 0, 0, 0, 0 },
    };
    state.context.control.tam[0] = .{ 1, 0, 0, 0, 0, 0 };
    state.context.control.tam_len = 1;
    state.context.mission.mission_id = .teleop;

    try tick(&state);
    try std.testing.expectEqual(Vector3{ 1, 2, 3 }, state.context.sensor.imu_frame.accel);
    try std.testing.expectEqual(Vector3{ 4, 5, 6 }, state.context.sensor.imu_frame.gyro);
    try std.testing.expectEqual(@as(u8, 1), state.context.perception.seen_objects_len);
    try std.testing.expectEqual(@as(u32, 4), state.context.perception.persistent_objects_array[0].id);

    state.frame.objects[0].bbox.pose.pos = .{ 3, 0, 0 };
    try tick(&state);
    try std.testing.expectEqual(@as(u8, 1), state.context.perception.seen_objects_len);
    try std.testing.expectEqual(Vector3{ 3, 0, 0 }, state.context.perception.persistent_objects_array[0].bbox.pose.pos);
    try std.testing.expect(state.context.control.thrusters[0] > 0);
}

test "local channel commits teleop and publishes thrust" {
    var to_peer: IO.PacketSlot(control_packet_capacity) = .{};
    var to_robot: IO.PacketSlot(control_packet_capacity) = .{};
    var robot_channel: ControlChannel = .{ .tx = &to_peer, .rx = &to_robot };
    var peer_channel: ControlChannel = .{ .tx = &to_robot, .rx = &to_peer };
    var robot = ControlEndpoint.init(IO.AnyChannel.init(&robot_channel));
    var peer = PeerControlEndpoint.init(IO.AnyChannel.init(&peer_channel));

    var mission_to_peer: IO.PacketSlot(mission_packet_capacity) = .{};
    var mission_to_robot: IO.PacketSlot(mission_packet_capacity) = .{};
    var mission_robot_channel: MissionChannel = .{ .tx = &mission_to_peer, .rx = &mission_to_robot };
    var mission_peer_channel: MissionChannel = .{ .tx = &mission_to_robot, .rx = &mission_to_peer };
    var mission_robot = MissionEndpoint.init(IO.AnyChannel.init(&mission_robot_channel));
    var mission_peer = PeerMissionEndpoint.init(IO.AnyChannel.init(&mission_peer_channel));

    var state = init(std.testing.io);
    state.devices.control = &robot;
    state.devices.mission = &mission_robot;
    state.frame.camera_pose = .{ .pos = .{ 0, 0, 0 }, .quat = .{ 0, 0, 0, 1 } };
    state.frame.attitude_ok = .{ .x = true, .y = true, .z = true };
    state.context.control.camera_forward = .{ 0, 1, 0 };
    state.context.control.rotation_limit = .{ 1, 1, 1 };
    state.context.control.thrustor_saturate = 5;
    state.context.control.tam[0] = .{ 1, 0, 0, 0, 0, 0 };
    state.context.control.tam_len = 1;

    var command = std.mem.zeroes(ControlContext);
    command.translation = .{ 1, 0, 0 };
    command.target_orientation = .{ 0, 0, 0, 1 };
    command.odometry = .{
        .rotation_gate = 1,
        .kp = .{ 1, 1, 1, 0, 0, 0 },
        .ki = .{ 0, 0, 0, 0, 0, 0 },
        .kd = .{ 0, 0, 0, 0, 0, 0 },
    };
    try peer.send(state.io, &command);

    var mission_command = std.mem.zeroes(MissionContext);
    mission_command.mission_id = .teleop;
    mission_command.request = .{
        .kind = .point,
        .maneuver = .move,
        .position = .{ 1, 2, 3 },
        .look_direction = .{ 0, 1, 0 },
        .object_class = 4,
        .pending = true,
    };
    try mission_peer.send(state.io, &mission_command);

    try tick(&state);
    try std.testing.expectEqual(Vector3{ 1, 0, 0 }, state.context.control.translation.?);
    try std.testing.expectEqual(Vector4{ 0, 0, 0, 1 }, state.context.control.target_orientation);
    try std.testing.expect(state.context.mission.request.pending);
    try std.testing.expectEqual(Vector3{ 1, 2, 3 }, state.context.mission.request.position);
    try std.testing.expectEqual(MissionId.teleop, state.context.mission.mission_id);

    var published = std.mem.zeroes(PublishedControl);
    try std.testing.expect(try peer.receiveInto(state.io, &published));
    try std.testing.expectEqual(Vector3{ 1, 0, 0 }, published.force_error);
    try std.testing.expect(published.thrusters[0] > 0);
}

test "thruster control keeps the commanded outputs" {
    var state = init(std.testing.io);
    state.context.mission.mission_id = .thruster_control;
    state.context.control.commanded_thrusters[0] = 0.5;
    try tick(&state);
    try std.testing.expectEqual(@as(f64, 0.5), state.context.control.thrusters[0]);
}

comptime {
    _ = IO.Schema(.{ .Data = SensorContext, .selection = .runtime }, .tx);
    _ = IO.Schema(.{ .Data = SensorContext, .selection = .runtime }, .rx);
    _ = IO.Schema(.{ .Data = PerceptionContext, .selection = .runtime }, .tx);
    _ = IO.Schema(.{ .Data = PerceptionContext, .selection = .runtime }, .rx);
    _ = IO.Schema(.{ .Data = ControlContext, .selection = .published }, .tx);
    _ = IO.Schema(.{ .Data = ControlContext, .selection = .controllable }, .rx);
    _ = IO.Schema(.{ .Data = MissionContext, .selection = .published }, .tx);
    _ = IO.Schema(.{ .Data = MissionContext, .selection = .controllable }, .rx);
}