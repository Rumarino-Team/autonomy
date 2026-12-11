//! AUV runtime using the simplified concrete Linux drivers.
//! State and packet buffers are explicitly allocated by the application.
//! UDP sends choose borrowing or snapshots at compile time. Serial progress,
//! when used by a physical-device application, belongs to SerialDriver.
//! This simulator runtime does not open a physical actuator or sensor link.
const Auv = @import("Auv.zig");
const Camera = @import("Camera.zig");
const ComputerVision = @import("ComputerVision.zig");
const math = @import("math.zig");
const std = @import("std");
const bc = @import("BodyControl.zig");
const IO = @import("IoInterface.zig");
const drivers = @import("LinuxDrivers.zig");
const C = @import("Context.zig");

const Vector3 = C.Vector3;
const Vector4 = C.Vector4;
const Vector6 = C.Vector6;
const DOF3 = C.DOF3;
const thruster_count = C.thruster_count;
const headless = false;

const simulator_enabled = @import("build_options").simulator;
const SimSession = if (simulator_enabled) @import("simulator/Session.zig") else StubSession;

const StubSession = struct {
    pub fn setThrusters(_: *@This(), _: *const [thruster_count]f32) !void {
        return error.SimulatorNotBuilt;
    }
    pub fn advanceSimulation(_: *@This()) !void {
        return error.SimulatorNotBuilt;
    }
    pub fn fillCameraSample(_: *@This(), _: *Camera.Sample) !void {
        return error.SimulatorNotBuilt;
    }
};

/// Body-frame translation toward a target, plus the orientation to hold.
const BodyCommand = struct {
    translation: Vector3,
    orientation: Vector4,
};

fn slew3(current: Vector3, desired: Vector3, max_step: f64) Vector3 {
    if (max_step <= 0) return current;
    const delta = desired - current;
    const len = math.length3f(delta);
    if (len <= max_step or len <= 1e-6) return desired;
    return current + delta / @as(Vector3, @splat(len / max_step));
}

/// Visual translation and the look quaternion. Image roll and pitch are applied once, in the tangent space.
/// Null when the frame has no box or the interaction matrix does not match the image error.
fn visualCommand(control_ctx: *const C.ControlContext, sensor_ctx: *const Auv.Frame, current: Vector4) ?BodyCommand {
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
    var interaction_rows: [C.DOF6][]const f64 = undefined;
    const cols: usize = @min(control_ctx.ibvs_interaction_cols, DOF3);
    for (&interaction_rows, &control_ctx.ibvs_interaction) |*row, interaction_row| {
        row.* = interaction_row[0..cols];
    }
    const mapped = math.mapInteraction(interaction_rows[0..], &image_error) catch return null;
    // World direction of body +Y at a level heading. Yaw 0 looks along +Y.
    const yaw = math.quaternionToEuler(current)[2] + mapped[5];
    const look_q = bc.lookWithinLimits(
        control_ctx.camera_forward,
        .{ -@sin(yaw), @cos(yaw), 0 },
        bc.identity,
        control_ctx.rotation_limit,
    ) catch return null;
    var rot = bc.attitudeError(current, look_q) catch return null;
    rot[0] += mapped[3];
    rot[1] += mapped[4];
    const angle = math.length3f(rot);
    const delta_q = if (angle <= 1e-6) bc.identity else bc.forwardRotation(rot, angle) catch bc.identity;
    const orientation = bc.normalizedQuat(math.quaternionMul(current, delta_q)) catch current;
    return .{
        .translation = .{ mapped[0], mapped[1], mapped[2] },
        .orientation = orientation,
    };
}

/// Masked body translation toward `target_position`, and the stored target quaternion.
fn poseCommand(control_ctx: *const C.ControlContext, sensor_ctx: *const Auv.Frame, current: Vector4) BodyCommand {
    var world = bc.positionError(sensor_ctx.camera_pose.pos, control_ctx.target_position) catch Vector3{ 0, 0, 0 };
    inline for (0..DOF3) |i| {
        if (!control_ctx.available_pose_axes[i]) world[i] = 0;
    }
    return .{
        .translation = math.quaternionRotate(math.quaternionConjugate(current), world),
        .orientation = control_ctx.target_orientation,
    };
}

/// Updates the controller state and writes `control_ctx.thrusters`.
pub fn controlUpdate(control_ctx: *C.ControlContext, sensor_ctx: *Auv.Frame) void {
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
    const dt: ?f64 = if (control_ctx.pose_prev_timestamp_ns) |previous|
        if (timestamp_ns > previous) @as(f64, @floatFromInt(timestamp_ns - previous)) * 1e-9 else null
    else
        null;
    control_ctx.pose_prev_timestamp_ns = timestamp_ns;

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
        force[0],    force[1],    force[2],
        rotation[0], rotation[1], rotation[2],
    };
    // Each active TAM row dots with the wrench, then saturates and scales.
    var thrusters: [thruster_count]f64 = @splat(0);
    _ = math.tamToThrusters(tam_rows, wrench, control_ctx.thrustor_saturate, 5.0, thrusters[0..tam_len]);
    control_ctx.thrusters = thrusters;
}

pub const Context = struct {
    perception: C.PerceptionContext,
    control: C.ControlContext,
    mission: C.MissionContext,
    visualizer: C.VisualizerContext,
};

pub const Protocol = IO.RoboticsProtocol;

pub const Peers = struct {
    control: drivers.UdpPeer,
    mission: drivers.UdpPeer,
    perception: drivers.UdpPeer,

    pub fn open(io: std.Io, host: []const u8, side: enum { vehicle, viewer }) !Peers {
        const local: u16 = if (side == .vehicle) 7101 else 7111;
        const remote: u16 = if (side == .vehicle) 7111 else 7101;
        const control_peer = try drivers.udpOpenPeer(io, host, local, remote);
        errdefer control_peer.socket.close(io);
        const mission = try drivers.udpOpenPeer(io, host, local + 1, remote + 1);
        errdefer mission.socket.close(io);
        return .{ .control = control_peer, .mission = mission, .perception = try drivers.udpOpenPeer(io, host, local + 2, remote + 2) };
    }

    pub fn close(self: *const Peers, io: std.Io) void {
        self.control.socket.close(io);
        self.mission.socket.close(io);
        self.perception.socket.close(io);
    }
};

// One schema per logical message. The same schema serves either direction.
pub const ControlPublish = IO.Schema(C.ControlContext, null);
pub const ControlCommand = IO.Schema(C.ControlContext, C.Access.controllable);
pub const MissionPublish = IO.Schema(C.MissionContext, null);
pub const MissionCommand = IO.Schema(C.MissionContext, C.Access.controllable);
pub const Perception = IO.Schema(C.PerceptionContext, null);

pub const PresentFn = *const fn (*State, *anyopaque) anyerror!void;

/// Draws the frame after it is published.
pub const Presenter = struct {
    call: PresentFn,
    ctx: *anyopaque,
};

/// Concrete simulator, UDP and display resources. UDP packet storage lives in
/// `CommunicationState`. A physical serial device can be composed separately
/// using drivers.SerialDriver with its caller-owned buffers.
pub const Devices = struct {
    simulator: ?*SimSession = null,
    camera: Camera.Device = .{},
    peers: ?Peers = null,
    /// Absent when the process is headless.
    presenter: ?Presenter = null,
};

/// Explicit UDP byte buffers and communication counters.
/// A zero-length TX buffer is valid when udpSend can borrow the whole payload.
/// UDP has no persistent partial-transfer state.
pub const CommunicationState = struct {
    control_tx: [drivers.udpBufferSize(Protocol, ControlPublish)]u8 = undefined,
    control_rx: [IO.packetSize(Protocol, ControlCommand)]u8 = undefined,
    mission_rx: [IO.packetSize(Protocol, MissionCommand)]u8 = undefined,
    mission_tx: [drivers.udpBufferSize(Protocol, MissionPublish)]u8 = undefined,
    perception_tx: [drivers.udpBufferSize(Protocol, Perception)]u8 = undefined,
    rejected_commands: u64 = 0,
    command_io_errors: u64 = 0,
    telemetry_drops: u64 = 0,
    telemetry_errors: u64 = 0,
};

pub const State = struct {
    io: std.Io,
    allocator: std.mem.Allocator,
    devices: Devices,
    communication: CommunicationState,
    context: Context,
    vision: ComputerVision.State,
    camera_sample: Camera.Sample = .{},
    /// Latest perception frame. Control reads it after `receiveSensorFrames`.
    frame: Auv.Frame,
};

pub fn init(io: std.Io, allocator: std.mem.Allocator) !State {
    return .{
        .io = io,
        .allocator = allocator,
        .devices = .{},
        .communication = .{},
        .context = std.mem.zeroes(Context),
        .vision = try ComputerVision.State.init(allocator),
        .frame = std.mem.zeroes(Auv.Frame),
    };
}

pub fn deinit(state: *State) void {
    state.devices.camera.deinit(state.allocator);
    state.vision.deinit();
}

/// Structural validation is performed by the schema; these checks reject nonfinite
/// values and out-of-range manual thrust before changing live application state.
fn finite(comptime T: type, value: T) bool {
    return switch (@typeInfo(T)) {
        .float => std.math.isFinite(value),
        .array => |a| blk: {
            for (value) |v| if (!finite(a.child, v)) return false;
            break :blk true;
        },
        .vector => |v| blk: {
            inline for (0..v.len) |i| if (!finite(v.child, value[i])) return false;
            break :blk true;
        },
        .optional => |o| if (value) |v| finite(o.child, v) else true,
        .@"struct" => |info| blk: {
            inline for (info.field_names, info.field_types) |name, F| {
                if (!finite(F, @field(value, name))) return false;
            }
            break :blk true;
        },
        else => true,
    };
}

pub fn validManualThrusters(values: [thruster_count]f64) bool {
    for (values) |v| if (!std.math.isFinite(v) or v < -1 or v > 1) return false;
    return true;
}

pub fn validTranslation(value: ?Vector3) bool {
    return finite(?Vector3, value);
}

pub fn validOrientation(value: Vector4) bool {
    if (!finite(Vector4, value)) return false;
    // Reject zero or unnormalizable quaternions without imposing an exact unit norm.
    _ = bc.normalizedQuat(value) catch return false;
    return true;
}

pub fn validOdometry(value: C.OdometryPid) bool {
    return finite(C.OdometryPid, value) and value.rotation_gate >= 0;
}

pub fn validMissionRequest(value: C.MissionRequest) bool {
    return finite(C.MissionRequest, value);
}

fn validateControlCommand(_: *const C.ControlContext, payload: []const u8) !void {
    const S = ControlCommand;
    if (!finite(Vector3, try S.readField("target_position", payload))) return error.InvalidControlCommand;
    if (!validOrientation(try S.readField("target_orientation", payload))) return error.InvalidControlCommand;
    if (!validTranslation(try S.readField("translation", payload))) return error.InvalidControlCommand;
    if (!finite(C.Vector2, try S.readField("desired_2d_position", payload))) return error.InvalidControlCommand;
    if (!std.math.isFinite(try S.readField("desired_2d_object_height", payload))) return error.InvalidControlCommand;
    if (!validOdometry(try S.readField("odometry", payload))) return error.InvalidControlCommand;
    if (!validManualThrusters(try S.readField("commanded_thrusters", payload))) return error.InvalidControlCommand;
}

fn validateMissionCommand(_: *const C.MissionContext, payload: []const u8) !void {
    const S = MissionCommand;
    if (!validMissionRequest(try S.readField("request", payload))) return error.InvalidMissionRequest;
}

/// One receive attempt per configured peer, preserving the original tick order.
/// Use the raw datagram receive operation here rather than udpReceive: the
/// command validator must run BEFORE any live fields are committed.
/// Sender address checking is only filtering, not authentication/replay protection.
fn receiveCommand(state: *State, peer: drivers.UdpPeer, comptime S: type, destination: *S.Data, buffer: []u8, comptime validator: anytype) !void {
    const message = drivers.udpTryReceive(state.io, peer.socket, buffer) catch |err| {
        if (@as(anyerror, err) == error.Canceled) return err;
        if (@as(anyerror, err) == error.BufferTooSmall) {
            state.communication.rejected_commands +|= 1;
        } else {
            state.communication.command_io_errors +|= 1;
        }
        return;
    } orelse return;
    if (!message.from.eql(&peer.destination)) {
        state.communication.rejected_commands +|= 1;
        return;
    }
    IO.decodePacketIntoChecked(Protocol, S, message.data, destination, validator) catch {
        state.communication.rejected_commands +|= 1;
    };
}

fn receiveCommands(state: *State) !void {
    const peers = state.devices.peers orelse return;
    try receiveCommand(state, peers.control, ControlCommand, &state.context.control, &state.communication.control_rx, validateControlCommand);
    try receiveCommand(state, peers.mission, MissionCommand, &state.context.mission, &state.communication.mission_rx, validateMissionCommand);
}

fn receiveSensorFrames(state: *State) !void {
    if (state.devices.simulator) |session| {
        var command: [thruster_count]f32 = @splat(0);
        for (state.context.control.thrusters, &command) |value, *out| out.* = @floatCast(value);
        try session.setThrusters(&command);
        try session.advanceSimulation();
        state.devices.camera.backend = .simulator;
        state.devices.camera.simulator = session;
    }
    try state.devices.camera.getFrame(state.io, &state.camera_sample);
    try state.vision.update(&state.camera_sample, &state.frame);
}

fn rememberById(comptime T: type, stored: []T, len: *u8, incoming: T) void {
    const count: usize = @min(@as(usize, len.*), stored.len);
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
        if (!validManualThrusters(state.context.control.commanded_thrusters)) {
            state.context.control.thrusters = @splat(0);
            return error.InvalidThrusterOutput;
        }
        state.context.control.thrusters = state.context.control.commanded_thrusters;
        return;
    }
    controlUpdate(&state.context.control, &state.frame);
    // Do not assume the controller's physical output range here; the concrete
    // actuator driver must enforce its own range and watchdog.
    if (!finite([thruster_count]f64, state.context.control.thrusters)) {
        state.context.control.thrusters = @splat(0);
        return error.InvalidThrusterOutput;
    }
}

fn publishPicture(state: *State) void {
    const frame = &state.frame;
    const control_ctx = &state.context.control;
    control_ctx.camera_pose = frame.camera_pose;
    control_ctx.position_ok = frame.position_ok;
    control_ctx.attitude_ok = frame.attitude_ok;
    control_ctx.depth = frame.pressure_depth;
    control_ctx.depth_ok = frame.pressure_depth_ok;
}

/// Send a single optional telemetry datagram. The driver selects borrowing or
/// snapshot encoding; this runtime only supplies source memory and storage.
/// Optional viewer traffic must never abort the control loop on network errors.
fn publishDatagram(state: *State, peer: drivers.UdpPeer, comptime S: type, source: *const S.Data, buffer: []u8) void {
    drivers.udpSend(peer.socket, &peer.destination, Protocol, S, source, buffer) catch |err| {
        if (err == error.WouldBlock) {
            state.communication.telemetry_drops +|= 1;
        } else {
            state.communication.telemetry_errors +|= 1;
        }
    };
}

fn publishTelemetry(state: *State) !void {
    publishPicture(state);

    if (state.devices.peers) |peers| {
        publishDatagram(state, peers.control, ControlPublish, &state.context.control, &state.communication.control_tx);
        publishDatagram(state, peers.mission, MissionPublish, &state.context.mission, &state.communication.mission_tx);
        publishDatagram(state, peers.perception, Perception, &state.context.perception, &state.communication.perception_tx);
    }
    if (state.devices.presenter) |presenter| try presenter.call(state, presenter.ctx);
}

/// One explicit application iteration. No hidden communication tasks.
pub fn tick(state: *State) !void {
    try receiveCommands(state);
    try receiveSensorFrames(state);
    try perceptionProcessing(state);
    try control(state);
    try publishTelemetry(state);
    if(!headless){
        try visualized(state);

    }
}
