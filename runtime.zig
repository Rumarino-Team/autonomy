//! In-memory example of a device superloop.
//! Run: zig run runtime.zig
//! Tests: zig test IOInterface.zig; zig test runtime.zig
const std = @import("std");
const IO = @import("IOInterface.zig");

pub const VirtualClock = struct {
    time_ns: u64 = 0,
    pub fn now(self: *const VirtualClock) u64 {
        return self.time_ns;
    }
    pub fn waitUntil(self: *VirtualClock, io: std.Io, deadline: u64) !void {
        _ = io;
        self.time_ns = @max(self.time_ns, deadline);
    }
    pub fn advance(self: *VirtualClock, delta_ns: u64) !void {
        self.time_ns = std.math.add(u64, self.time_ns, delta_ns) catch return error.ClockOverflow;
    }
};

pub const HostClock = struct {
    io: std.Io,
    origin: std.Io.Timestamp,
    pub fn init(io: std.Io) HostClock {
        return .{ .io = io, .origin = std.Io.Clock.awake.now(io) };
    }
    pub fn now(self: *const HostClock) u64 {
        return @intCast(@max(0, self.origin.untilNow(self.io, .awake).toNanoseconds()));
    }
    pub fn waitUntil(self: *HostClock, io: std.Io, deadline: u64) !void {
        while (true) {
            const current = self.now();
            if (current >= deadline) return;
            try io.sleep(.{ .nanoseconds = @intCast(deadline - current) }, .awake);
        }
    }
};

// ---- Complete example application ----------------------------------------
// Replace these example contexts and functions with your AUV's actual
// SensorContext / PerceptionContext / ControlContext / MissionContext and
// BodyControl functions. This is a small virtual actuator example, NOT a
// submarine flight controller. It demonstrates the exact integration API.
// Scalar is a compile-time type; both communication peers use the same type.

pub const Scalar = f32;
pub const Vector3 = @Vector(3, Scalar);
pub const SensorContext = struct {
    position: Vector3 = @splat(0),
    pub const io = .{ .position = IO.Access.runtime };
};
pub const PerceptionContext = struct {
    estimated_position: Vector3 = @splat(0),
};
pub const ControlContext = struct {
    target_position: Vector3 = @splat(0),
    kp: Scalar = 1,
    force_error: Vector3 = @splat(0),
    thrusters: [6]Scalar = @splat(0),
    private_steps: u64 = 0,
    pub const io = .{
        .target_position = IO.Access.controllable,
        .kp = IO.Access.controllable,
        .force_error = IO.Access.runtime,
        .thrusters = IO.Access.runtime,
    };
};
pub const MissionContext = struct {
    step: u64 = 0,
};
pub const Context = struct {
    sensor: SensorContext = .{},
    perception: PerceptionContext = .{},
    control: ControlContext = .{},
    mission: MissionContext = .{},
};

// These standalone messages are deliberately explicit, so they can also be
// used by a peer compiled separately. Their field order and types match the
// selected fields on the robot; they are not intermediate copies on the robot.
pub const ViewerCommand = struct { target_position: Vector3, kp: Scalar };
pub const TelemetryData = struct { target_position: Vector3, kp: Scalar,
    force_error: Vector3, thrusters: [6]Scalar };
pub const ActuatorCommand = struct { thrusters: [6]Scalar };
pub const SensorData = struct { position: Vector3 };

const Channel = IO.LocalChannel(256);
const Protocol = IO.RoboticsProtocol;
pub const Devices = struct {
    arduino: IO.Endpoint(Channel, Protocol,
        .{ .Data = ControlContext, .selection = .{ .fields = &.{"thrusters"} } },
        .{ .Data = SensorContext, .selection = .runtime }),
    telemetry: IO.Endpoint(Channel, Protocol,
        .{ .Data = ControlContext, .selection = .published },
        .{ .Data = ControlContext, .selection = .controllable }),
};
const Viewer = IO.Endpoint(Channel, Protocol, .{ .Data = ViewerCommand }, .{ .Data = TelemetryData });
const VirtualArduino = IO.Endpoint(Channel, Protocol, .{ .Data = SensorData }, .{ .Data = ActuatorCommand });

// Bounded physical-domain validation belongs to the application, not ownership
// metadata or the generic binary serializer.
const ControlRx = @FieldType(Devices, "telemetry").RxSchema;
fn validateControls(_: *const ControlContext, payload: []const u8) !void {
    const kp = try ControlRx.readField("kp", payload);
    const target = try ControlRx.readField("target_position", payload);
    if (!std.math.isFinite(kp) or kp < 0 or kp > 100) return error.InvalidGain;
    inline for (0..3) |i| if (!std.math.isFinite(target[i])) return error.InvalidTarget;
}

pub const State = struct {
    io: std.Io,
    devices: Devices,
    context: Context = .{},
    clock: VirtualClock = .{},
    period_ns: u64,
    frame_index: u64 = 0,
    previous_start: ?u64 = null,
    next_start: u64,
    running: bool = true,
    stopped: bool = false,
    missed_deadlines: u64 = 0,
    safe_stop_error: ?anyerror = null,
};

pub fn init(io: std.Io, devices: Devices, period_ns: u64) !State {
    if (period_ns == 0) return error.InvalidPeriod;
    var clock: VirtualClock = .{};
    return .{
        .io = io,
        .devices = devices,
        .clock = clock,
        .period_ns = period_ns,
        .next_start = clock.now(),
    };
}

fn networkControl(state: *State) !void {
    _ = try state.devices.telemetry.receiveIntoChecked(state.io, &state.context.control, validateControls);
}

fn receiveSensorFrames(state: *State) !void {
    // Demo expects a fresh position each frame; fail rather than silently
    // run a controller on stale data. Real sensors can use timestamp policies.
    if (!try state.devices.arduino.receiveInto(state.io, &state.context.sensor)) return error.MissingSensorFrame;
    inline for (0..3) |i| if (!std.math.isFinite(state.context.sensor.position[i])) return error.InvalidSensor;
}

fn perceptionProcessing(state: *State) !void {
    state.context.perception.estimated_position = state.context.sensor.position;
}

fn missionUpdate(state: *State) !void {
    state.context.mission.step = state.frame_index;
}

fn controlUpdate(state: *State) !void {
    const err = state.context.control.target_position - state.context.perception.estimated_position;
    state.context.control.force_error = err;
    // Demonstration only: a bounded proportional controller on three axes.
    for (0..3) |i| {
        const command = std.math.clamp(err[i] * state.context.control.kp, -1, 1);
        state.context.control.thrusters[i] = command;
        state.context.control.thrusters[i + 3] = command;
    }
    state.context.control.private_steps +%= 1;
}

fn networkPublish(state: *State) !void {
    try state.devices.arduino.send(state.io, &state.context.control);
    // Optional telemetry can be dropped instead of stopping control.
    state.devices.telemetry.send(state.io, &state.context.control) catch |err| switch (err) {
        error.WouldBlock => {},
        else => return err,
    };
}

fn pollDevices(state: *State) !void {
    try state.devices.arduino.poll(state.io);
    try state.devices.telemetry.poll(state.io);
}

fn safeStop(state: *State) !void {
    state.context.control.thrusters = @splat(0);
    // Demo only: publish zero command. If slot is occupied, caller sees
    // failure. Real hardware needs its own watchdog and priority stop path.
    try state.devices.arduino.send(state.io, &state.context.control);
}

pub fn stop(state: *State) !void {
    state.running = false;
    if (state.stopped) return;
    safeStop(state) catch |err| {
        state.safe_stop_error = err;
        return err;
    };
    state.stopped = true;
}

fn handleFailure(state: *State) void {
    stop(state) catch |err| {
        state.safe_stop_error = err;
    };
}

fn checkDeadline(state: *State, deadline: u64) !void {
    if (state.clock.now() >= deadline) {
        state.missed_deadlines +|= 1;
        return error.DeadlineMiss;
    }
}

pub fn runFrame(state: *State) !void {
    if (!state.running) {
        try stop(state);
        return error.Stopped;
    }
    errdefer handleFailure(state);
    const deadline = std.math.add(u64, state.next_start, state.period_ns) catch return error.ClockOverflow;
    if (state.clock.now() < state.next_start) try state.clock.waitUntil(state.io, state.next_start);
    const start = state.clock.now();
    if (start < state.next_start) return error.ClockReturnedEarly;
    if (state.previous_start) |previous| {
        if (start <= previous) return error.NonMonotonicClock;
    }
    try checkDeadline(state, deadline);

    try pollDevices(state);
    try networkControl(state);
    try receiveSensorFrames(state);
    try checkDeadline(state, deadline);

    try perceptionProcessing(state);
    try missionUpdate(state);
    try controlUpdate(state);
    try checkDeadline(state, deadline);

    try networkPublish(state);
    try pollDevices(state);
    try checkDeadline(state, deadline);

    state.previous_start = start;
    state.frame_index +%= 1;
    state.next_start = deadline;
    try state.clock.waitUntil(state.io, deadline);
    if (state.clock.now() < deadline) return error.ClockReturnedEarly;
}

pub fn SuperLoop(state: *State) !void {
    while (state.running) try runFrame(state);
}

/// Stable storage for the demo's two bidirectional local links. Do not move
/// this object after constructing channels that borrow pointers to its slots.
const Links = struct {
    robot_to_viewer: IO.PacketSlot(256) = .{},
    viewer_to_robot: IO.PacketSlot(256) = .{},
    robot_to_mcu: IO.PacketSlot(256) = .{},
    mcu_to_robot: IO.PacketSlot(256) = .{},
    fn devices(self: *Links) Devices {
        return .{
            .arduino = .init(.{ .tx = &self.robot_to_mcu, .rx = &self.mcu_to_robot }),
            .telemetry = .init(.{ .tx = &self.robot_to_viewer, .rx = &self.viewer_to_robot }),
        };
    }
    fn viewer(self: *Links) Viewer {
        return .init(.{ .tx = &self.viewer_to_robot, .rx = &self.robot_to_viewer });
    }
    fn mcu(self: *Links) VirtualArduino {
        return .init(.{ .tx = &self.mcu_to_robot, .rx = &self.robot_to_mcu });
    }
};

fn example(io: std.Io) !Context {
    var links: Links = .{};
    var viewer = links.viewer();
    var mcu = links.mcu();
    var state = try init(io, links.devices(), 10_000_000);
    const command: ViewerCommand = .{ .target_position = .{ 1, 0, 0 }, .kp = 2 };
    try viewer.send(io, &command);
    var position: Vector3 = @splat(0);
    for (0..3) |_| {
        const sensor: SensorData = .{ .position = position };
        try mcu.send(io, &sensor);
        try runFrame(&state);
        const actuators = (try mcu.receive(io)) orelse return error.MissingActuatorCommand;
        const telemetry = (try viewer.receive(io)) orelse return error.MissingTelemetry;
        if (telemetry.kp != 2) return error.UnexpectedTelemetry;
        position[0] += actuators.thrusters[0] * 0.01;
    }
    try stop(&state);
    const stopped = (try mcu.receive(io)) orelse return error.MissingStopCommand;
    for (stopped.thrusters) |value| if (value != 0) return error.InvalidStopCommand;
    return state.context;
}

pub fn main(process: std.process.Init) !void {
    const ctx = try example(process.io);
    std.debug.print("Demo finished: {d} frames, kp={d}, stopped thrusters={any}\n", .{
        ctx.control.private_steps, ctx.control.kp, ctx.control.thrusters,
    });
}

test "demo frames keep kp and stop at zero thrust" {
    const ctx = try example(std.testing.io);
    try std.testing.expectEqual(@as(u64, 3), ctx.control.private_steps);
    try std.testing.expectEqual(@as(Scalar, 2), ctx.control.kp);
    for (ctx.control.thrusters) |value| try std.testing.expectEqual(@as(Scalar, 0), value);
}
