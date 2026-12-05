//! Device-based deterministic super loop. No Platform type is required.
//! Application supplies Context, Devices, Clock, and the explicit frame stages.
//! Drivers/contexts are initialized by the caller and remain caller-owned.
//! Run the self-contained in-memory example: zig run runtime.zig
//! Tests: zig test IOInterface.zig; zig test runtime.zig
const std = @import("std");
const IO = @import("IOInterface.zig");

pub const Frame = struct {
    index: u64,
    start_ns: u64,
    deadline_ns: u64,
    dt_ns: u64,
};

pub const Config = struct {
    period_ns: u64,
};

/// App contract:
///   pub const Context, Devices, Clock: type;
///   Clock.now() u64; Clock.waitUntil(io, deadline_ns) !void;
///   App.networkControl(io, devices, ctx, frame) !void;
///   App.receiveSensorFrames(io, devices, ctx, frame) !void;
///   App.perceptionProcessing(ctx, frame) !void;
///   App.missionUpdate(ctx, frame) !void;
///   App.controlUpdate(ctx, frame) !void;
///   App.networkPublish(io, devices, ctx, frame) !void;
///   App.safeStop(io, devices, ctx) !void;
/// Optional App.pollDevices(io, devices) !void (before ingress / after egress).
/// Clock.waitUntil must not return successfully before the deadline. Drivers
/// must provide bounded operations; this loop cannot preempt a blocked driver.
/// safeStop must implement the real hardware's independently enforced watchdog
/// and safe-output policy. A queued transport write is not a safety guarantee.
pub fn Runtime(comptime App: type) type {
    return struct {
        const Self = @This();
        io: std.Io,
        devices: *App.Devices,
        context: *App.Context,
        clock: *App.Clock,
        config: Config,
        frame_index: u64 = 0,
        previous_start: ?u64 = null,
        next_start: u64,
        running: bool = true,
        stopped: bool = false,
        missed_deadlines: u64 = 0,
        // Record failure to execute the application's safe-stop handler.
        safe_stop_error: ?anyerror = null,

        pub fn init(io: std.Io, devices: *App.Devices, context: *App.Context,
            clock: *App.Clock, config: Config) !Self {
            if (config.period_ns == 0) return error.InvalidPeriod;
            return .{ .io = io, .devices = devices, .context = context,
                .clock = clock, .config = config, .next_start = clock.now() };
        }

        /// Call on the runtime's own execution core, at a frame boundary.
        /// A cross-core cancellation request would need a synchronized flag.
        pub fn requestStop(self: *Self) void { self.running = false; }

        /// Idempotent. Do not silently ignore a failed safe-stop operation.
        pub fn stop(self: *Self) !void {
            self.running = false;
            if (self.stopped) return;
            App.safeStop(self.io, self.devices, self.context) catch |err| {
                self.safe_stop_error = err;
                return err;
            };
            self.stopped = true;
        }

        fn handleFailure(self: *Self) void {
            self.stop() catch |err| { self.safe_stop_error = err; };
        }
        fn checkDeadline(self: *Self, deadline: u64) !void {
            if (self.clock.now() >= deadline) {
                self.missed_deadlines +|= 1;
                return error.DeadlineMiss;
            }
        }
        fn poll(self: *Self) !void {
            if (comptime @hasDecl(App, "pollDevices")) try App.pollDevices(self.io, self.devices);
        }

        /// Execute one frame. Returns false after cancellation. A failure stops
        /// the runtime, attempts safe output, and returns the original error.
        pub fn tick(self: *Self) !bool {
            if (!self.running) {
                try self.stop();
                return false;
            }
            errdefer self.handleFailure();
            const deadline = std.math.add(u64, self.next_start, self.config.period_ns) catch return error.ClockOverflow;
            if (self.clock.now() < self.next_start) try self.clock.waitUntil(self.io, self.next_start);
            const start = self.clock.now();
            if (start < self.next_start) return error.ClockReturnedEarly;
            const dt = if (self.previous_start) |previous| blk: {
                if (start <= previous) return error.NonMonotonicClock;
                break :blk start - previous;
            } else self.config.period_ns;
            const frame: Frame = .{ .index = self.frame_index, .start_ns = start,
                .deadline_ns = deadline, .dt_ns = dt };
            try self.checkDeadline(deadline);

            // 1. Ingress. Network writes are sequential; last successful write
            // wins when two endpoints update the same controllable field.
            try self.poll();
            try App.networkControl(self.io, self.devices, self.context, frame);
            try App.receiveSensorFrames(self.io, self.devices, self.context, frame);
            try self.checkDeadline(deadline);

            // 2. Computation. No networking or implicit runtime dispatch.
            try App.perceptionProcessing(self.context, frame);
            try App.missionUpdate(self.context, frame);
            try App.controlUpdate(self.context, frame);
            // Do not publish normal actuator commands once the budget expired.
            try self.checkDeadline(deadline);

            // 3. Egress. Application chooses actuator/telemetry order and
            // backpressure policy. pollDevices may progress a queued stream.
            try App.networkPublish(self.io, self.devices, self.context, frame);
            try self.poll();
            try self.checkDeadline(deadline);

            self.previous_start = start;
            self.frame_index +%= 1;
            self.next_start = deadline;
            // Absolute frame deadlines prevent accumulated pacing drift.
            try self.clock.waitUntil(self.io, deadline);
            if (self.clock.now() < deadline) return error.ClockReturnedEarly;
            return true;
        }
        pub fn run(self: *Self) !void {
            while (try self.tick()) {}
        }
        /// Useful for deterministic simulation, replay and unit tests.
        /// Leaves the runtime running; caller may continue or call stop().
        pub fn runFrames(self: *Self, count: usize) !void {
            for (0..count) |_| if (!try self.tick()) break;
        }
    };
}

/// Virtual time for simulation. Time advances only when the simulation chooses.
/// This does not model host compute time; call advance() to inject execution cost.
pub const VirtualClock = struct {
    time_ns: u64 = 0,
    pub fn now(self: *const VirtualClock) u64 { return self.time_ns; }
    pub fn waitUntil(self: *VirtualClock, io: std.Io, deadline: u64) !void {
        _ = io;
        self.time_ns = @max(self.time_ns, deadline);
    }
    pub fn advance(self: *VirtualClock, delta_ns: u64) !void {
        self.time_ns = std.math.add(u64, self.time_ns, delta_ns) catch return error.ClockOverflow;
    }
};

/// Host implementation using the monotonic awake clock. This measures actual
/// elapsed time, unlike VirtualClock. The underlying OS may wake us late.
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
    for (0..3) |i| if (!std.math.isFinite(target[i])) return error.InvalidTarget;
}

pub const ExampleApp = struct {
    pub const Context = ExampleContext;
    pub const Devices = ExampleDevices;
    pub const Clock = VirtualClock;

    pub fn networkControl(io: std.Io, devices: *ExampleDevices, ctx: *ExampleContext, frame: Frame) !void {
        _ = frame;
        _ = try devices.telemetry.receiveIntoChecked(io, &ctx.control, validateControls);
    }
    pub fn receiveSensorFrames(io: std.Io, devices: *ExampleDevices, ctx: *ExampleContext, frame: Frame) !void {
        _ = frame;
        // Demo expects a fresh position each frame; fail rather than silently
        // run a controller on stale data. Real sensors can use timestamp policies.
        if (!try devices.arduino.receiveInto(io, &ctx.sensor)) return error.MissingSensorFrame;
        for (0..3) |i| if (!std.math.isFinite(ctx.sensor.position[i])) return error.InvalidSensor;
    }
    pub fn perceptionProcessing(ctx: *ExampleContext, frame: Frame) !void {
        _ = frame;
        ctx.perception.estimated_position = ctx.sensor.position;
    }
    pub fn missionUpdate(ctx: *ExampleContext, frame: Frame) !void {
        ctx.mission.step = frame.index;
    }
    pub fn controlUpdate(ctx: *ExampleContext, frame: Frame) !void {
        _ = frame;
        const err = ctx.control.target_position - ctx.perception.estimated_position;
        ctx.control.force_error = err;
        // Demonstration only: a bounded proportional controller on three axes.
        for (0..3) |i| {
            const command = std.math.clamp(err[i] * ctx.control.kp, -1, 1);
            ctx.control.thrusters[i] = command;
            ctx.control.thrusters[i + 3] = command;
        }
        ctx.control.private_steps +%= 1;
    }
    pub fn networkPublish(io: std.Io, devices: *ExampleDevices, ctx: *ExampleContext, frame: Frame) !void {
        _ = frame;
        try devices.arduino.send(io, &ctx.control);
        // Optional telemetry can be dropped instead of stopping control.
        devices.telemetry.send(io, &ctx.control) catch |err| switch (err) {
            error.WouldBlock => {},
            else => return err,
        };
    }
    pub fn safeStop(io: std.Io, devices: *ExampleDevices, ctx: *ExampleContext) !void {
        ctx.control.thrusters = @splat(0);
        // Demo only: publish zero command. If slot is occupied, caller sees
        // failure. Real hardware needs its own watchdog and priority stop path.
        try devices.arduino.send(io, &ctx.control);
    }
    pub fn pollDevices(io: std.Io, devices: *ExampleDevices) !void {
        try devices.arduino.poll(io);
        try devices.telemetry.poll(io);
    }
};
const ExampleContext = Context;
const ExampleDevices = Devices;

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
    var devices = links.devices();
    var viewer = links.viewer();
    var mcu = links.mcu();
    var context: Context = .{};
    var clock: VirtualClock = .{};
    var runtime = try Runtime(ExampleApp).init(io, &devices, &context, &clock, .{ .period_ns = 10_000_000 });
    const command: ViewerCommand = .{ .target_position = .{ 1, 0, 0 }, .kp = 2 };
    try viewer.send(io, &command);
    var position: Vector3 = @splat(0);
    for (0..3) |_| {
        const sensor: SensorData = .{ .position = position };
        try mcu.send(io, &sensor);
        if (!try runtime.tick()) return error.UnexpectedStop;
        const actuators = (try mcu.receive(io)) orelse return error.MissingActuatorCommand;
        const telemetry = (try viewer.receive(io)) orelse return error.MissingTelemetry;
        if (telemetry.kp != 2) return error.UnexpectedTelemetry;
        position[0] += actuators.thrusters[0] * 0.01;
    }
    try runtime.stop();
    const stopped = (try mcu.receive(io)) orelse return error.MissingStopCommand;
    for (stopped.thrusters) |value| if (value != 0) return error.InvalidStopCommand;
    return context;
}

pub fn main(init: std.process.Init) !void {
    const ctx = try example(init.io);
    std.debug.print("Demo finished: {d} frames, kp={d}, stopped thrusters={any}\n", .{
        ctx.control.private_steps, ctx.control.kp, ctx.control.thrusters,
    });
}
