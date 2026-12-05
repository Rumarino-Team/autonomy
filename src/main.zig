const std = @import("std");
const IO = @import("IoInterface.zig");
const drivers = @import("LinuxDrivers.zig");
const runtime = @import("runtime.zig");
const missions = @import("runtime_missions.zig");

const simulator_enabled = @import("build_options").simulator;

pub fn main(init: std.process.Init) !void {
    if (comptime simulator_enabled) {
        try run(init);
    } else {
        std.log.err("the runtime simulator requires -Dsimulator", .{});
        return error.SimulatorNotBuilt;
    }
}

fn run(init: std.process.Init) !void {
    const SimSession = @import("simulator/Session.zig");
    const allocator = init.arena.allocator();
    const args = try init.minimal.args.toSlice(allocator);
    var headless = false;
    var peer_ip: ?[]const u8 = null;
    var index: usize = 1;
    while (index < args.len) : (index += 1) {
        const arg = args[index];
        if (std.mem.eql(u8, arg, "--headless")) {
            headless = true;
        } else if (std.mem.eql(u8, arg, "--peer")) {
            index += 1;
            if (index >= args.len) return error.MissingPeerAddress;
            peer_ip = args[index];
        } else {
            std.log.err("unknown argument: {s}", .{arg});
            return error.UnknownArgument;
        }
    }

    var state = runtime.init(init.io);
    missions.apply(&state, .hydrus);

    var session: SimSession = undefined;
    try session.init(allocator, init.io, "hydrus", "robosub_course", state.context.control.tam_len, !headless);
    defer session.deinit();

    var view: ?Embedded = null;
    if (!headless) {
        view = Embedded.open(allocator, &session) catch |err| {
            std.log.err("could not open the simulator visualizer ({s}); use --headless to run without a display", .{@errorName(err)});
            return err;
        };
    }
    defer if (view) |*embedded| embedded.close();

    var channels: ?UdpPeers = null;
    if (peer_ip) |ip| channels = try UdpPeers.open(init.io, ip);
    defer if (channels) |*open| open.close(init.io);
    var control_endpoint: runtime.ControlEndpoint = undefined;
    var mission_endpoint: runtime.MissionEndpoint = undefined;
    var perception_endpoint: runtime.PerceptionEndpoint = undefined;
    if (channels) |*open| {
        control_endpoint = runtime.ControlEndpoint.init(IO.AnyChannel.init(&open.control));
        mission_endpoint = runtime.MissionEndpoint.init(IO.AnyChannel.init(&open.mission));
        perception_endpoint = runtime.PerceptionEndpoint.init(IO.AnyChannel.init(&open.perception));
        state.devices.control = &control_endpoint;
        state.devices.mission = &mission_endpoint;
        state.devices.perception = &perception_endpoint;
    }

    state.devices.simulator = &session;
    if (view) |*embedded| {
        embedded.draw.cache = &embedded.cache;
        state.devices.present = Embedded.present;
        state.devices.present_ctx = embedded;
    }

    std.log.info("runtime robosub: hydrus in robosub_course", .{});
    try missions.robosubMission(&state);
}

const Embedded = struct {
    const Visualizer = @import("Visualizer.zig");
    const MeshCache = @import("simulator/VisualizerMeshCache.zig");

    viewer: Visualizer,
    cache: MeshCache.VisualizerMeshCache,
    draw: MeshCache.DrawContext,

    fn open(allocator: std.mem.Allocator, session: anytype) !Embedded {
        var embedded: Embedded = .{
            .viewer = try Visualizer.init(true),
            .cache = undefined,
            .draw = .{ .cache = undefined, .bodies = &.{} },
        };
        errdefer embedded.viewer.deinit();
        embedded.cache = try MeshCache.VisualizerMeshCache.init(allocator, &session.scene);
        return embedded;
    }

    fn close(self: *Embedded) void {
        self.cache.deinit();
        self.viewer.deinit();
    }

    fn present(state: *runtime.State, ctx: *anyopaque) !void {
        const self: *Embedded = @ptrCast(@alignCast(ctx));
        if (Visualizer.shouldClose()) return error.WindowClosed;
        if (state.devices.simulator) |session| self.draw.bodies = session.bodyStates();
        var goals: [runtime.goal_snapshot_len]runtime.Goal = undefined;
        const queue = &state.context.mission.queue;
        const goal_count = @min(queue.len, goals.len);
        for (0..goal_count) |index| goals[index] = queue.at(index);
        const control = &state.context.control;
        const perception = &state.context.perception;
        const thrusters: usize = @min(control.tam_len, control.thrusters.len);
        const objects: usize = @min(perception.seen_objects_len, perception.persistent_objects_array.len);
        const boxes: usize = @min(perception.seen_objects2d_len, perception.persistent_2d_objects_array.len);
        const command = try self.viewer.tick(.{
            .live = true,
            .pose = state.frame.camera_pose,
            .position_ok = state.frame.position_ok,
            .attitude_ok = state.frame.attitude_ok,
            .depth = state.frame.pressure_depth,
            .depth_ok = state.frame.pressure_depth_ok,
            .step = state.context.mission.step,
            .force_error = control.force_error,
            .target_orientation = control.target_orientation,
            .thrusters = control.thrusters[0..thrusters],
            .commanded_thrusters = control.commanded_thrusters[0..thrusters],
            .tam_len = control.tam_len,
            .goals = goals[0..goal_count],
            .objects = perception.persistent_objects_array[0..objects],
            .boxes = perception.persistent_2d_objects_array[0..boxes],
            .mission_id = state.context.mission.mission_id,
            .odometry = control.odometry,
        }, .{ .ctx = &self.draw, .draw = MeshCache.drawEmbedded });
        applyCommand(state, command);
    }
};

fn applyCommand(state: *runtime.State, command: @import("Visualizer.zig").Command) void {
    if (command.mission_id) |id| state.context.mission.mission_id = id;
    if (command.request) |request| state.context.mission.request = request;
    if (command.clear_translation) state.context.control.translation = null;
    if (command.translation) |value| state.context.control.translation = value;
    if (command.orientation) |value| state.context.control.target_orientation = value;
    if (command.odometry) |value| state.context.control.odometry = value;
    if (command.commanded_thrusters) |value| state.context.control.commanded_thrusters = value;
}

const UdpPeers = struct {
    control: IO.UdpChannel,
    mission: IO.UdpChannel,
    perception: IO.UdpChannel,

    fn open(io: std.Io, peer: []const u8) !UdpPeers {
        return .{
            .control = try drivers.udpOpen(io, unspecified(runtime.PeerPorts.control), try address(peer, runtime.PeerPorts.viewer_control)),
            .mission = try drivers.udpOpen(io, unspecified(runtime.PeerPorts.mission), try address(peer, runtime.PeerPorts.viewer_mission)),
            .perception = try drivers.udpOpen(io, unspecified(runtime.PeerPorts.perception), try address(peer, runtime.PeerPorts.viewer_perception)),
        };
    }

    fn close(self: *UdpPeers, io: std.Io) void {
        self.control.socket.close(io);
        self.mission.socket.close(io);
        self.perception.socket.close(io);
    }
};

fn unspecified(port: u16) std.Io.net.IpAddress {
    return .{ .ip4 = .unspecified(port) };
}

fn address(host: []const u8, port: u16) !std.Io.net.IpAddress {
    var buffer: [128]u8 = undefined;
    const text = std.fmt.bufPrint(&buffer, "{s}:{d}", .{ host, port }) catch return error.InvalidPeerAddress;
    return std.Io.net.IpAddress.parseLiteral(text) catch error.InvalidPeerAddress;
}

test {
    std.testing.refAllDecls(@import("runtime.zig"));
    std.testing.refAllDecls(@import("runtime_missions.zig"));
    std.testing.refAllDecls(@import("BodyControl.zig"));
}
