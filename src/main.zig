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
            .viewer = try Visualizer.init(),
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
        self.viewer.tick(state.frame.camera_pose, .{ .ctx = &self.draw, .draw = MeshCache.drawEmbedded });
    }
};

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
