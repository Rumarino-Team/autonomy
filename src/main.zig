const std = @import("std");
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

    var state = try runtime.init(init.io, allocator);
    defer runtime.deinit(&state);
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

    if (peer_ip) |ip| state.devices.peers = try runtime.Peers.open(init.io, ip, .vehicle);
    defer if (state.devices.peers) |*peers| peers.close(init.io);

    state.devices.simulator = &session;
    if (view) |*embedded| {
        embedded.draw.cache = &embedded.cache;
        state.devices.presenter = .{ .call = Embedded.present, .ctx = embedded };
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
        const picture = Visualizer.Picture.fromContexts(&state.context.control, &state.context.mission, &state.context.perception, true, false);
        const command = try self.viewer.tick(picture, .{ .ctx = &self.draw, .draw = MeshCache.drawEmbedded });
        applyCommand(state, command);
    }
};

fn applyCommand(state: *runtime.State, command: @import("Visualizer.zig").Command) void {
    // Reject invalid commands before committing any part of this UI update.
    if (command.request) |value| if (!runtime.validMissionRequest(value)) return;
    if (command.orientation) |value| if (!runtime.validOrientation(value)) return;
    if (command.odometry) |value| if (!runtime.validOdometry(value)) return;
    if (command.commanded_thrusters) |value| if (!runtime.validManualThrusters(value)) return;
    if (!runtime.validTranslation(command.translation)) return;
    if (command.mission_id) |id| state.context.mission.mission_id = id;
    if (command.request) |request| state.context.mission.request = request;
    if (command.clear_translation) state.context.control.translation = null;
    if (command.translation) |value| state.context.control.translation = value;
    if (command.orientation) |value| state.context.control.target_orientation = value;
    if (command.odometry) |value| state.context.control.odometry = value;
    if (command.commanded_thrusters) |value| state.context.control.commanded_thrusters = value;
}

test {
    std.testing.refAllDecls(@import("runtime.zig"));
    std.testing.refAllDecls(@import("runtime_missions.zig"));
    std.testing.refAllDecls(@import("BodyControl.zig"));
}
