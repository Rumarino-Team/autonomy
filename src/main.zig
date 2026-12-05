const std = @import("std");
const MissionConfig = @import("MissionConfig.zig");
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
    for (args[1..]) |arg| {
        if (std.mem.eql(u8, arg, "--headless")) {
            headless = true;
        } else {
            std.log.err("unknown argument: {s}", .{arg});
            return error.UnknownArgument;
        }
    }

    const config = MissionConfig.compiledProfile(.mujoco_sim);
    var session: SimSession = undefined;
    try session.init(allocator, init.io, config, config.tam_len, !headless);
    defer session.deinit();

    var view: ?Embedded = null;
    if (!headless) {
        view = Embedded.open(allocator, &session) catch |err| {
            std.log.err("could not open the simulator visualizer ({s}); use --headless to run without a display", .{@errorName(err)});
            return err;
        };
    }
    defer if (view) |*embedded| embedded.close();

    var state = runtime.init(init.io);
    applyPreset(&state, config);
    state.devices.simulator = &session;
    if (view) |*embedded| {
        embedded.draw.cache = &embedded.cache;
        state.devices.present = Embedded.present;
        state.devices.present_ctx = embedded;
    }

    std.log.info("runtime robosub: {s} in {s}", .{
        try config.sim_robot.slice(),
        try config.sim_scene.slice(),
    });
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

fn applyPreset(state: *runtime.State, config: *const MissionConfig.MissionConfig) void {
    const control = &state.context.control;
    control.camera_forward = config.camera_forward;
    control.rotation_limit = config.rotation_limit;
    control.tam = config.tam;
    control.tam_len = config.tam_len;
    control.odometry = .{
        .rotation_gate = config.odometry.rotation_gate,
        .kp = config.odometry.kp,
        .ki = config.odometry.ki,
        .kd = config.odometry.kd,
    };
    control.ibvs_center_deadband = config.ibvs.center_deadband;
    control.ibvs_target_height = config.ibvs.target_height;
    control.desired_2d_object_height = config.ibvs.target_height;
    control.ibvs_interaction_cols = config.ibvs.interaction_cols;
    for (&control.ibvs_interaction, config.ibvs.interaction) |*dst, row| {
        dst.* = .{ row[0], row[1], row[2] };
    }
    control.goal_dist_threshold = config.goal_dist_threshold;
    control.thrustor_saturate = config.thrustor_saturate;
    control.target_orientation = .{ 0, 0, 0, 1 };
    state.context.mission.mission_id = .prequalify_robosub;
}

test {
    std.testing.refAllDecls(@import("runtime.zig"));
    std.testing.refAllDecls(@import("runtime_missions.zig"));
    std.testing.refAllDecls(@import("BodyControl.zig"));
}
