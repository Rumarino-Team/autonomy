const std = @import("std");
const runtime = @import("runtimev2.zig");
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
    const allocator = init.arena.allocator();
    const args = try init.minimal.args.toSlice(allocator);
    var realtime = false;
    var gui = false;
    var visualizer_host: ?[]const u8 = null;
    var index: usize = 1;
    while (index < args.len) : (index += 1) {
        const arg = args[index];
        if (std.mem.eql(u8, arg, "--realtime")) {
            realtime = true;
        } else if (std.mem.eql(u8, arg, "--gui")) {
            // A watchable window needs the simulation paced to wall-clock time.
            gui = true;
            realtime = true;
        } else if (std.mem.eql(u8, arg, "--visualizer")) {
            index += 1;
            if (index >= args.len) return error.MissingVisualizerHost;
            visualizer_host = args[index];
        } else {
            std.log.err("unknown argument: {s}", .{arg});
            return error.UnknownArgument;
        }
    }

    const state = try allocator.create(runtime.State);
    try runtime.init(state, .{
        .current_platform = .Simulation,
        .robot = .hydrus,
        .sim_robot = "hydrus",
        .sim_scene = "robosub_course",
        .sim_realtime = realtime,
        .visualizer_host = visualizer_host,
        .visualizer = gui,
    }, allocator, init.io);
    defer runtime.deinit(state);

    std.log.info("runtime robosub: hydrus in robosub_course", .{});
    missions.robosubMission(state) catch |err| switch (err) {
        error.VisualizerClosed => std.log.info("visualizer closed", .{}),
        else => return err,
    };
}

test {
    std.testing.refAllDecls(@import("runtime_missions.zig"));
}
