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
    for (args[1..]) |arg| {
        if (std.mem.eql(u8, arg, "--realtime")) {
            realtime = true;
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
    }, allocator, init.io);
    defer runtime.deinit(state);

    std.log.info("runtime robosub: hydrus in robosub_course", .{});
    try missions.robosubMission(state);
}

test {
    std.testing.refAllDecls(@import("runtime_missions.zig"));
}
