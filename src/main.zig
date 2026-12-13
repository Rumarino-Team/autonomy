const std = @import("std");
const runtime = @import("runtimev2.zig");
const missions = @import("runtime_missions.zig");

const simulator_enabled = @import("build_options").simulator;

pub fn main(init: std.process.Init) !void {
    if (!simulator_enabled) {
        std.log.err("the runtime simulator requires -Dsimulator", .{});
        return error.SimulatorNotBuilt;
    }
    try run(init);
}

fn run(init: std.process.Init) !void {
    const allocator = init.arena.allocator();

    const state = try allocator.create(runtime.State);
    try runtime.init(state, allocator, init.io);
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