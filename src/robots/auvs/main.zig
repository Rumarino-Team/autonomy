const std = @import("std");
const runtime = @import("runtime.zig");
const missions = @import("mission/runtime_missions.zig");
const Configuration = @import("../../Context.zig").Configuration;

const simulator_enabled = @import("build_options").simulator;
const Io = std.Io;

const Timer = struct {
    start_ns: i96,
    budget_ns: i96,

    pub fn init(io: Io, budget_ns: i96) Timer {
        return .{
            .start_ns = now(io),
            .budget_ns = budget_ns,
        };
    }

    pub fn now(io: Io) i96 {
        return Io.Clock.awake.now(io).toNanoseconds();
    }

    pub fn elapsed(self: Timer, io: Io) i96 {
        return now(io) - self.start_ns;
    }

    pub fn expired(self: Timer, io: Io) bool {
        return self.elapsed(io) >= self.budget_ns;
    }

    pub fn deadline(self: Timer) i96 {
        return self.start_ns + self.budget_ns;
    }
};

/// Wall-clock pacing in `SimulationWorldTick`. Default is off (run physics as fast as the CPU allows).
fn applySimulationPacing(state: *runtime.State, init: std.process.Init) void {
    var realtime = Configuration.sim_realtime;
    var args = std.process.Args.Iterator.init(init.minimal.args);
    _ = args.skip();
    while (args.next()) |arg| {
        if (std.mem.eql(u8, arg, "--realtime")) realtime = true;
        if (std.mem.eql(u8, arg, "--no-realtime") or std.mem.eql(u8, arg, "--fast")) realtime = false;
    }
    state.simulator.realtime = realtime;
    std.log.info("simulation pacing: {s}", .{
        if (realtime) "realtime" else "max speed",
    });
}

pub fn main(init: std.process.Init) !void {
    if (!simulator_enabled) {
        std.log.err(
            "the runtime simulator requires -Dsimulator",
            .{},
        );
        return error.SimulatorNotBuilt;
    }

    try run(init);
}

pub fn parallel_fuzzing(init: std.process.Init) !void {
    const worker_count = 8;
    const budget_ns = 10 * std.time.ns_per_s;

    var pool: Io.Threaded = .init(init.gpa, .{
        .async_limit = .limited(worker_count),
        .concurrent_limit = .limited(worker_count),
    });
    defer pool.deinit();
    const io = pool.io();
    var group: Io.Group = .init;
    defer group.cancel(io);
    for (0..worker_count) |id| {
        try group.concurrent(io, fuzzWorker, .{
            io,
            id,
            @as(i96, budget_ns),
        });
    }
    // Main thread also executes a mission.
    fuzzWorker(io, worker_count, budget_ns);
    //TODO: Currently this doesnt work. If we enable multiple threads with the ir own opengl
    // content if we set rendering to trut it will probably crash. We need to figure a way to 
    //  chare the rendering context between  multiple threads.

    //For now I would just not activate it  since I don't event know if I want to keep the raylib context
    // I think I want to work directly with vulkan and the window manager instead.

    try group.await(io);
}

fn fuzzWorker(
    io: Io,
    id: usize,
    budget_ns: i96,
) void {
    var arena = std.heap.ArenaAllocator.init(
        std.heap.page_allocator,
    );
    defer arena.deinit();

    const allocator = arena.allocator();

    const state = allocator.create(runtime.State) catch |err| {
        std.log.err("Mission {d}: {s}", .{ id, @errorName(err) });
        return;
    };
    defer runtime.deinit(state);

    runtime.init(state, allocator, io) catch |err| {
        std.log.err("Mission {d}: {s}", .{ id, @errorName(err) });
        return;
    };
    state.simulator.realtime = false;

    const timer = Timer.init(io, budget_ns);
    state.mission.deadline_ns = timer.deadline();

    defer {
        state.mission.deadline_ns = 0;
        std.log.info(
            "Mission {d}: elapsed {d:.3} s",
            .{ id, @as(f64, @floatFromInt(timer.elapsed(io))) / 1e9 },
        );
    }

    missions.robosubMission(state) catch |err| {
        std.log.err("Mission {d}: {s}", .{ id, @errorName(err) });
    };
}

fn run(init: std.process.Init) !void {
    // Raylib/GLFW window creation is not thread-safe, so the GUI path stays single-mission.
    if (comptime Configuration.parallel_missions_fuzz and !Configuration.visualizer) {
        return parallel_fuzzing(init);
    }

    const allocator = init.arena.allocator();

    const state = try allocator.create(runtime.State);
    try runtime.init(state, allocator, init.io);
    defer runtime.deinit(state);
    applySimulationPacing(state, init);

    std.log.info(
        "runtime robosub: hydrus in robosub_course",
        .{},
    );

    missions.robosubMission(state) catch |err| switch (err) {
        error.VisualizerClosed => {
            std.log.info("visualizer closed", .{});
        },
        else => return err,
    };
}

test {
    std.testing.refAllDecls(
        @import("mission/runtime_missions.zig"),
    );
    _ = @import("perception/vio.zig");
}