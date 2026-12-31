//! Linux hardware executable. Uses the Linux runtime, drivers, and State.
const std = @import("std");
const runtime = @import("runtime.zig");

pub fn main(init: std.process.Init) !void {
    const allocator = init.arena.allocator();
    const state = try allocator.create(runtime.State);
    state.* = .{};
    try runtime.init(state, init.io);
    defer runtime.deinit(state);

    std.log.info("linux runtime: hydrus", .{});

    try runtime.run(state, init.io);
}
