const std = @import("std");
const runtime = @import("runtime");
const build = @import("build_options");

test "headless RoboSub runtime updates the camera and controller" {
    if (!build.simulator or build.gui or build.visualizer_host != null) return error.SkipZigTest;
    var arena = std.heap.ArenaAllocator.init(std.testing.allocator);
    defer arena.deinit();
    var state: runtime.State = undefined;
    try runtime.init(&state, arena.allocator(), std.testing.io);
    defer runtime.deinit(&state);
    state.simulator.realtime = false;
    state.control.target_position = .{ 0, 4, 2 };
    for (0..6) |_| {
        try runtime.waitForTick(&state);
        try runtime.tick(&state);
    }
    try std.testing.expectEqual(48, state.simulator.tick);
    try std.testing.expect(state.perception.image_width > 0);
    try std.testing.expect(state.perception.seen_objects_len > 0);
    for (state.control.thrusters) |t| try std.testing.expect(@abs(t) <= 1);
}
