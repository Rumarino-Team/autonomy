//! Replay executable. Recording and playback are not implemented yet.
const std = @import("std");
const runtime = @import("runtime.zig");

pub fn main() !void {
    var state: runtime.State = .{};
    runtime.init(&state) catch |err| switch (err) {
        error.ReplayNotImplemented => {
            std.log.err("replay runtime is not implemented", .{});
            return err;
        },
        else => return err,
    };
}
