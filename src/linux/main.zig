//! Linux hardware executable. Uses the Linux runtime, drivers, and State.
const std = @import("std");
const runtime = @import("runtime.zig");

var state: runtime.State = .{};

pub fn main(init: std.process.Init) !void {
    try runtime.init(&state, init.io);
    defer runtime.deinit(&state);

    std.log.info("linux runtime: hydrus", .{});
    
    while(true){
    try runtime.run(&state, init.io);
    }
}
