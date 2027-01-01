//! Executable root. Compile-time flags select the platform `main`.
const build = @import("build_options");

const platform = if (build.mcu)
    @import("mcu/main.zig")
else if (build.replay)
    @import("replay/main.zig")
else if (build.simulator)
    @import("sim/main.zig")
else
    @import("linux/main.zig");

comptime {
    _ = platform.main;
}

pub const main = platform.main;
