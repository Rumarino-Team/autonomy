//! Build root. Simulator builds run the MuJoCo world; otherwise the Linux runtime.
const build = @import("build_options");

pub const main = if (build.simulator)
    @import("sim/main.zig").main
else
    @import("linux/main.zig").main;
