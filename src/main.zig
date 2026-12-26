//! Build root. This executable always runs the simulator from `simulator/main.zig`.
pub const main = @import("simulator/main.zig").main;
