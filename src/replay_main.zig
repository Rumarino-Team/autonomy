//! Replay executable root. Lives at `src/` so the module path can import autonomy.
pub const main = @import("replay/main.zig").main;
