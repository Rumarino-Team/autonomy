//! ATmega328P firmware executable.
const runtime = @import("runtime.zig");

pub export fn main() callconv(.avr_gnu) noreturn {
    runtime.init() catch {};
    while (true) runtime.run() catch {};
}
