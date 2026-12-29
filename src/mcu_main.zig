//! ATmega328P firmware entry. Runs the MCU runtime.
const runtime = @import("runtime/mcu_runtime.zig");

export fn main() callconv(.avr_gnu) noreturn {
    runtime.init();
    while (true) runtime.run();
}
