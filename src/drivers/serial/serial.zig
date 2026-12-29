//! UART transport between the Linux runtime and the ATmega328P runtime.
//! Each runtime talks through this module; protocol packets stay in `protocol.zig`.
const builtin = @import("builtin");

pub const backend = if (builtin.cpu.arch == .avr)
    @import("atmega328p.zig")
else
    @import("linux.zig");
