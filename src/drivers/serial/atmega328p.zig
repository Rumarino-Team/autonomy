//! ATmega328P USART0 between the MCU runtime and the Linux runtime.
//! Protocol framing stays in `protocol.zig`; this driver moves bytes.
const protocol = @import("../microcontroller/protocol.zig");

const ucsr0a = 0xC0;
const ucsr0b = 0xC1;
const ucsr0c = 0xC2;
const ubrr0l = 0xC4;
const ubrr0h = 0xC5;
const udr0 = 0xC6;

const rx_buffer_size: u8 = 64;
const rx_mask: u8 = rx_buffer_size - 1;

var rx_ring: [rx_buffer_size]u8 = undefined;
var rx_head: u8 = 0;
var rx_tail: u8 = 0;

fn io8(comptime address: u16) *volatile u8 {
    return @ptrFromInt(address);
}

/// USART RX complete. Drop the byte when the ring is full.
export fn __vector_18() callconv(.avr_signal) void {
    const byte = io8(udr0).*;
    const head_ptr: *volatile u8 = &rx_head;
    const head = head_ptr.*;
    const next = (head + 1) & rx_mask;
    if (next == @as(*volatile u8, &rx_tail).*) return;
    rx_ring[head] = byte;
    asm volatile ("" ::: .{ .memory = true });
    head_ptr.* = next;
}

pub fn readByte() ?u8 {
    const tail_ptr: *volatile u8 = &rx_tail;
    const tail = tail_ptr.*;
    if (tail == @as(*volatile u8, &rx_head).*) return null;
    const byte = rx_ring[tail];
    asm volatile ("" ::: .{ .memory = true });
    tail_ptr.* = (tail + 1) & rx_mask;
    return byte;
}

pub fn write(bytes: []const u8) void {
    for (bytes) |byte| {
        while (io8(ucsr0a).* & (1 << 5) == 0) {}
        io8(udr0).* = byte;
    }
}

/// 115200 8N1, U2X on, UBRR 16. That is Arduino's setting at 16 MHz.
pub fn begin() void {
    comptime if (protocol.serial_baud != 115200) @compileError("UBRR 16 is only valid for 115200 baud");
    io8(ucsr0a).* = 1 << 1;
    io8(ubrr0h).* = 0;
    io8(ubrr0l).* = 16;
    io8(ucsr0c).* = (1 << 2) | (1 << 1);
    io8(ucsr0b).* = (1 << 7) | (1 << 4) | (1 << 3);
}
