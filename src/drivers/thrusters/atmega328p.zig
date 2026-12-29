//! ATmega328P thruster PWM on PORTD. Timer1 raises each channel in turn.
const protocol = @import("../microcontroller/protocol.zig");
const timer = @import("../timer/atmega328p.zig");

const cpu_hz: u32 = 16_000_000;
const thruster_count = protocol.thruster_count;
const pulse_neutral_us: u16 = protocol.pulse_neutral_us;
const servo_refresh_us: u16 = 20000;
const servo_prescaler: u32 = 8;
const servo_write_trim_us: u16 = 2;

// Arduino D7, D6, D3, D2, D4, D5. All six are PORTD bits.
const thruster_masks = [thruster_count]u8{
    1 << 7,
    1 << 6,
    1 << 3,
    1 << 2,
    1 << 4,
    1 << 5,
};

const portd = 0x2B;
const ddrd = 0x2A;
const tccr1a = 0x80;
const tccr1b = 0x81;
const tcnt1l = 0x84;
const tcnt1h = 0x85;
const ocr1al = 0x88;
const ocr1ah = 0x89;
const tifr1 = 0x36;
const timsk1 = 0x6F;
const sreg = 0x5F;

var thruster_pulse_ticks: [thruster_count]u16 = @splat(0);
var active_thruster_pulse: i8 = -1;

fn io8(comptime address: u16) *volatile u8 {
    return @ptrFromInt(address);
}

fn microsecondsToTimerTicks(microseconds: u16) u16 {
    const cycles_per_us = cpu_hz / 1_000_000;
    return @intCast((cycles_per_us * @as(u32, microseconds)) / servo_prescaler);
}

fn writeThrusterTicks(thruster: u8, ticks: u16) void {
    const saved = io8(sreg).*;
    timer.cli();
    @as(*volatile u16, &thruster_pulse_ticks[thruster]).* = ticks;
    io8(sreg).* = saved;
}

pub fn writeMicroseconds(thruster: u8, microseconds: u16) void {
    writeThrusterTicks(thruster, microsecondsToTimerTicks(microseconds - servo_write_trim_us));
}

fn readTimer1() u16 {
    const low = io8(tcnt1l).*;
    const high = io8(tcnt1h).*;
    return @as(u16, low) | (@as(u16, high) << 8);
}

fn writeTimer1(value: u16) void {
    io8(tcnt1h).* = @truncate(value >> 8);
    io8(tcnt1l).* = @truncate(value);
}

fn writeOcr1a(value: u16) void {
    io8(ocr1ah).* = @truncate(value >> 8);
    io8(ocr1al).* = @truncate(value);
}

fn writeThrusterPin(thruster: u8, high: bool) void {
    const mask = thruster_masks[thruster];
    const port = io8(portd);
    if (high) {
        port.* |= mask;
    } else {
        port.* &= ~mask;
    }
}

/// Timer1 compare A. Raise each thruster output in turn, hold it for that
/// channel's pulse, then wait until the 20 ms servo frame is over.
export fn __vector_11() callconv(.avr_signal) void {
    const active = @as(*volatile i8, &active_thruster_pulse).*;
    if (active < 0) {
        writeTimer1(0);
    } else {
        writeThrusterPin(@intCast(active), false);
    }

    const next = active + 1;
    @as(*volatile i8, &active_thruster_pulse).* = next;
    if (next < thruster_count) {
        const ticks = @as(*volatile u16, &thruster_pulse_ticks[@intCast(next)]).*;
        writeOcr1a(readTimer1() +% ticks);
        writeThrusterPin(@intCast(next), true);
        return;
    }

    const refresh = microsecondsToTimerTicks(servo_refresh_us);
    const soon = readTimer1() +% 4;
    writeOcr1a(if (soon < refresh) refresh else soon);
    @as(*volatile i8, &active_thruster_pulse).* = -1;
}

pub fn neutralize() void {
    var thruster: u8 = 0;
    while (thruster < thruster_count) : (thruster += 1) {
        writeMicroseconds(thruster, pulse_neutral_us);
    }
}

pub fn apply(command: protocol.ThrusterCommand) void {
    var index: u8 = 0;
    while (index < thruster_count) : (index += 1) {
        const pulse: i32 = @as(i32, pulse_neutral_us) + command.delta_us[index];
        writeMicroseconds(index, @intCast(pulse));
    }
}

pub fn start() void {
    var thruster: u8 = 0;
    while (thruster < thruster_count) : (thruster += 1) {
        io8(ddrd).* |= thruster_masks[thruster];
        writeMicroseconds(thruster, pulse_neutral_us);
    }
    io8(tccr1a).* = 0;
    io8(tccr1b).* = 1 << 1;
    writeTimer1(0);
    writeOcr1a(4);
    io8(tifr1).* = 1 << 1;
    io8(timsk1).* |= 1 << 1;
}
