//! Proteus thruster firmware for the ATmega328P (Arduino Uno, 16 MHz).
//! Same protocol and Timer1 pulse scheduler as Proteus.ino, with no Arduino
//! core and no MicroZig. Registers are the datasheet data-space addresses.
//!
//! The Timer1 servo pulse scheduler is derived from Arduino's Servo library
//! AVR implementation, Copyright (c) 2009 Michael Margolis.
//! SPDX-License-Identifier: LGPL-2.1-or-later

const cpu_hz: u32 = 16_000_000;
const thruster_count: u8 = 6;

const sync_byte_0: u8 = 0xA5;
const sync_byte_1: u8 = 0x5A;
const ready_reply_type: u8 = 0x80;
const error_reply_type: u8 = 0xE0;
const serial_baud: u32 = 115200;
const command_timeout_ms: u32 = 500;
const startup_delay_ms: u32 = 5000;

const float_size: u8 = 4;
const header_size: u8 = 3;
const crc_size: u8 = 2;
const max_packet_size: u8 = header_size + float_size * thruster_count + crc_size;
const ready_reply_size: u8 = 5;
const error_reply_size: u8 = 7;

const command_min: f32 = -1.0;
const command_max: f32 = 1.0;
const pulse_neutral_us: u16 = 1500;
const pulse_delta_us: f32 = 100.0;
const servo_refresh_us: u16 = 20000;
const servo_prescaler: u32 = 8;
const servo_write_trim_us: u16 = 2;

const ErrorCode = enum(u8) {
    invalid_crc = 1,
    invalid_value = 2,
    invalid_count = 4,
    command_timeout = 9,
};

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
const tccr0a = 0x44;
const tccr0b = 0x45;
const timsk0 = 0x6E;
const sreg = 0x5F;
const ucsr0a = 0xC0;
const ucsr0b = 0xC1;
const ucsr0c = 0xC2;
const ubrr0l = 0xC4;
const ubrr0h = 0xC5;
const udr0 = 0xC6;

const rx_buffer_size: u8 = 64;
const rx_mask: u8 = rx_buffer_size - 1;

var thruster_pulse_ticks: [thruster_count]u16 = @splat(0);
var active_thruster_pulse: i8 = -1;

var packet_buffer: [max_packet_size]u8 = undefined;
var packet_length: u8 = 0;
var expected_packet_length: u8 = 0;
var last_valid_command_ms: u32 = 0;
var received_command = false;
var watchdog_tripped = false;

var timer0_millis: u32 = 0;
var timer0_fract: u8 = 0;

var rx_ring: [rx_buffer_size]u8 = undefined;
var rx_head: u8 = 0;
var rx_tail: u8 = 0;

fn io8(comptime address: u16) *volatile u8 {
    return @ptrFromInt(address);
}

fn cli() void {
    asm volatile ("cli" ::: .{ .memory = true });
}

fn sei() void {
    asm volatile ("sei" ::: .{ .memory = true });
}

fn millis() u32 {
    const saved = io8(sreg).*;
    cli();
    const now = @as(*volatile u32, &timer0_millis).*;
    io8(sreg).* = saved;
    return now;
}

fn delayMs(duration: u32) void {
    const start = millis();
    while (millis() -% start < duration) {}
}

fn microsecondsToTimerTicks(microseconds: u16) u16 {
    const cycles_per_us = cpu_hz / 1_000_000;
    return @intCast((cycles_per_us * @as(u32, microseconds)) / servo_prescaler);
}

fn writeThrusterTicks(thruster: u8, ticks: u16) void {
    const saved = io8(sreg).*;
    cli();
    @as(*volatile u16, &thruster_pulse_ticks[thruster]).* = ticks;
    io8(sreg).* = saved;
}

fn writeThrusterMicroseconds(thruster: u8, microseconds: u16) void {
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

/// Timer0 overflow. Same 1.024 ms step Arduino uses for millis() at 16 MHz.
export fn __vector_16() callconv(.avr_signal) void {
    const millis_ptr: *volatile u32 = &timer0_millis;
    const fract_ptr: *volatile u8 = &timer0_fract;
    var elapsed = millis_ptr.*;
    var fract = fract_ptr.*;
    elapsed +%= 1;
    fract += 3;
    if (fract >= 125) {
        fract -= 125;
        elapsed +%= 1;
    }
    fract_ptr.* = fract;
    millis_ptr.* = elapsed;
}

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

fn rxRead() ?u8 {
    const tail_ptr: *volatile u8 = &rx_tail;
    const tail = tail_ptr.*;
    if (tail == @as(*volatile u8, &rx_head).*) return null;
    const byte = rx_ring[tail];
    asm volatile ("" ::: .{ .memory = true });
    tail_ptr.* = (tail + 1) & rx_mask;
    return byte;
}

fn serialWrite(bytes: []const u8) void {
    for (bytes) |byte| {
        while (io8(ucsr0a).* & (1 << 5) == 0) {}
        io8(udr0).* = byte;
    }
}

/// 115200 8N1, U2X on, UBRR 16. That is Arduino's setting at 16 MHz.
fn serialBegin() void {
    io8(ucsr0a).* = 1 << 1;
    io8(ubrr0h).* = 0;
    io8(ubrr0l).* = 16;
    io8(ucsr0c).* = (1 << 2) | (1 << 1);
    io8(ucsr0b).* = (1 << 7) | (1 << 4) | (1 << 3);
}

fn readU16LE(data: []const u8) u16 {
    return @as(u16, data[0]) | (@as(u16, data[1]) << 8);
}

fn readF32LE(data: []const u8) f32 {
    const bits: u32 = @as(u32, data[0]) |
        (@as(u32, data[1]) << 8) |
        (@as(u32, data[2]) << 16) |
        (@as(u32, data[3]) << 24);
    return @bitCast(bits);
}

fn isFinite(value: f32) bool {
    const bits: u32 = @bitCast(value);
    return bits & 0x7f80_0000 != 0x7f80_0000;
}

fn crc16Ccitt(data: []const u8) u16 {
    var crc: u16 = 0xFFFF;
    for (data) |byte| {
        crc ^= @as(u16, byte) << 8;
        var bit: u8 = 0;
        while (bit < 8) : (bit += 1) {
            crc = if (crc & 0x8000 != 0) (crc << 1) ^ 0x1021 else crc << 1;
        }
    }
    return crc;
}

fn writeCrc(packet: []u8) void {
    const crc = crc16Ccitt(packet[2 .. packet.len - crc_size]);
    packet[packet.len - crc_size] = @truncate(crc);
    packet[packet.len - 1] = @truncate(crc >> 8);
}

fn sendReadyPacket() void {
    var packet = [ready_reply_size]u8{
        sync_byte_0,
        sync_byte_1,
        ready_reply_type,
        0,
        0,
    };
    writeCrc(&packet);
    serialWrite(&packet);
}

fn sendErrorPacket(error_code: ErrorCode, detail: u8) void {
    var packet = [error_reply_size]u8{
        sync_byte_0,
        sync_byte_1,
        error_reply_type,
        @intFromEnum(error_code),
        detail,
        0,
        0,
    };
    writeCrc(&packet);
    serialWrite(&packet);
}

fn neutralizeThrusters() void {
    var thruster: u8 = 0;
    while (thruster < thruster_count) : (thruster += 1) {
        writeThrusterMicroseconds(thruster, pulse_neutral_us);
    }
}

/// lroundf, halfway cases away from zero. thrust is already inside [-1, 1].
fn roundPulseOffset(thrust: f32) i32 {
    const scaled = pulse_delta_us * thrust;
    if (scaled >= 0) return @intFromFloat(scaled + 0.5);
    return @intFromFloat(scaled - 0.5);
}

fn applyThrusterPacket() void {
    const count = packet_buffer[2];
    const received_crc = readU16LE(packet_buffer[expected_packet_length - 2 .. expected_packet_length]);
    const calculated_crc = crc16Ccitt(packet_buffer[2 .. expected_packet_length - 2]);
    if (received_crc != calculated_crc) {
        neutralizeThrusters();
        sendErrorPacket(.invalid_crc, 0);
        return;
    }

    var thrust_values: [thruster_count]f32 = undefined;
    var index: u8 = 0;
    while (index < count) : (index += 1) {
        const offset = header_size + float_size * index;
        const thrust = readF32LE(packet_buffer[offset..][0..float_size]);
        if (!isFinite(thrust) or thrust < command_min or thrust > command_max) {
            neutralizeThrusters();
            sendErrorPacket(.invalid_value, index);
            return;
        }
        thrust_values[index] = thrust;
    }

    index = 0;
    while (index < count) : (index += 1) {
        const pulse: i32 = pulse_neutral_us + roundPulseOffset(thrust_values[index]);
        writeThrusterMicroseconds(index, @intCast(pulse));
    }
    last_valid_command_ms = millis();
    received_command = true;
    watchdog_tripped = false;
}

fn consumeSerialByte(value: u8) void {
    if (packet_length == 0) {
        if (value == sync_byte_0) {
            packet_buffer[packet_length] = value;
            packet_length += 1;
        }
        return;
    }

    if (packet_length == 1) {
        if (value == sync_byte_1) {
            packet_buffer[packet_length] = value;
            packet_length += 1;
        } else if (value != sync_byte_0) {
            packet_length = 0;
        }
        return;
    }

    packet_buffer[packet_length] = value;
    packet_length += 1;
    if (packet_length == header_size) {
        const count = packet_buffer[2];
        if (count != thruster_count) {
            neutralizeThrusters();
            sendErrorPacket(.invalid_count, count);
            packet_length = 0;
            expected_packet_length = 0;
            return;
        }
        expected_packet_length = header_size + float_size * count + crc_size;
    }

    if (expected_packet_length != 0 and packet_length == expected_packet_length) {
        applyThrusterPacket();
        packet_length = 0;
        expected_packet_length = 0;
    }
}

fn startMillisTimer() void {
    // Fast PWM, prescaler 64, overflow interrupt. COM bits stay clear, so
    // D5 and D6 remain GPIO for the thruster pulses.
    io8(tccr0a).* = (1 << 0) | (1 << 1);
    io8(tccr0b).* = (1 << 0) | (1 << 1);
    io8(timsk0).* = 1 << 0;
}

fn startThrusterTimer() void {
    io8(tccr1a).* = 0;
    io8(tccr1b).* = 1 << 1;
    writeTimer1(0);
    writeOcr1a(4);
    io8(tifr1).* = 1 << 1;
    io8(timsk1).* |= 1 << 1;
}

export fn main() callconv(.avr_gnu) noreturn {
    startMillisTimer();
    sei();
    serialBegin();

    var thruster: u8 = 0;
    while (thruster < thruster_count) : (thruster += 1) {
        io8(ddrd).* |= thruster_masks[thruster];
        writeThrusterMicroseconds(thruster, pulse_neutral_us);
    }
    startThrusterTimer();

    delayMs(startup_delay_ms);
    sendReadyPacket();

    while (true) {
        while (rxRead()) |byte| consumeSerialByte(byte);
        if (received_command and !watchdog_tripped and
            millis() -% last_valid_command_ms >= command_timeout_ms)
        {
            neutralizeThrusters();
            packet_length = 0;
            expected_packet_length = 0;
            watchdog_tripped = true;
            sendErrorPacket(.command_timeout, 0);
        }
    }
}
