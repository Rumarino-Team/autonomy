//! Serial protocol shared by the ATmega328P firmware (src/mcu_main.zig,
//! src/drivers/McuDrivers.zig) and the Linux runtime (src/drivers/LinuxDrivers.zig).
//! Commands are [0xA5 0x5A][packed PWM deltas][u16 LE CRC-16/CCITT of the payload].
//! Replies are [0xA5 0x5A][type][body][u16 LE CRC-16/CCITT of type + body].
//! No std: this file is compiled for the ATmega328P as well as the host.

pub const sync_byte_0: u8 = 0xA5;
pub const sync_byte_1: u8 = 0x5A;
pub const serial_baud: u32 = 115200;
/// The firmware neutralizes every thruster when no valid command arrives for this long.
pub const command_timeout_ms: u32 = 500;

pub const thruster_count: u8 = 6;
/// Neutral ESC pulse. The firmware adds this to every received delta.
pub const pulse_neutral_us: u16 = 1500;
/// Compile-time PWM span. Host sends signed deltas in [-pulse_max_delta_us, pulse_max_delta_us].
pub const pulse_max_delta_us: u16 = 400;

pub const command_header_size: u8 = 2;
/// Reply header: sync bytes plus the type byte.
pub const header_size: u8 = 3;
pub const crc_size: u8 = 2;

/// Bits needed for the unsigned offset values `0 .. 2 * pulse_max_delta_us`.
pub const delta_bits: u8 = bitsForMaxInclusive(pulse_max_delta_us * 2);
pub const payload_size: u8 = @intCast((@as(u16, delta_bits) * thruster_count + 7) / 8);

comptime {
    if (pulse_max_delta_us == 0) @compileError("pulse_max_delta_us must be positive");
    if (pulse_max_delta_us > 1000) @compileError("pulse_max_delta_us is too large for the ESC pulse range");
    if (delta_bits == 0 or delta_bits > 16) @compileError("delta_bits must fit in a u16 field");
}

pub const ErrorCode = enum(u8) {
    invalid_crc = 1,
    invalid_value = 2,
    invalid_count = 4,
    command_timeout = 9,
    _,
};

/// Robot -> firmware. One signed PWM delta per thruster, in microseconds.
pub const ThrusterCommand = struct {
    pub const size: u8 = command_header_size + payload_size + crc_size;

    delta_us: [thruster_count]i16,

    pub fn encode(self: *const ThrusterCommand, out: *[size]u8) void {
        out[0] = sync_byte_0;
        out[1] = sync_byte_1;
        packDeltas(&self.delta_us, out[command_header_size..][0..payload_size]);
        writeCrc(out);
    }

    pub const Decoded = union(enum) {
        command: ThrusterCommand,
        invalid_crc,
        /// Index of the first out-of-range delta.
        invalid_value: u8,
    };

    /// Expects a complete command packet of `size` bytes.
    pub fn decode(packet: *const [size]u8) Decoded {
        if (readU16LE(packet[size - crc_size ..][0..crc_size]) != crc16Ccitt(packet[command_header_size .. size - crc_size])) return .invalid_crc;
        var command: ThrusterCommand = undefined;
        if (unpackDeltas(packet[command_header_size..][0..payload_size], &command.delta_us)) |index| {
            return .{ .invalid_value = index };
        }
        return .{ .command = command };
    }
};

/// Firmware -> robot, once its startup delay is over.
pub const ReadyReply = struct {
    pub const type_byte: u8 = 0x80;
    pub const size: u8 = 5;

    pub fn encode(out: *[size]u8) void {
        out[0] = sync_byte_0;
        out[1] = sync_byte_1;
        out[2] = type_byte;
        writeCrc(out);
    }
};

/// Firmware -> robot. Sent after the firmware neutralized the thrusters.
pub const ErrorReply = struct {
    pub const type_byte: u8 = 0xE0;
    pub const size: u8 = 7;

    code: ErrorCode,
    detail: u8,

    pub fn encode(self: *const ErrorReply, out: *[size]u8) void {
        out[0] = sync_byte_0;
        out[1] = sync_byte_1;
        out[2] = type_byte;
        out[3] = @intFromEnum(self.code);
        out[4] = self.detail;
        writeCrc(out);
    }
};

pub const max_reply_size = ErrorReply.size;

pub const Reply = union(enum) {
    ready,
    err: ErrorReply,
};

/// Total size of a reply with this type byte, or null if the type is unknown.
pub fn replySize(type_byte: u8) ?u8 {
    return switch (type_byte) {
        ReadyReply.type_byte => ReadyReply.size,
        ErrorReply.type_byte => ErrorReply.size,
        else => null,
    };
}

/// Decodes a complete reply of `replySize(packet[2])` bytes; null on a bad CRC or unknown type.
pub fn decodeReply(packet: []const u8) ?Reply {
    if (packet.len < header_size) return null;
    const size = replySize(packet[2]) orelse return null;
    if (size != packet.len) return null;
    const end = packet.len - crc_size;
    if (readU16LE(packet[end..][0..crc_size]) != crc16Ccitt(packet[2..end])) return null;
    if (packet[2] == ReadyReply.type_byte) return .ready;
    return .{ .err = .{ .code = @enumFromInt(packet[3]), .detail = packet[4] } };
}

/// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection.
pub fn crc16Ccitt(data: []const u8) u16 {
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

/// Writes the CRC of everything between the sync bytes and the CRC itself.
fn writeCrc(packet: []u8) void {
    const end = packet.len - crc_size;
    writeU16LE(packet[end..][0..crc_size], 
    crc16Ccitt(packet[command_header_size..end]));
}

fn bitsForMaxInclusive(max_inclusive: u16) u8 {
    var bits: u8 = 0;
    var remaining = max_inclusive;
    while (remaining != 0) {
        remaining >>= 1;
        bits += 1;
    }
    return if (bits == 0) 1 else bits;
}

fn packDeltas(deltas: *const [thruster_count]i16, out: *[payload_size]u8) void {
    for (out) |*byte| byte.* = 0;
    var bit_index: u16 = 0;
    for (deltas) |delta| {
        const wire: u16 = @intCast(@as(i32, delta) + pulse_max_delta_us);
        var bit: u8 = 0;
        while (bit < delta_bits) : (bit += 1) {
            if ((wire >> @intCast(bit)) & 1 != 0) {
                const byte_index: usize = @intCast(bit_index / 8);
                const bit_in_byte: u3 = @intCast(bit_index % 8);
                out[byte_index] |= @as(u8, 1) << bit_in_byte;
            }
            bit_index += 1;
        }
    }
}

/// Returns the index of the first out-of-range field, or null on success.
fn unpackDeltas(payload: *const [payload_size]u8, deltas: *[thruster_count]i16) ?u8 {
    const wire_max: u16 = pulse_max_delta_us * 2;
    var bit_index: u16 = 0;
    for (deltas, 0..) |*delta, i| {
        var wire: u16 = 0;
        var bit: u8 = 0;
        while (bit < delta_bits) : (bit += 1) {
            const byte_index: usize = @intCast(bit_index / 8);
            const bit_in_byte: u3 = @intCast(bit_index % 8);
            if ((payload[byte_index] >> bit_in_byte) & 1 != 0) {
                wire |= @as(u16, 1) << @intCast(bit);
            }
            bit_index += 1;
        }
        if (wire > wire_max) return @intCast(i);
        delta.* = @as(i16, @intCast(wire)) - @as(i16, @intCast(pulse_max_delta_us));
    }
    return null;
}

fn readU16LE(data: *const [2]u8) u16 {
    return @as(u16, data[0]) | (@as(u16, data[1]) << 8);
}

fn writeU16LE(out: *[2]u8, value: u16) void {
    out[0] = @truncate(value);
    out[1] = @truncate(value >> 8);
}
