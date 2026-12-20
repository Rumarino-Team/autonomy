//! Serial protocol shared by the Proteus firmware (src/arduino/sketches/Proteus/Proteus.zig)
//! and the runtime (src/microcontroller/micro.zig).
//! Every packet is [0xA5 0x5A][type or count][body][u16 LE CRC-16/CCITT of type/count + body].
//! No std: this file is compiled for the ATmega328P as well as the host.

pub const sync_byte_0: u8 = 0xA5;
pub const sync_byte_1: u8 = 0x5A;
pub const serial_baud: u32 = 115200;
/// The firmware neutralizes every thruster when no valid command arrives for this long.
pub const command_timeout_ms: u32 = 500;

pub const thruster_count: u8 = 6;
pub const command_min: f32 = -1.0;
pub const command_max: f32 = 1.0;

pub const header_size: u8 = 3;
pub const float_size: u8 = 4;
pub const crc_size: u8 = 2;

pub const ErrorCode = enum(u8) {
    invalid_crc = 1,
    invalid_value = 2,
    invalid_count = 4,
    command_timeout = 9,
    _,
};

/// Robot -> firmware. One thrust per thruster, each in [command_min, command_max].
pub const ThrusterCommand = struct {
    pub const size: u8 = header_size + float_size * thruster_count + crc_size;

    thrust: [thruster_count]f32,

    pub fn encode(self: *const ThrusterCommand, out: *[size]u8) void {
        out[0] = sync_byte_0;
        out[1] = sync_byte_1;
        out[2] = thruster_count;
        for (self.thrust, 0..) |value, i| writeF32LE(out[header_size + float_size * i ..][0..float_size], value);
        writeCrc(out);
    }

    pub const Decoded = union(enum) {
        command: ThrusterCommand,
        invalid_crc,
        /// Index of the first non-finite or out-of-range thrust.
        invalid_value: u8,
    };

    /// Expects a complete packet whose count byte was already checked against `thruster_count`.
    pub fn decode(packet: *const [size]u8) Decoded {
        if (readU16LE(packet[size - crc_size ..][0..crc_size]) != crc16Ccitt(packet[2 .. size - crc_size])) return .invalid_crc;
        var command: ThrusterCommand = undefined;
        for (&command.thrust, 0..) |*value, i| {
            value.* = readF32LE(packet[header_size + float_size * i ..][0..float_size]);
            if (!isFinite(value.*) or value.* < command_min or value.* > command_max) return .{ .invalid_value = @intCast(i) };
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
    writeU16LE(packet[end..][0..crc_size], crc16Ccitt(packet[2..end]));
}

pub fn isFinite(value: f32) bool {
    const bits: u32 = @bitCast(value);
    return bits & 0x7f80_0000 != 0x7f80_0000;
}

fn readU16LE(data: *const [2]u8) u16 {
    return @as(u16, data[0]) | (@as(u16, data[1]) << 8);
}

fn writeU16LE(out: *[2]u8, value: u16) void {
    out[0] = @truncate(value);
    out[1] = @truncate(value >> 8);
}

fn readF32LE(data: *const [4]u8) f32 {
    const bits: u32 = @as(u32, data[0]) |
        (@as(u32, data[1]) << 8) |
        (@as(u32, data[2]) << 16) |
        (@as(u32, data[3]) << 24);
    return @bitCast(bits);
}

fn writeF32LE(out: *[4]u8, value: f32) void {
    const bits: u32 = @bitCast(value);
    out[0] = @truncate(bits);
    out[1] = @truncate(bits >> 8);
    out[2] = @truncate(bits >> 16);
    out[3] = @truncate(bits >> 24);
}

test "thruster command round trip" {
    const std = @import("std");
    const sent: ThrusterCommand = .{ .thrust = .{ 0.5, -0.25, 1, 0, -1, 0.125 } };
    var packet: [ThrusterCommand.size]u8 = undefined;
    sent.encode(&packet);
    try std.testing.expectEqual(sent, ThrusterCommand.decode(&packet).command);

    packet[5] ^= 1;
    try std.testing.expectEqual(ThrusterCommand.Decoded.invalid_crc, ThrusterCommand.decode(&packet));

    const too_big: ThrusterCommand = .{ .thrust = .{ 0, 0, 2, 0, 0, 0 } };
    too_big.encode(&packet);
    try std.testing.expectEqual(ThrusterCommand.Decoded{ .invalid_value = 2 }, ThrusterCommand.decode(&packet));
}

test "replies round trip" {
    const std = @import("std");
    var ready: [ReadyReply.size]u8 = undefined;
    ReadyReply.encode(&ready);
    try std.testing.expectEqual(Reply.ready, decodeReply(&ready).?);

    var err: [ErrorReply.size]u8 = undefined;
    (ErrorReply{ .code = .command_timeout, .detail = 3 }).encode(&err);
    try std.testing.expectEqual(Reply{ .err = .{ .code = .command_timeout, .detail = 3 } }, decodeReply(&err).?);

    err[3] ^= 1;
    try std.testing.expectEqual(null, decodeReply(&err));
}
