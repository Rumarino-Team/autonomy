//! Linux serial driver for the stock HiWonder MentorPi A1 controller.
const std = @import("std");
const Io = std.Io;
const linux = std.os.linux;

pub const default_device: [:0]const u8 = "/dev/rrc";

const sync = [2]u8{ 0xaa, 0x55 };
const header_size = 4;
const max_frame_size = header_size + std.math.maxInt(u8) + 1;
const system_function = 0x00;
const motor_function = 0x03;
const pwm_servo_function = 0x04;
const imu_function = 0x07;
const function_count = 12;
const set_motor_speed = 0x01;
const set_pwm_position = 0x01;
const channel_count = 4;
const write_timeout_ms = 10;
const partial_frame_timeout = Io.Duration.fromMilliseconds(100);

pub const MotorSpeed = struct {
    /// Board motor ID, numbered 1 through 4.
    id: u8,
    rps: f32,
};

pub const ImuSample = struct {
    /// Board-native units and axis order.
    acceleration: [3]f32,
    angular_velocity: [3]f32,
    received_at: Io.Clock.Timestamp,
};

pub const BatterySample = struct { millivolts: u16, received_at: Io.Clock.Timestamp };

/// One owner calls the port methods and serializes outgoing packets.
pub const Port = struct {
    io: Io,
    file: Io.File,
    parser: Parser = .{},

    /// Open the supplied device, or `/dev/rrc` when `device` is null.
    /// Release the vendor driver's port handle before opening this one.
    pub fn open(io: Io, device: ?[:0]const u8) !Port {
        const path = device orelse default_device;
        if (path.len == 0 or std.mem.indexOfScalar(u8, path, 0) != null) return error.InvalidSerialPath;

        const fd: linux.fd_t = while (true) {
            const result = linux.open(path, .{ .ACCMODE = .RDWR, .NOCTTY = true, .NONBLOCK = true, .CLOEXEC = true }, 0);
            switch (linux.errno(result)) {
                .SUCCESS => break @intCast(result),
                .INTR => continue,
                .NOENT, .NODEV, .NXIO => return error.SerialDeviceNotFound,
                .ACCES, .PERM => return error.SerialAccessDenied,
                .BUSY => return error.SerialBusy,
                else => return error.SerialOpenFailed,
            }
        };
        const file: Io.File = .{ .handle = fd, .flags = .{ .nonblocking = true } };
        errdefer file.close(io);

        if (ttyIoctl(fd, linux.T.IOCEXCL, 0) != .SUCCESS) return error.SerialConfigureFailed;
        errdefer _ = ttyIoctl(fd, linux.T.IOCNXCL, 0);
        var settings = std.mem.zeroes(linux.termios);
        if (ttyIoctl(fd, linux.T.CGETS, @intFromPtr(&settings)) != .SUCCESS) return error.SerialConfigureFailed;
        settings.iflag = std.mem.zeroes(linux.tc_iflag_t);
        settings.oflag = std.mem.zeroes(linux.tc_oflag_t);
        settings.lflag = std.mem.zeroes(linux.tc_lflag_t);
        settings.cflag = .{ .CSIZE = .CS8, .CREAD = true, .CLOCAL = true, .HUPCL = settings.cflag.HUPCL };
        settings.cflag = @bitCast(@as(linux.tcflag_t, @bitCast(settings.cflag)) | @backingInt(linux.speed_t.B1000000));
        settings.cc[@backingInt(linux.V.MIN)] = 1;
        settings.cc[@backingInt(linux.V.TIME)] = 0;
        if (ttyIoctl(fd, linux.T.CSETS, @intFromPtr(&settings)) != .SUCCESS) return error.SerialConfigureFailed;

        // Match the HiWonder SDK's deasserted DTR and RTS defaults.
        const dtr_and_rts: c_int = 0x002 | 0x004;
        switch (ttyIoctl(fd, linux.T.IOCMBIC, @intFromPtr(&dtr_and_rts))) {
            .SUCCESS, .NOTTY, .INVAL => {}, // Some terminals lack modem control lines.
            else => return error.SerialConfigureFailed,
        }

        return .{ .io = io, .file = file };
    }

    pub fn close(self: *Port) void {
        // An older descriptor may keep the tty alive after our handle closes.
        _ = ttyIoctl(self.file.handle, linux.T.IOCNXCL, 0);
        self.file.close(self.io);
        self.* = undefined;
    }

    /// Apply the motor type and battery threshold used by the stock A1 driver.
    /// Keep the motors stopped throughout initialization.
    pub fn configureMentorPiA1(self: *Port) !void {
        try self.stopMotors();
        const motor_type = encodeFixed(motor_function, &.{ 0x05, 0x02 }); // JGB27
        const battery_level = encodeFixed(system_function, &.{ 0x01, 0xf4, 0x1a }); // 6900 mV
        for (0..2) |_| {
            try self.writeAll(&motor_type);
            try self.writeAll(&battery_level);
        }
        try self.stopMotors();
    }

    pub fn setMotorSpeeds(self: *Port, speeds: []const MotorSpeed) !void {
        var frame: [header_size + 2 + channel_count * 5 + 1]u8 = undefined;
        try self.writeAll(try encodeMotorSpeeds(&frame, speeds));
    }

    /// PWM servo IDs are numbered 1 through 4. Supply a calibrated pulse width.
    pub fn setSteering(self: *Port, servo_id: u8, pulse_us: u16, duration_ms: u16) !void {
        const frame = try encodeSteering(servo_id, pulse_us, duration_ms);
        try self.writeAll(&frame);
    }

    pub fn stopMotors(self: *Port) !void {
        try self.setMotorSpeeds(&stop_speeds);
    }

    /// Poll one bounded batch and return its newest valid IMU sample, if any.
    pub fn pollImu(self: *Port) !?ImuSample {
        var bytes: [512]u8 = undefined;
        const count = try self.readAvailable(&bytes);
        return self.parser.consume(bytes[0..count], .now(self.io, .awake));
    }

    pub fn battery(self: *const Port) ?BatterySample {
        return self.parser.battery;
    }

    fn readAvailable(self: *Port, bytes: []u8) !usize {
        const result = self.io.operateTimeout(.{
            .file_read_streaming = .{ .file = self.file, .data = &.{bytes} },
        }, .{ .duration = .{ .clock = .awake, .raw = .zero } }) catch |err| switch (err) {
            error.Timeout => return 0,
            error.Canceled => return error.Canceled,
            else => return error.SerialReadFailed,
        };
        const count = result.file_read_streaming catch |err| switch (err) {
            error.WouldBlock => return 0,
            error.EndOfStream, error.InputOutput, error.ConnectionResetByPeer, error.NotOpenForReading => return error.SerialDisconnected,
            else => return error.SerialReadFailed,
        };
        if (count == 0) return error.SerialDisconnected;
        return count;
    }

    fn writeAll(self: *Port, bytes: []const u8) !void {
        const deadline = Io.Clock.Timestamp.fromNow(self.io, .{ .clock = .awake, .raw = .fromMilliseconds(write_timeout_ms) });
        var remaining = bytes;
        while (remaining.len != 0) {
            if (deadline.durationFromNow(self.io).raw.nanoseconds <= 0) return error.SerialWriteTimeout;
            const result = self.io.operateTimeout(.{
                .file_write_streaming = .{ .file = self.file, .data = &.{remaining} },
            }, .{ .deadline = deadline }) catch |err| switch (err) {
                error.Timeout => continue,
                error.Canceled => return error.Canceled,
                else => return error.SerialWriteFailed,
            };
            const count = result.file_write_streaming catch |err| switch (err) {
                error.WouldBlock => continue,
                error.InputOutput, error.BrokenPipe, error.NoDevice, error.NotOpenForWriting => return error.SerialDisconnected,
                else => return error.SerialWriteFailed,
            };
            if (count == 0) return error.SerialDisconnected;
            remaining = remaining[count..];
        }
    }
};

fn ttyIoctl(fd: linux.fd_t, request: u32, arg: usize) linux.E {
    while (true) {
        const result = linux.errno(linux.ioctl(fd, request, arg));
        if (result != .INTR) return result;
    }
}

const stop_speeds = [channel_count]MotorSpeed{
    .{ .id = 1, .rps = 0 },
    .{ .id = 2, .rps = 0 },
    .{ .id = 3, .rps = 0 },
    .{ .id = 4, .rps = 0 },
};

fn encodeMotorSpeeds(buf: *[header_size + 2 + channel_count * 5 + 1]u8, speeds: []const MotorSpeed) ![]const u8 {
    if (speeds.len == 0 or speeds.len > channel_count) return error.InvalidMotorCount;
    const end = header_size + 2 + speeds.len * 5;
    buf[header_size..][0..2].* = .{ set_motor_speed, @intCast(speeds.len) };
    var seen: [channel_count]bool = @splat(false);
    for (speeds, 0..) |speed, index| {
        if (speed.id == 0 or speed.id > channel_count) return error.InvalidMotorId;
        if (!std.math.isFinite(speed.rps)) return error.InvalidMotorSpeed;
        const channel = speed.id - 1;
        if (seen[channel]) return error.DuplicateMotorId;
        seen[channel] = true;

        const offset = header_size + 2 + index * 5;
        buf[offset] = channel;
        std.mem.writeInt(u32, buf[offset + 1 ..][0..4], @bitCast(speed.rps), .little);
    }
    const frame = buf[0 .. end + 1];
    finishFrame(frame, motor_function);
    return frame;
}

fn encodeSteering(servo_id: u8, pulse_us: u16, duration_ms: u16) ![header_size + 7 + 1]u8 {
    if (servo_id == 0 or servo_id > channel_count) return error.InvalidServoId;
    var frame: [header_size + 7 + 1]u8 = undefined;
    const payload = frame[header_size..][0..7];
    payload[0] = set_pwm_position;
    std.mem.writeInt(u16, payload[1..3], duration_ms, .little);
    payload[3] = 1;
    payload[4] = servo_id;
    std.mem.writeInt(u16, payload[5..7], pulse_us, .little);
    finishFrame(&frame, pwm_servo_function);
    return frame;
}

fn encodeFixed(function: u8, comptime payload: []const u8) [header_size + payload.len + 1]u8 {
    var frame: [header_size + payload.len + 1]u8 = undefined;
    @memcpy(frame[header_size..][0..payload.len], payload);
    finishFrame(&frame, function);
    return frame;
}

fn finishFrame(frame: []u8, function: u8) void {
    frame[0..2].* = sync;
    frame[2] = function;
    frame[3] = @intCast(frame.len - header_size - 1);
    frame[frame.len - 1] = crc8(frame[sync.len .. frame.len - 1]);
}

fn crc8(bytes: []const u8) u8 {
    var crc: u8 = 0;
    for (bytes) |byte| {
        crc ^= byte;
        for (0..8) |_| crc = (crc >> 1) ^ (if (crc & 1 != 0) @as(u8, 0x8c) else 0);
    }
    return crc;
}

const Parser = struct {
    const imu_payload_size = 6 * @sizeOf(f32);

    bytes: [max_frame_size]u8 = undefined,
    len: usize = 0,
    started_at: Io.Clock.Timestamp = undefined,
    battery: ?BatterySample = null,

    fn consume(self: *Parser, bytes: []const u8, now: Io.Clock.Timestamp) ?ImuSample {
        var latest: ?ImuSample = null;
        if (self.len != 0 and self.started_at.durationTo(now).raw.nanoseconds >= partial_frame_timeout.nanoseconds) {
            // An interrupted frame can contain the start of a later report.
            self.discardPrefix(1, now);
            while (self.nextImu(now)) |sample| latest = sample;
        }
        for (bytes) |byte| {
            if (self.len == 0) self.started_at = now;
            self.bytes[self.len] = byte;
            self.len += 1;
            while (self.nextImu(now)) |sample| latest = sample;
        }
        return latest;
    }

    fn discardPrefix(self: *Parser, count: usize, now: Io.Clock.Timestamp) void {
        const remaining = self.bytes[count..self.len];
        std.mem.copyForwards(u8, self.bytes[0..remaining.len], remaining);
        self.len = remaining.len;
        self.started_at = now;
    }

    fn nextImu(self: *Parser, now: Io.Clock.Timestamp) ?ImuSample {
        while (self.len != 0) {
            if (self.bytes[0] != sync[0] or (self.len >= 2 and self.bytes[1] != sync[1])) {
                self.discardPrefix(1, now);
                continue;
            }
            if (self.len < header_size) return null;

            const function = self.bytes[2];
            const payload_len: usize = self.bytes[3];
            if (function >= function_count or (function == imu_function and payload_len != imu_payload_size)) {
                self.discardPrefix(1, now);
                continue;
            }
            const end = header_size + payload_len;
            if (self.len <= end) return null;
            if (crc8(self.bytes[sync.len..end]) != self.bytes[end]) {
                self.discardPrefix(1, now);
                continue;
            }
            if (function != imu_function) {
                if (function == system_function and payload_len == 3 and self.bytes[header_size] == 0x04) {
                    const millivolts = std.mem.readInt(u16, self.bytes[header_size + 1 ..][0..2], .little);
                    if (millivolts != 0) self.battery = .{ .millivolts = millivolts, .received_at = now };
                }
                self.discardPrefix(end + 1, now);
                continue;
            }

            var values: [6]f32 = undefined;
            for (&values, 0..) |*value, index| {
                value.* = @bitCast(std.mem.readInt(u32, self.bytes[header_size + index * 4 ..][0..4], .little));
            }
            self.discardPrefix(end + 1, now);
            for (values) |value| {
                if (!std.math.isFinite(value)) break;
            } else return .{ .acceleration = values[0..3].*, .angular_velocity = values[3..6].*, .received_at = now };
        }
        return null;
    }
};

const drive_packet = "\xaa\x55\x03\x0c\x01\x02\x01\x00\x00\x00\x3f\x03\x00\x00\x40\xbf\xe5";
const stop_packet = "\xaa\x55\x03\x16\x01\x04\x00\x00\x00\x00\x00\x01\x00\x00\x00\x00\x02\x00\x00\x00\x00\x03\x00\x00\x00\x00\x07";
const steering_packet = "\xaa\x55\x04\x07\x01\x32\x00\x01\x03\xdc\x05\x8d";
const imu_packet = "\xaa\x55\x07\x18\x00\x00\x80\x3e\x00\x00\x00\xbf\x00\x00\x80\x3f\x00\x00\x20\xc1\x00\x00\xa0\x41\x00\x00\xf0\x41\xf1";
const system_packet = "\xaa\x55\x00\x03\x04\x48\x22\x64";
const drive_speeds = [_]MotorSpeed{ .{ .id = 2, .rps = 0.5 }, .{ .id = 4, .rps = -0.75 } };

test "motor and steering commands match HiWonder packet bytes" {
    var frame: [stop_packet.len]u8 = undefined;
    try std.testing.expectEqualSlices(u8, drive_packet, try encodeMotorSpeeds(&frame, &drive_speeds));
    try std.testing.expectEqualSlices(u8, stop_packet, try encodeMotorSpeeds(&frame, &stop_speeds));
    try std.testing.expectEqualSlices(u8, steering_packet, &(try encodeSteering(3, 1500, 50)));
    try std.testing.expectError(error.InvalidMotorId, encodeMotorSpeeds(&frame, &.{.{ .id = 0, .rps = 0 }}));
    try std.testing.expectError(error.InvalidMotorSpeed, encodeMotorSpeeds(&frame, &.{.{ .id = 1, .rps = std.math.nan(f32) }}));
    try std.testing.expectError(error.InvalidServoId, encodeSteering(5, 1500, 50));
}

test "receive parser recovers after corrupt and truncated packets" {
    var parser: Parser = .{};
    const now: Io.Clock.Timestamp = .now(std.testing.io, .awake);
    var bad_crc = imu_packet.*;
    bad_crc[bad_crc.len - 1] ^= 1;
    try std.testing.expectEqual(null, parser.consume(&bad_crc, now));
    try std.testing.expectEqual(null, parser.consume(system_packet, now));
    try std.testing.expectEqual(null, parser.consume("\xaa\x55\x00\xff" ++ imu_packet, now));
    const after_timeout = now.addDuration(.{ .clock = .awake, .raw = partial_frame_timeout });
    const sample = parser.consume(&.{}, after_timeout) orelse return error.MissingImu;
    try std.testing.expectEqual([3]f32{ 0.25, -0.5, 1 }, sample.acceleration);
    try std.testing.expectEqual([3]f32{ -10, 20, 30 }, sample.angular_velocity);
    try std.testing.expectEqual(after_timeout, sample.received_at);
}

test "battery reports are decoded alongside IMU and corrupt reports ignored" {
    var parser: Parser = .{};
    const now: Io.Clock.Timestamp = .now(std.testing.io, .awake);
    try std.testing.expectEqual(null, parser.consume(system_packet[0..3], now));
    try std.testing.expectEqual(null, parser.battery);
    try std.testing.expectEqual(null, parser.consume(system_packet[3..], now));
    try std.testing.expectEqual(@as(u16, 8776), parser.battery.?.millivolts);
    var bad = system_packet.*;
    bad[5] ^= 1;
    _ = parser.consume(&bad, now);
    try std.testing.expectEqual(@as(u16, 8776), parser.battery.?.millivolts);
    const imu = parser.consume(imu_packet, now);
    try std.testing.expect(imu != null);
    try std.testing.expectEqual(@as(u16, 8776), parser.battery.?.millivolts);
}

test "a pseudoterminal can reopen and carry commands and fragmented IMU reports" {
    const io = std.testing.io;
    const master_result = linux.open("/dev/ptmx", .{ .ACCMODE = .RDWR, .NOCTTY = true, .NONBLOCK = true, .CLOEXEC = true }, 0);
    try std.testing.expectEqual(linux.E.SUCCESS, linux.errno(master_result));
    const master: Io.File = .{ .handle = @intCast(master_result), .flags = .{ .nonblocking = true } };
    var master_open = true;
    defer if (master_open) master.close(io);
    const unlock: c_int = 0;
    try std.testing.expectEqual(linux.E.SUCCESS, ttyIoctl(master.handle, linux.T.IOCSPTLCK, @intFromPtr(&unlock)));
    var index: c_uint = undefined;
    try std.testing.expectEqual(linux.E.SUCCESS, ttyIoctl(master.handle, linux.T.IOCGPTN, @intFromPtr(&index)));
    var path_buf: [32]u8 = undefined;
    const path = try std.fmt.bufPrintSentinel(&path_buf, "/dev/pts/{d}", .{index}, 0);
    var port = blk: {
        // Model a pre-existing passive owner, such as the Pi's Wi-Fi helper.
        const holder_result = linux.open(path, .{ .ACCMODE = .RDWR, .NOCTTY = true, .NONBLOCK = true, .CLOEXEC = true }, 0);
        try std.testing.expectEqual(linux.E.SUCCESS, linux.errno(holder_result));
        const holder: Io.File = .{ .handle = @intCast(holder_result), .flags = .{ .nonblocking = true } };
        defer holder.close(io);
        var first = try Port.open(io, path);
        first.close();
        break :blk try Port.open(io, path);
    };
    defer port.close();

    try std.testing.expectEqual(null, try port.pollImu());
    const split = 8;
    const deadline: Io.Clock.Timestamp = .fromNow(io, .{ .clock = .awake, .raw = .fromSeconds(1) });
    try std.testing.expectEqual(split, linux.write(master.handle, imu_packet.ptr, split));
    while (port.parser.len < split) {
        if (deadline.durationFromNow(io).raw.nanoseconds <= 0) return error.IncompleteRead;
        try std.testing.expectEqual(null, try port.pollImu());
        if (port.parser.len < split) try Io.sleep(io, .fromMilliseconds(1), .awake);
    }
    try port.setSteering(3, 1500, 50);
    try port.setMotorSpeeds(&drive_speeds);
    try port.stopMotors();
    try port.configureMentorPiA1();
    try std.testing.expectEqual(imu_packet.len - split, linux.write(master.handle, imu_packet[split..].ptr, imu_packet.len - split));

    const setup = "\xaa\x55\x03\x02\x05\x02\x84" ++ "\xaa\x55\x00\x03\x01\xf4\x1a\x62";
    const expected_output = steering_packet ++ drive_packet ++ stop_packet ++ stop_packet ++ setup ++ setup ++ stop_packet;
    var output: [expected_output.len]u8 = undefined;
    var received: usize = 0;
    while (received < output.len) {
        const result = try io.operateTimeout(.{
            .file_read_streaming = .{ .file = master, .data = &.{output[received..]} },
        }, .{ .deadline = deadline });
        const count = try result.file_read_streaming;
        if (count == 0) return error.IncompleteWrite;
        received += count;
    }
    try std.testing.expectEqualSlices(u8, expected_output, &output);

    const sample = while (deadline.durationFromNow(io).raw.nanoseconds > 0) {
        if (try port.pollImu()) |sample| break sample;
        try Io.sleep(io, .fromMilliseconds(1), .awake);
    } else return error.MissingImu;
    try std.testing.expectEqual([3]f32{ 0.25, -0.5, 1 }, sample.acceleration);
    try std.testing.expectEqual([3]f32{ -10, 20, 30 }, sample.angular_velocity);

    master.close(io);
    master_open = false;
    try std.testing.expectError(error.SerialDisconnected, port.pollImu());
    try std.testing.expectError(error.SerialDisconnected, port.stopMotors());
}
