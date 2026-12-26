const builtin = @import("builtin");
const std = @import("std");
const context = @import("../../Context.zig");
const State = context.State;
const Configuration = context.Configuration;
const protocol = @import("protocol.zig");





/// Serial link with the thruster microcontroller. `serial` is null when no device is configured.
pub const MicroControllerContext = struct {
    io: std.Io = undefined,
    serial: ?SerialDriver = null,
    tx_buffer: [ThrusterCommand.size]u8 = undefined,
    /// Partial firmware reply, accumulated across ticks.
    reply: [max_reply_size]u8 = undefined,
    reply_len: u8 = 0,
    /// Set once the firmware sends its ready packet after its startup delay.
    ready: bool = false,
    last_error: ?FirmwareError = null,
    last_error_detail: u8 = 0,
    sent_commands: u32 = 0,
    /// Ticks whose command was skipped because the previous one was still being written.
    skipped_commands: u32 = 0,
    bad_replies: u32 = 0,
};



const no_wait: std.Io.Timeout = .{ .duration = .{ .clock = .awake, .raw = .zero } };

pub const FirmwareError = protocol.ErrorCode;
pub const max_reply_size = protocol.max_reply_size;

/// Host side of `protocol.ThrusterCommand`: built from the controller output.
/// The firmware neutralizes every thruster if no valid command arrives for `protocol.command_timeout_ms`.
pub const ThrusterCommand = struct {
    pub const size = protocol.ThrusterCommand.size;

    bytes: [size]u8,

    pub fn encode(state: *const State) ThrusterCommand {
        //  Take the data from the state
        // and convert borrow the data  so that it can be trasnfered through serial
        return fromThrusters(state.control.thrusters[0..protocol.thruster_count]);
    }

    /// Non-finite values become 0 and the rest are clamped to [-1, 1], so the firmware
    /// never rejects the packet and neutralizes the thrusters because of one bad value.
    pub fn fromThrusters(thrusters: *const [protocol.thruster_count]f64) ThrusterCommand {
        var packet: protocol.ThrusterCommand = undefined;
        for (thrusters, &packet.thrust) |value, *thrust| {
            thrust.* = if (std.math.isFinite(value)) @floatCast(std.math.clamp(value, protocol.command_min, protocol.command_max)) else 0;
        }
        var command: ThrusterCommand = undefined;
        packet.encode(&command.bytes);
        return command;
    }
};

/// Opens the serial link when `config.serial_device` is set.
/// Only Proteus has thruster firmware (src/arduino/sketches/Proteus).
pub fn init(state: *State, io: std.Io) !void {
    const mc = &state.micro;
    mc.io = io;
    if (comptime Configuration.serial_device == null) return;
    const path = comptime Configuration.serial_device.?;
    if (Configuration.robot != .proteus) return error.NoFirmwareForRobot;
    mc.serial = try serialOpen(io, path, Configuration.serial_baud, &mc.tx_buffer, mc.reply[0..0]);
}

/// Commands neutral thrust before closing, so the robot does not wait for the firmware's timeout.
pub fn deinit(state: *State) void {
    const mc = &state.micro;
    const serial = if (mc.serial) |*open| open else return;
    if (!serial.busy() and !serial.tx_failed) {
        const neutral = ThrusterCommand.fromThrusters(&@splat(0));
        writeAllBlocking(serial.file, &neutral.bytes) catch {};
    }
    serial.close(mc.io);
    mc.serial = null;
}

/// Sends this tick's thruster command and reads any firmware replies.
/// If the previous command is still being written, this tick's command is skipped.
fn sendThrusters(state: *State) !void {
    const mc = &state.micro;
    const serial = if (mc.serial) |*open| open else return;
    try serial.progress(mc.io);
    if (serial.busy()) {
        mc.skipped_commands += 1;
    } else {
        try serial.sendRaw(mc.io, &ThrusterCommand.encode(state).bytes);
        mc.sent_commands += 1;
    }
    try readReplies(mc, serial);
}

fn readReplies(mc: *MicroControllerContext, serial: *SerialDriver) !void {
    while (try readReplyBatch(mc, serial)) {}
}

pub fn pollReply(state: *State) !void {
    const mc = &state.micro;
    const serial = if (mc.serial) |*open| open else return;
    _ = try readReplyBatch(mc, serial);
}

fn readReplyBatch(mc: *MicroControllerContext, serial: *SerialDriver) !bool {
    var buf: [64]u8 = undefined;
    const n = try serial.read(mc.io, &buf);
    for (buf[0..n]) |byte| consumeReplyByte(mc, byte);
    return n != 0;
}

/// Same sync-byte state machine as the firmware's consumeSerialByte.
fn consumeReplyByte(mc: *MicroControllerContext, byte: u8) void {
    switch (mc.reply_len) {
        0 => if (byte != protocol.sync_byte_0) return,
        1 => if (byte != protocol.sync_byte_1) {
            if (byte != protocol.sync_byte_0) mc.reply_len = 0;
            return;
        },
        2 => if (protocol.replySize(byte) == null) {
            mc.bad_replies += 1;
            mc.reply_len = 0;
            return;
        },
        else => {},
    }
    mc.reply[mc.reply_len] = byte;
    mc.reply_len += 1;
    if (mc.reply_len < protocol.header_size) return;
    const size = protocol.replySize(mc.reply[2]).?;
    if (mc.reply_len < size) return;
    mc.reply_len = 0;

    switch (protocol.decodeReply(mc.reply[0..size]) orelse {
        mc.bad_replies += 1;
        return;
    }) {
        .ready => mc.ready = true,
        .err => |reply| {
            mc.last_error = reply.code;
            mc.last_error_detail = reply.detail;
            std.log.warn("thruster firmware error {d} (detail {d})", .{ @intFromEnum(reply.code), reply.detail });
        },
    }
}

pub fn MicroController(state: *State) !void {
    switch (Configuration.platform) {
        .LinuxJetson, .LinuxLaptop => try sendThrusters(state),
        // SimulationWorldTick reads state.control.thrusters directly.
        .LinuxSimulator, .SimFuzzing => {},
    }
}

/// Framed serial messages use [u16 little-endian payload length][payload].
/// The payload is a specific message such as `ThrusterCommand`, encoded by its own code.
/// The caller owns both byte buffers. They must be disjoint and must outlive
/// this driver. Do not use them for other work while the driver is alive.
/// One writer and one reader; do not mix raw I/O and framed I/O in the same
/// direction or copy a live driver. No heap allocation or retained source pointer.
pub const SerialDriver = struct {
    file: std.Io.File,
    tx_buffer: []u8,
    rx_buffer: []u8,

    tx_len: usize = 0,
    tx_pos: usize = 0,
    rx_filled: usize = 0,
    rx_frame_len: usize = 0,
    tx_failed: bool = false,
    rx_failed: bool = false,

    /// Raw non-blocking read. Zero means no progress (VMIN=VTIME=0).
    pub fn read(self: *SerialDriver, io: std.Io, buf: []u8) !usize {
        if (buf.len == 0) return 0;
        return streamOnce(io, "file_read_streaming", .{ .file = self.file, .data = &.{buf} });
    }

    /// Raw non-blocking write. Zero means no progress.
    pub fn write(self: *SerialDriver, io: std.Io, bytes: []const u8) !usize {
        if (bytes.len == 0) return 0;
        return streamOnce(io, "file_write_streaming", .{ .file = self.file, .data = &.{bytes} });
    }

    /// True while a previously submitted snapshot has unsent bytes.
    pub fn busy(self: *const SerialDriver) bool {
        return self.tx_len != 0;
    }

    /// Non-blocking submit: snapshot then attempt one write. Success means
    /// the message was accepted by this driver, NOT necessarily by the kernel.
    /// If another message is pending, return WouldBlock without overwriting it.
    pub fn send(self: *SerialDriver, io: std.Io, payload: []const u8) !void {
        if (self.tx_failed) return error.StreamDesynchronized;
        if (self.busy()) return error.WouldBlock;
        self.tx_len = (try self.encodeFrame(payload)).len;
        self.tx_pos = 0;
        try self.progress(io);
    }

    /// Like `send`, but for bytes that carry their own framing (such as `ThrusterCommand`):
    /// no length prefix is added.
    pub fn sendRaw(self: *SerialDriver, io: std.Io, bytes: []const u8) !void {
        if (self.tx_failed) return error.StreamDesynchronized;
        if (self.busy()) return error.WouldBlock;
        if (bytes.len == 0) return;
        if (self.tx_buffer.len < bytes.len) return error.BufferTooSmall;
        @memcpy(self.tx_buffer[0..bytes.len], bytes);
        self.tx_len = bytes.len;
        self.tx_pos = 0;
        try self.progress(io);
    }

    /// One non-blocking write of the existing snapshot; no new data is encoded.
    /// A call with no pending frame is a no-op. Call once per runtime iteration.
    pub fn progress(self: *SerialDriver, io: std.Io) !void {
        if (self.tx_failed) return error.StreamDesynchronized;
        if (!self.busy()) return;
        const pending = self.tx_buffer[self.tx_pos..self.tx_len];
        const n = self.write(io, pending) catch |err| {
            if (temporary(err)) return;
            self.tx_failed = true;
            return err;
        };
        if (n > pending.len) {
            self.tx_failed = true;
            return error.InvalidDriverResult;
        }
        self.tx_pos += n;
        if (self.tx_pos == self.tx_len) {
            self.tx_pos = 0;
            self.tx_len = 0;
        }
    }

    /// Blocking send: the caller must keep the payload unchanged until return.
    /// Writes the prefix and then the payload directly; the TX buffer is not used.
    /// Waits for kernel acceptance, not for physical UART drain. This Linux
    /// path uses poll/write directly and does not use std.Io cancellation.
    /// A stalled port has a 1000 ms readiness-wait timeout, not a total deadline.
    /// Never interleave with a pending non-blocking message.
    pub fn sendBlocking(self: *SerialDriver, payload: []const u8) !void {
        if (self.tx_failed) return error.StreamDesynchronized;
        if (self.busy()) return error.WouldBlock;
        const frame_len = try serialFrameSize(payload.len);
        var prefix: [2]u8 = undefined;
        std.mem.writeInt(u16, &prefix, @intCast(frame_len - 2), .little);
        // Conservatively poison TX on any write failure: the receiver
        // might already have received an incomplete frame.
        errdefer self.tx_failed = true;
        try writeAllBlocking(self.file, &prefix);
        try writeAllBlocking(self.file, payload);
    }

    /// Read at most one prefix and one body segment. Return true only after a
    /// complete frame was copied into `destination`, whose length is the expected
    /// payload length. Keep the same length while receiving a partial frame.
    /// The length prefix is not authenticated/CRC-protected, so a framing error
    /// can mean alignment was lost: RX is poisoned and recovery must be
    /// coordinated with the peer. Validating the payload is the caller's job.
    pub fn receive(self: *SerialDriver, io: std.Io, destination: []u8) !bool {
        if (!(try self.receiveFrame(io, destination.len))) return false;
        defer self.clearRx();
        @memcpy(destination, self.rx_buffer[2..self.rx_frame_len]);
        return true;
    }

    pub fn close(self: *SerialDriver, io: std.Io) void {
        self.file.close(io);
    }

    /// Writes the length prefix and payload into `tx_buffer`; returns the whole frame.
    fn encodeFrame(self: *SerialDriver, payload: []const u8) ![]const u8 {
        const frame_len = try serialFrameSize(payload.len);
        if (self.tx_buffer.len < frame_len) return error.BufferTooSmall;
        @memcpy(self.tx_buffer[2..frame_len], payload);
        std.mem.writeInt(u16, self.tx_buffer[0..2], @intCast(payload.len), .little);
        return self.tx_buffer[0..frame_len];
    }

    /// One non-blocking read; poisons RX on a hard failure.
    fn readInto(self: *SerialDriver, io: std.Io, buf: []u8) !usize {
        const n = self.read(io, buf) catch |err| {
            self.rx_failed = true;
            return err;
        };
        if (n > buf.len) {
            self.rx_failed = true;
            return error.InvalidDriverResult;
        }
        return n;
    }

    fn receiveFrame(self: *SerialDriver, io: std.Io, payload_len: usize) !bool {
        if (self.rx_failed) return error.StreamDesynchronized;
        const expected = try serialFrameSize(payload_len);
        if (self.rx_buffer.len < expected) return error.BufferTooSmall;
        if (self.rx_frame_len != 0 and self.rx_frame_len != expected) {
            self.rx_failed = true;
            return error.InvalidFrameLength;
        }
        if (self.rx_frame_len == 0) {
            self.rx_filled += try self.readInto(io, self.rx_buffer[self.rx_filled..2]);
            if (self.rx_filled < 2) return false;
            const packet_len = std.mem.readInt(u16, self.rx_buffer[0..2], .little);
            // Fixed-size payload: reject wrong lengths before reading a body.
            if (@as(usize, packet_len) != expected - 2) {
                self.rx_failed = true;
                return error.InvalidFrameLength;
            }
            self.rx_frame_len = expected;
        }
        const remaining = self.rx_buffer[self.rx_filled..self.rx_frame_len];
        if (remaining.len == 0) return true;
        self.rx_filled += try self.readInto(io, remaining);
        return self.rx_filled == self.rx_frame_len;
    }

    fn clearRx(self: *SerialDriver) void {
        self.rx_filled = 0;
        self.rx_frame_len = 0;
    }
};

/// Required caller-owned storage for non-blocking TX or RX.
/// `sendBlocking` can use a zero-length TX buffer instead.
pub fn serialFrameSize(payload_len: usize) !usize {
    if (payload_len == 0 or payload_len > 65535) return error.MessageTooLarge;
    return payload_len + 2;
}

/// Linux nonblocking fd + readiness wait. No intermediate payload copy.
fn writeAllBlocking(file: std.Io.File, bytes: []const u8) !void {
    if (comptime builtin.os.tag != .linux) return error.SerialUnsupported;
    const linux = std.os.linux;
    var pos: usize = 0;
    while (pos < bytes.len) {
        const rc = linux.write(file.handle, bytes[pos..].ptr, bytes.len - pos);
        switch (linux.errno(rc)) {
            .SUCCESS => {
                if (rc == 0) return error.BrokenPipe;
                if (rc > bytes.len - pos) return error.InvalidDriverResult;
                pos += rc;
            },
            .INTR => return error.Interrupted,
            .AGAIN => {
                var fds = [_]linux.pollfd{.{ .fd = file.handle, .events = linux.POLL.OUT, .revents = 0 }};
                const ready = linux.poll(&fds, fds.len, 1000);
                switch (linux.errno(ready)) {
                    .SUCCESS => {
                        if (ready == 0) return error.Timeout;
                        if (fds[0].revents & (linux.POLL.ERR | linux.POLL.HUP | linux.POLL.NVAL) != 0)
                            return error.BrokenPipe;
                        if (fds[0].revents & linux.POLL.OUT == 0) return error.Unexpected;
                    },
                    .INTR => return error.Interrupted,
                    else => return error.SerialWriteFailed,
                }
            },
            .PIPE, .IO => return error.BrokenPipe,
            else => return error.SerialWriteFailed,
        }
    }
}

fn temporary(err: anyerror) bool {
    return err == error.Timeout or err == error.WouldBlock;
}

fn streamOnce(io: std.Io, comptime name: []const u8, args: @FieldType(std.Io.Operation, name)) !usize {
    const result = io.operateTimeout(@unionInit(std.Io.Operation, name, args), no_wait) catch |err|
        return if (temporary(err)) 0 else err;
    return @field(result, name) catch |err| if (temporary(err)) 0 else err;
}

pub fn serialOpen(io: std.Io, path: [:0]const u8, baud: u32, tx_buffer: []u8, rx_buffer: []u8) !SerialDriver {
    if (comptime builtin.os.tag != .linux) return error.SerialUnsupported;
    const linux = std.os.linux;
    const speed: linux.speed_t = switch (baud) {
        9600 => .B9600,
        19200 => .B19200,
        38400 => .B38400,
        57600 => .B57600,
        115200 => .B115200,
        230400 => .B230400,
        460800 => .B460800,
        921600 => .B921600,
        else => return error.UnknownBaud,
    };
    if (path.len == 0 or std.mem.indexOfScalar(u8, path, 0) != null) return error.InvalidSerialPath;

    const fd: std.Io.File.Handle = while (true) {
        const result = linux.open(path, .{ .ACCMODE = .RDWR, .NOCTTY = true, .NONBLOCK = true, .CLOEXEC = true }, 0);
        switch (linux.errno(result)) {
            .SUCCESS => break @intCast(result),
            .INTR => continue,
            else => return error.SerialOpenFailed,
        }
    };
    const file: std.Io.File = .{ .handle = fd, .flags = .{ .nonblocking = true } };
    errdefer file.close(io);

    var settings = std.mem.zeroes(linux.termios);
    const get = try io.operate(.{ .device_io_control = .{ .file = file, .code = linux.T.CGETS, .arg = &settings } });
    if (get.device_io_control < 0) return error.SerialConfigureFailed;

    settings.iflag.IGNBRK = false;
    settings.iflag.BRKINT = false;
    settings.iflag.PARMRK = false;
    settings.iflag.ISTRIP = false;
    settings.iflag.INLCR = false;
    settings.iflag.IGNCR = false;
    settings.iflag.ICRNL = false;
    settings.iflag.IXON = false;
    settings.iflag.IXOFF = false;
    settings.iflag.IXANY = false;
    settings.oflag.OPOST = false;
    settings.lflag.ECHO = false;
    settings.lflag.ECHONL = false;
    settings.lflag.ICANON = false;
    settings.lflag.ISIG = false;
    settings.lflag.IEXTEN = false;
    settings.cflag = .{ .CSIZE = .CS8, .CREAD = true, .CLOCAL = true, .HUPCL = settings.cflag.HUPCL };
    settings.cflag = @bitCast(@as(linux.tcflag_t, @bitCast(settings.cflag)) | @backingInt(speed));
    settings.cc[@backingInt(linux.V.MIN)] = 0;
    settings.cc[@backingInt(linux.V.TIME)] = 0;
    const set = try io.operate(.{ .device_io_control = .{ .file = file, .code = linux.T.CSETS, .arg = &settings } });
    if (set.device_io_control < 0) return error.SerialConfigureFailed;
    return .{ .file = file, .tx_buffer = tx_buffer, .rx_buffer = rx_buffer };
}
