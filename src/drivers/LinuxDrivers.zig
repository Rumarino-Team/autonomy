//! Linux hardware drivers: UART, timerfd, UDP, thruster MCU serial, V4L2 cameras, and ZED IMUs.
const std = @import("std");
const builtin = @import("builtin");
const context = @import("../Context.zig");
const State = context.State;
const Configuration = context.Configuration;
const sensor_types = @import("sensors.zig");
const protocol = @import("microcontroller/protocol.zig");
const net = std.Io.net;
const linux = std.os.linux;

const zed_enabled = @import("build_options").zed_camera;
const nano_enabled = @import("build_options").zed_x_nano;
const v4l2_enabled = zed_enabled or nano_enabled;

pub const timer = struct {
    pub const Fd = linux.fd_t;

    /// Opens a nonblocking monotonic `timerfd` that expires every `period_ns`.
    pub fn startPeriodic(period_ns: u64) !Fd {
        const result = linux.timerfd_create(.MONOTONIC, .{ .NONBLOCK = true, .CLOEXEC = true });
        if (linux.errno(result) != .SUCCESS) return error.TimerCreate;
        const fd: Fd = @intCast(result);
        errdefer close(fd);

        const period: linux.timespec = .{
            .sec = @intCast(period_ns / std.time.ns_per_s),
            .nsec = @intCast(period_ns % std.time.ns_per_s),
        };
        const schedule: linux.itimerspec = .{ .it_value = period, .it_interval = period };
        if (linux.errno(linux.timerfd_settime(fd, .{}, &schedule, null)) != .SUCCESS) return error.TimerArm;
        return fd;
    }

    /// Drains the timer. Returns true when at least one period elapsed.
    pub fn read(fd: Fd) !bool {
        var expirations: u64 = undefined;
        while (true) {
            const result = linux.read(fd, std.mem.asBytes(&expirations), @sizeOf(u64));
            switch (linux.errno(result)) {
                .SUCCESS => return result == @sizeOf(u64) and expirations != 0,
                .INTR => continue,
                .AGAIN => return false,
                else => return error.TimerRead,
            }
        }
    }

    pub fn close(fd: Fd) void {
        _ = linux.close(fd);
    }
};

pub const serial = struct {
    const no_wait: std.Io.Timeout = .{ .duration = .{ .clock = .awake, .raw = .zero } };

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

        pub fn pollHandle(self: *const SerialDriver) std.os.linux.fd_t {
            return self.file.handle;
        }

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
    pub fn serialFrameSize(payload_len: usize) !usize {
        if (payload_len == 0 or payload_len > 65535) return error.MessageTooLarge;
        return payload_len + 2;
    }

    fn temporary(err: anyerror) bool {
        return err == error.Timeout or err == error.WouldBlock;
    }

    fn streamOnce(io: std.Io, comptime name: []const u8, args: @FieldType(std.Io.Operation, name)) !usize {
        const result = io.operateTimeout(@unionInit(std.Io.Operation, name, args), no_wait) catch |err|
            return if (temporary(err)) 0 else err;
        return @field(result, name) catch |err| if (temporary(err)) 0 else err;
    }

    pub fn open(io: std.Io, path: [:0]const u8, baud: u32, tx_buffer: []u8, rx_buffer: []u8) !SerialDriver {
        if (comptime builtin.os.tag != .linux) return error.SerialUnsupported;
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
};

pub const networking = struct {
    pub const NetworkingContext = struct {
        io: std.Io = undefined,
        socket: ?std.Io.net.Socket = null,
        ip_address: std.Io.net.IpAddress = undefined,
        received_packets: u32 = 0,
        send_errors: u32 = 0,
    };


    const TelemetrySendData = struct {
        position: *const context.Vector3,
        orientation: *const context.Vector4,

        fn borrow(state: *const State) TelemetrySendData {
            return .{
                .position = &state.perception.estimated_position,
                .orientation = &state.perception.estimated_attitude,
            };
        }
    };
    const CommandPacket = extern struct {
        pid_constants: extern struct {
            rotation_gate: f64,
            kp: [6]f64,
            ki: [6]f64,
            kd: [6]f64,
        },
    };

    pub fn pollData(state: *State) !void {
        const socket = state.networking.socket orelse return;
        var buffer: [@sizeOf(CommandPacket)]u8 = undefined;
        const size = while (true) {
            const result = linux.recvfrom(socket.handle, &buffer, buffer.len, linux.MSG.DONTWAIT | linux.MSG.TRUNC, null, null);
            switch (linux.errno(result)) {
                .SUCCESS => break result,
                .INTR => continue,
                .AGAIN => return,
                else => return error.ReceiveFailed,
            }
        };
        if (size != buffer.len) return error.Invalid;
        const packet = std.mem.bytesToValue(CommandPacket, &buffer);

        // x86_64 is little-endian, so the wire layout already matches.
        state.control.odometry.rotation_gate *= packet.pid_constants.rotation_gate;
        inline for (0..6) |i| {
            state.control.odometry.kp[i] *= packet.pid_constants.kp[i];
            state.control.odometry.ki[i] *= packet.pid_constants.ki[i];
            state.control.odometry.kd[i] *= packet.pid_constants.kd[i];
        }
        state.networking.received_packets +%= 1;
    }

    fn Iovecs(comptime T: type) type {
        return [@typeInfo(T).@"struct".field_names.len]std.posix.iovec_const;
    }

    fn collectIovecs(data: anytype) Iovecs(@TypeOf(data)) {
        var vectors: Iovecs(@TypeOf(data)) = undefined;

        inline for (@typeInfo(@TypeOf(data)).@"struct".field_names, 0..) |name, i| {
            const pointer = @field(data, name);
            const bytes = std.mem.asBytes(pointer);

            vectors[i] = .{
                .base = bytes.ptr,
                .len = bytes.len,
            };
        }
        return vectors;
    }


    pub fn sendData(state : *const State) !void{
        const socket = state.networking.socket orelse return;
        const data = TelemetrySendData.borrow(state);
        const vectors = collectIovecs(data);
    
        const message : linux.msghdr_const = .{
                    .name = null,
                    .namelen = 0,
                    .iov = &vectors,
                    .iovlen = vectors.len,
                    .control = null,
                    .controllen = 0,
                    .flags = 0,
                    };

        while(true){
            const result = linux.sendmsg(socket.handle, &message, 0);
            switch (linux.errno(result)) {
                .SUCCESS => return,
                .INTR => continue,
                else => return error.SendFailed,
            }
        }


    }


    pub const robot_port: u16 = 7101;
    pub const visualizer_port: u16 = 7111;
    pub fn init(state: *State, io: std.Io) !void {
        const net_ctx = &state.networking;
        net_ctx.* = .{ .io = io };

        const host = context.Configuration.visualizer_host orelse return;
        const destination = (if (host.len >= 2 and host[0] == '[' and host[host.len - 1] == ']')
            net.IpAddress.parseIp6(host[1 .. host.len - 1], visualizer_port)
        else
            net.IpAddress.parse(host, visualizer_port)) catch return error.InvalidPeerAddress;

        const local: net.IpAddress = switch (destination) {
            .ip4 => .{ .ip4 = .unspecified(robot_port) },
            .ip6 => .{ .ip6 = .unspecified(robot_port) },
        };
        net_ctx.socket = try local.bind(io, .{ .mode = .dgram, .protocol = .udp });
        net_ctx.ip_address = destination;
    }

    pub fn deinit(state: *State) void {
        const net_ctx = &state.networking;
        if (net_ctx.socket) |socket| socket.close(net_ctx.io);
        net_ctx.socket = null;
    }

    pub fn Networking(state: *State) !void {
        try pollData(state);
        // UDP telemetry is submitted from `AsyncWaitQueue.flush` after the tick.
    }
};

pub const micro = struct {
    /// Serial link with the thruster microcontroller. `serial` is null when no device is configured.
    pub const MicroControllerContext = struct {
        io: std.Io = undefined,
        serial: ?serial.SerialDriver = null,
        tx_buffer: [ThrusterCommand.size]u8 = undefined,
        /// Partial firmware reply, accumulated across ticks.
        reply: [max_reply_size]u8 = undefined,
        reply_len: u8 = 0,
        /// Set once the firmware sends its ready packet after its startup delay.
        ready: bool = false,
        last_error: ?FirmwareError = null,
        debug_last_error_detail: u8 = 0,
        debug_sent_commands: u32 = 0,
        /// Ticks whose command was skipped because the previous one was still being written.
        debug_skipped_commands: u32 = 0,
        debug_bad_replies: u32 = 0,
    };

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

        /// Non-finite values become 0 and the rest are clamped to [-1, 1], then scaled
        /// to signed PWM deltas so the firmware never rejects a host packet.
        pub fn fromThrusters(thrusters: *const [protocol.thruster_count]f64) ThrusterCommand {
            var packet: protocol.ThrusterCommand = undefined;
            const max_delta: f64 = @floatFromInt(protocol.pulse_max_delta_us);
            for (thrusters, &packet.delta_us) |value, *delta| {
                const thrust = if (std.math.isFinite(value)) std.math.clamp(value, -1.0, 1.0) else 0;
                delta.* = @intFromFloat(@round(thrust * max_delta));
            }
            var command: ThrusterCommand = undefined;
            packet.encode(&command.bytes);
            return command;
        }
    };

    /// Opens the serial link when `config.serial_device` is set.
    /// Only Proteus has thruster firmware on the ATmega328P runtime.
    pub fn init(state: *State, io: std.Io) !void {
        const mc = &state.micro;
        mc.io = io;
        if (comptime Configuration.serial_device == null) return;
        const path = comptime Configuration.serial_device.?;
        if (Configuration.robot != .proteus) return error.NoFirmwareForRobot;
        mc.serial = try serial.open(io, path, Configuration.serial_baud, &mc.tx_buffer, mc.reply[0..0]);
    }

    /// Commands neutral thrust before closing, so the robot does not wait for the firmware's timeout.
    pub fn deinit(state: *State) void {
        const mc = &state.micro;
        const driver = if (mc.serial) |*open| open else return;
        if (!driver.busy() and !driver.tx_failed) {
            const neutral = ThrusterCommand.fromThrusters(&@splat(0));
            driver.sendRaw(mc.io, &neutral.bytes) catch {};
        }
        driver.close(mc.io);
        mc.serial = null;
    }

    /// Sends this tick's thruster command and reads any firmware replies.
    /// If the previous command is still being written, this tick's command is skipped.
    pub fn sendThrusters(state: *State) !void {
        const mc = &state.micro;
        const driver = if (mc.serial) |*open| open else return;
        try driver.progress(mc.io);
        if (driver.busy()) {
            mc.debug_skipped_commands += 1;
        } else {
            try driver.sendRaw(mc.io, &ThrusterCommand.encode(state).bytes);
            mc.debug_sent_commands += 1;
        }
        try readReplies(mc, driver);
    }

    fn readReplies(mc: *MicroControllerContext, driver: *serial.SerialDriver) !void {
        while (try readReplyBatch(mc, driver)) {}
    }

    pub fn pollReply(state: *State) !void {
        const mc = &state.micro;
        const driver = if (mc.serial) |*open| open else return;
        _ = try readReplyBatch(mc, driver);
    }

    pub fn pollHandle(state: *const State) ?std.os.linux.fd_t {
        const driver = if (state.micro.serial) |*open| open else return null;
        return driver.pollHandle();
    }

    pub fn txBusy(state: *const State) bool {
        const driver = if (state.micro.serial) |*open| open else return false;
        return driver.busy();
    }

    pub fn progressTx(state: *State) !void {
        const mc = &state.micro;
        const driver = if (mc.serial) |*open| open else return;
        try driver.progress(mc.io);
    }

    fn readReplyBatch(mc: *MicroControllerContext, driver: *serial.SerialDriver) !bool {
        var buf: [64]u8 = undefined;
        const n = try driver.read(mc.io, &buf);
        for (buf[0..n]) |byte| consumeReplyByte(mc, byte);
        return n != 0;
    }

    /// Same sync-byte state machine as the MCU runtime's consumeSerialByte.
    fn consumeReplyByte(mc: *MicroControllerContext, byte: u8) void {
        switch (mc.reply_len) {
            0 => if (byte != protocol.sync_byte_0) return,
            1 => if (byte != protocol.sync_byte_1) {
                if (byte != protocol.sync_byte_0) mc.reply_len = 0;
                return;
            },
            2 => if (protocol.replySize(byte) == null) {
                mc.debug_bad_replies += 1;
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
            mc.debug_bad_replies += 1;
            return;
        }) {
            .ready => mc.ready = true,
            .err => |reply| {
                mc.last_error = reply.code;
                mc.debug_last_error_detail = reply.detail;
                std.log.warn("thruster firmware error {d} (detail {d})", .{ @intFromEnum(reply.code), reply.detail });
            },
        }
    }

    pub fn MicroController(state: *State) !void {
        _ = state;
        // Linux serial TX is submitted from `AsyncWaitQueue.flush` after the tick.
        // SimulationWorldTick reads state.control.thrusters directly.
    }
};

const zed_hid = struct {
    const vendor_id: u16 = 0x2b03;
    const mcu_product_ids = [_]u16{ 0xf681, 0xf781, 0xf881 };

    const rep_sensor_data: u8 = 0x01;
    const rep_request_set: u8 = 0x21;
    const rep_stream_status: u8 = 0x32;
    const cmd_ping: u8 = 0xf2;

    const acc_scale: f64 = 9.8189 * (8.0 / 32768.0);
    const gyro_scale_deg: f64 = 1000.0 / 32768.0;
    const temp_scale: f32 = 0.01;
    const ping_period: u32 = 400;

    const raw_report_len = 62;

    pub const Device = struct {
        fd: linux.fd_t,
        samples_since_ping: u32 = 0,

        pub fn open() !Device {
            const path = try findHidraw();
            const fd = try openPath(path, .{ .ACCMODE = .RDWR, .NONBLOCK = true, .CLOEXEC = true });
            errdefer closeFd(fd);
            var self: Device = .{ .fd = fd };
            try self.setStream(true);
            try self.ping();
            return self;
        }

        pub fn close(self: *Device) void {
            self.setStream(false) catch {};
            closeFd(self.fd);
            self.* = undefined;
        }

        /// Reads one HID report. Returns null when the IMU sample is marked invalid.
        pub fn readImu(self: *Device) !?sensor_types.ImuSample {
            var buf: [64]u8 = undefined;
            const n = std.posix.read(self.fd, &buf) catch |err| switch (err) {
                error.WouldBlock => return error.WouldBlock,
                else => return err,
            };
            if (n < raw_report_len) return error.HidShortReport;
            if (buf[0] != rep_sensor_data) return error.HidUnexpectedReport;

            self.samples_since_ping += 1;
            if (self.samples_since_ping >= ping_period) {
                self.samples_since_ping = 0;
                try self.ping();
            }
            if (buf[1] != 0) return null;

            const gX = std.mem.readInt(i16, buf[10..12], .little);
            const gY = std.mem.readInt(i16, buf[12..14], .little);
            const gZ = std.mem.readInt(i16, buf[14..16], .little);
            const aX = std.mem.readInt(i16, buf[16..18], .little);
            const aY = std.mem.readInt(i16, buf[18..20], .little);
            const aZ = std.mem.readInt(i16, buf[20..22], .little);
            const imu_temp = std.mem.readInt(i16, buf[28..30], .little);
            const gyro_to_rad = std.math.pi / 180.0;
            return .{
                .linear_acceleration = .{
                    @as(f64, @floatFromInt(aX)) * acc_scale,
                    @as(f64, @floatFromInt(aY)) * acc_scale,
                    @as(f64, @floatFromInt(aZ)) * acc_scale,
                },
                .angular_velocity = .{
                    @as(f64, @floatFromInt(gX)) * gyro_scale_deg * gyro_to_rad,
                    @as(f64, @floatFromInt(gY)) * gyro_scale_deg * gyro_to_rad,
                    @as(f64, @floatFromInt(gZ)) * gyro_scale_deg * gyro_to_rad,
                },
                .orientation = null,
                .magnetic_field = null,
                .temperature_c = @as(f32, @floatFromInt(imu_temp)) * temp_scale,
                .timestamp_ns = monotonicNs(),
            };
        }

        fn setStream(self: *Device, enable: bool) !void {
            var buf = [_]u8{ rep_stream_status, @intFromBool(enable) };
            try hidSetFeature(self.fd, &buf);
        }

        fn ping(self: *Device) !void {
            var buf = [_]u8{ rep_request_set, cmd_ping };
            try hidSetFeature(self.fd, &buf);
        }
    };

    fn hidSetFeature(fd: linux.fd_t, buf: []u8) !void {
        const request = hidIocsFeature(@intCast(buf.len));
        while (true) {
            const rc = linux.ioctl(fd, request, @intFromPtr(buf.ptr));
            switch (linux.errno(rc)) {
                .SUCCESS => return,
                .INTR => continue,
                else => return error.HidFeatureFailed,
            }
        }
    }

    fn hidIocsFeature(len: u32) u32 {
        const ioc_write: u32 = 1;
        const ioc_read: u32 = 2;
        return ((ioc_write | ioc_read) << 30) | (len << 16) | (@as(u32, 'H') << 8) | 0x06;
    }

    fn findHidraw() ![:0]const u8 {
        const paths = [_][:0]const u8{
            "/dev/hidraw0",  "/dev/hidraw1",  "/dev/hidraw2",  "/dev/hidraw3",
            "/dev/hidraw4",  "/dev/hidraw5",  "/dev/hidraw6",  "/dev/hidraw7",
            "/dev/hidraw8",  "/dev/hidraw9",  "/dev/hidraw10", "/dev/hidraw11",
            "/dev/hidraw12", "/dev/hidraw13", "/dev/hidraw14", "/dev/hidraw15",
            "/dev/hidraw16", "/dev/hidraw17", "/dev/hidraw18", "/dev/hidraw19",
            "/dev/hidraw20", "/dev/hidraw21", "/dev/hidraw22", "/dev/hidraw23",
            "/dev/hidraw24", "/dev/hidraw25", "/dev/hidraw26", "/dev/hidraw27",
            "/dev/hidraw28", "/dev/hidraw29", "/dev/hidraw30", "/dev/hidraw31",
        };
        const uevents = [_][:0]const u8{
            "/sys/class/hidraw/hidraw0/device/uevent",  "/sys/class/hidraw/hidraw1/device/uevent",
            "/sys/class/hidraw/hidraw2/device/uevent",  "/sys/class/hidraw/hidraw3/device/uevent",
            "/sys/class/hidraw/hidraw4/device/uevent",  "/sys/class/hidraw/hidraw5/device/uevent",
            "/sys/class/hidraw/hidraw6/device/uevent",  "/sys/class/hidraw/hidraw7/device/uevent",
            "/sys/class/hidraw/hidraw8/device/uevent",  "/sys/class/hidraw/hidraw9/device/uevent",
            "/sys/class/hidraw/hidraw10/device/uevent", "/sys/class/hidraw/hidraw11/device/uevent",
            "/sys/class/hidraw/hidraw12/device/uevent", "/sys/class/hidraw/hidraw13/device/uevent",
            "/sys/class/hidraw/hidraw14/device/uevent", "/sys/class/hidraw/hidraw15/device/uevent",
            "/sys/class/hidraw/hidraw16/device/uevent", "/sys/class/hidraw/hidraw17/device/uevent",
            "/sys/class/hidraw/hidraw18/device/uevent", "/sys/class/hidraw/hidraw19/device/uevent",
            "/sys/class/hidraw/hidraw20/device/uevent", "/sys/class/hidraw/hidraw21/device/uevent",
            "/sys/class/hidraw/hidraw22/device/uevent", "/sys/class/hidraw/hidraw23/device/uevent",
            "/sys/class/hidraw/hidraw24/device/uevent", "/sys/class/hidraw/hidraw25/device/uevent",
            "/sys/class/hidraw/hidraw26/device/uevent", "/sys/class/hidraw/hidraw27/device/uevent",
            "/sys/class/hidraw/hidraw28/device/uevent", "/sys/class/hidraw/hidraw29/device/uevent",
            "/sys/class/hidraw/hidraw30/device/uevent", "/sys/class/hidraw/hidraw31/device/uevent",
        };
        for (uevents, paths) |uevent_path, dev_path| {
            const ids = readHidIds(uevent_path) orelse continue;
            if (ids.vendor != vendor_id) continue;
            for (mcu_product_ids) |pid| {
                if (ids.product == pid) return dev_path;
            }
        }
        return error.ZedHidNotFound;
    }

    fn readHidIds(path: [:0]const u8) ?struct { vendor: u16, product: u16 } {
        const fd = openPath(path, .{ .ACCMODE = .RDONLY, .CLOEXEC = true }) catch return null;
        defer closeFd(fd);
        var buf: [512]u8 = undefined;
        const n = std.posix.read(fd, &buf) catch return null;
        const text = buf[0..n];
        const key = "HID_ID=";
        const start = std.mem.indexOf(u8, text, key) orelse return null;
        var rest = text[start + key.len ..];
        if (std.mem.indexOfScalar(u8, rest, '\n')) |end| rest = rest[0..end];
        var parts = std.mem.splitScalar(u8, rest, ':');
        _ = parts.next() orelse return null;
        const vendor_hex = parts.next() orelse return null;
        const product_hex = parts.next() orelse return null;
        const vendor = std.fmt.parseInt(u16, vendor_hex, 16) catch return null;
        const product = std.fmt.parseInt(u16, product_hex, 16) catch return null;
        return .{ .vendor = vendor, .product = product };
    }

    fn openPath(path: [:0]const u8, flags: linux.O) !linux.fd_t {
        while (true) {
            const rc = linux.open(path, flags, 0);
            switch (linux.errno(rc)) {
                .SUCCESS => return @intCast(rc),
                .INTR => continue,
                else => return error.HidOpenFailed,
            }
        }
    }

    fn closeFd(fd: linux.fd_t) void {
        _ = linux.close(fd);
    }

    fn monotonicNs() u64 {
        var ts: linux.timespec = undefined;
        if (linux.errno(linux.clock_gettime(.MONOTONIC, &ts)) != .SUCCESS) return 0;
        return @as(u64, @intCast(ts.sec)) * std.time.ns_per_s + @as(u64, @intCast(ts.nsec));
    }
};

const zed_spsc = struct {
    const default_path: [:0]const u8 = "/dev/spsc_bmi0";
    const dump_packets: u32 = 4;
    /// Provisional record size used until a hardware dump confirms the layout.
    const provisional_sample_len = 32;

    const acc_range_g: f64 = 12.0;
    const gyro_range_dps: f64 = 1000.0;
    const accel_scale: f64 = acc_range_g * 9.80665 / 32768.0;
    const gyro_scale_rad: f64 = (gyro_range_dps / 32768.0) * (std.math.pi / 180.0);

    pub const Device = struct {
        fd: linux.fd_t,
        dumps_left: u32 = dump_packets,
        leftover: [provisional_sample_len]u8 = undefined,
        leftover_len: usize = 0,

        pub fn open() !Device {
            const fd = try openPath(default_path, .{ .ACCMODE = .RDONLY, .NONBLOCK = true, .CLOEXEC = true });
            return .{ .fd = fd };
        }

        pub fn close(self: *Device) void {
            closeFd(self.fd);
            self.* = undefined;
        }

        /// Reads available SPSC bytes and returns the newest complete IMU sample.
        pub fn readImu(self: *Device) !?sensor_types.ImuSample {
            var buf: [512]u8 = undefined;
            const n = std.posix.read(self.fd, &buf) catch |err| switch (err) {
                error.WouldBlock => return error.WouldBlock,
                else => return err,
            };
            if (n == 0) return error.WouldBlock;
            if (self.dumps_left != 0) {
                dumpPacket(self.dumps_left, buf[0..n]);
                self.dumps_left -= 1;
            }
            return self.parseBytes(buf[0..n]);
        }

        fn parseBytes(self: *Device, bytes: []const u8) ?sensor_types.ImuSample {
            var latest: ?sensor_types.ImuSample = null;
            var offset: usize = 0;
            if (self.leftover_len != 0) {
                const need = provisional_sample_len - self.leftover_len;
                if (bytes.len < need) {
                    @memcpy(self.leftover[self.leftover_len..][0..bytes.len], bytes);
                    self.leftover_len += bytes.len;
                    return null;
                }
                @memcpy(self.leftover[self.leftover_len..][0..need], bytes[0..need]);
                latest = parseSample(self.leftover[0..provisional_sample_len]);
                self.leftover_len = 0;
                offset = need;
            }
            while (offset + provisional_sample_len <= bytes.len) : (offset += provisional_sample_len) {
                latest = parseSample(bytes[offset..][0..provisional_sample_len]);
            }
            if (offset < bytes.len) {
                self.leftover_len = bytes.len - offset;
                @memcpy(self.leftover[0..self.leftover_len], bytes[offset..]);
            }
            return latest;
        }
    };

    fn parseSample(raw: *const [provisional_sample_len]u8) sensor_types.ImuSample {
        const timestamp = std.mem.readInt(u64, raw[0..8], .little);
        const ax = std.mem.readInt(i16, raw[8..10], .little);
        const ay = std.mem.readInt(i16, raw[10..12], .little);
        const az = std.mem.readInt(i16, raw[12..14], .little);
        const gx = std.mem.readInt(i16, raw[14..16], .little);
        const gy = std.mem.readInt(i16, raw[16..18], .little);
        const gz = std.mem.readInt(i16, raw[18..20], .little);
        return .{
            .linear_acceleration = .{
                @as(f64, @floatFromInt(ax)) * accel_scale,
                @as(f64, @floatFromInt(ay)) * accel_scale,
                @as(f64, @floatFromInt(az)) * accel_scale,
            },
            .angular_velocity = .{
                @as(f64, @floatFromInt(gx)) * gyro_scale_rad,
                @as(f64, @floatFromInt(gy)) * gyro_scale_rad,
                @as(f64, @floatFromInt(gz)) * gyro_scale_rad,
            },
            .orientation = null,
            .magnetic_field = null,
            .temperature_c = 0,
            .timestamp_ns = if (timestamp > 1_000_000_000) timestamp else monotonicNs(),
        };
    }

    fn dumpPacket(remaining: u32, bytes: []const u8) void {
        std.log.info("zed spsc dump {d}: {d} bytes", .{ dump_packets - remaining + 1, bytes.len });
        var i: usize = 0;
        while (i < bytes.len) : (i += 16) {
            const end = @min(i + 16, bytes.len);
            std.log.info("  {x:0>4}: {x}", .{ i, bytes[i..end] });
        }
    }

    fn openPath(path: [:0]const u8, flags: linux.O) !linux.fd_t {
        while (true) {
            const rc = linux.open(path, flags, 0);
            switch (linux.errno(rc)) {
                .SUCCESS => return @intCast(rc),
                .INTR => continue,
                else => return error.SpscOpenFailed,
            }
        }
    }

    fn closeFd(fd: linux.fd_t) void {
        _ = linux.close(fd);
    }

    fn monotonicNs() u64 {
        var ts: linux.timespec = undefined;
        if (linux.errno(linux.clock_gettime(.MONOTONIC, &ts)) != .SUCCESS) return 0;
        return @as(u64, @intCast(ts.sec)) * std.time.ns_per_s + @as(u64, @intCast(ts.nsec));
    }
};

pub const sensors = struct {
    const zed = ZedV4l2Driver;
    var linux_imu: ?zed_hid.Device = null;
    var linux_spsc: ?zed_spsc.Device = null;

    /// ZED 2i side-by-side capture through V4L2 (YUYV) on Linux.
    /// Uses mmap streaming: the driver fills a ring of kernel buffers mapped into this process,
    /// so the YUYV to RGB conversion is the only copy after the driver.
    const ZedV4l2Driver = struct {
        const c = if (v4l2_enabled) @import("v4l2_c") else struct {};

        pub const buffer_count = 4;
        const poll_timeout_ms = 1000;
        pub const MappedBuffer = []align(std.heap.page_size_min) u8;
        pub const Buffer = c.v4l2_buffer;

        pub const ZedV4l2 = struct {
            fd: c_int,
            /// Full side-by-side width; each eye is half of it.
            width: u32,
            height: u32,
            /// Bytes per row, which can exceed `width * 2` when the driver pads rows.
            stride: u32,
            buffers: [buffer_count]MappedBuffer,
            buffers_len: u32,
            streaming: bool,

            pub fn open(device_path: []const u8) !ZedV4l2 {
                return openConfigured(device_path, c.V4L2_PIX_FMT_YUYV, 2, true);
            }

            pub fn openBayer(device_path: []const u8) !ZedV4l2 {
                return openConfigured(device_path, c.V4L2_PIX_FMT_SGRBG10, 2, false);
            }

            fn openConfigured(device_path: []const u8, pixelformat: u32, bytes_per_pixel: u32, side_by_side: bool) !ZedV4l2 {
                var path_z: [256:0]u8 = undefined;
                if (device_path.len >= path_z.len) return error.NameTooLong;
                @memcpy(path_z[0..device_path.len], device_path);
                path_z[device_path.len] = 0;

                const fd = c.open(&path_z, c.O_RDWR | c.O_NONBLOCK | c.O_CLOEXEC);
                if (fd < 0) return error.V4l2OpenFailed;
                var self: ZedV4l2 = .{
                    .fd = fd,
                    .width = 0,
                    .height = 0,
                    .stride = 0,
                    .buffers = undefined,
                    .buffers_len = 0,
                    .streaming = false,
                };
                errdefer self.deinit();

                var cap = std.mem.zeroes(c.v4l2_capability);
                try xioctl(fd, c.VIDIOC_QUERYCAP, &cap);
                const caps = if (cap.capabilities & c.V4L2_CAP_DEVICE_CAPS != 0) cap.device_caps else cap.capabilities;
                if (caps & c.V4L2_CAP_VIDEO_CAPTURE == 0) return error.V4l2NotCaptureDevice;
                if (caps & c.V4L2_CAP_STREAMING == 0) return error.V4l2StreamingUnsupported;

                var fmt = std.mem.zeroes(c.v4l2_format);
                fmt.type = c.V4L2_BUF_TYPE_VIDEO_CAPTURE;
                try xioctl(fd, c.VIDIOC_G_FMT, &fmt);
                if (!side_by_side) {
                    fmt.fmt.pix.width = 1920;
                    fmt.fmt.pix.height = 1200;
                }
                fmt.fmt.pix.pixelformat = pixelformat;
                fmt.fmt.pix.field = c.V4L2_FIELD_NONE;
                try xioctl(fd, c.VIDIOC_S_FMT, &fmt);
                if (fmt.fmt.pix.pixelformat != pixelformat) return error.V4l2FormatUnsupported;
                if (!side_by_side) setBypassMode(fd);

                self.width = fmt.fmt.pix.width;
                self.height = fmt.fmt.pix.height;
                self.stride = if (fmt.fmt.pix.bytesperline != 0) fmt.fmt.pix.bytesperline else self.width * bytes_per_pixel;
                if (self.width < 2 or self.height == 0 or self.stride < self.width * bytes_per_pixel) return error.V4l2InvalidGeometry;
                const rgb_width = if (side_by_side) self.width / 2 else self.width;
                if (@as(usize, rgb_width) * self.height * 3 > sensor_types.max_rgb_bytes) return error.ImageTooLarge;

                var req = std.mem.zeroes(c.v4l2_requestbuffers);
                req.count = buffer_count;
                req.type = c.V4L2_BUF_TYPE_VIDEO_CAPTURE;
                req.memory = c.V4L2_MEMORY_MMAP;
                try xioctl(fd, c.VIDIOC_REQBUFS, &req);
                if (req.count < 2) return error.V4l2NotEnoughBuffers;

                const count = @min(req.count, buffer_count);
                while (self.buffers_len < count) {
                    var buf = std.mem.zeroes(c.v4l2_buffer);
                    buf.type = c.V4L2_BUF_TYPE_VIDEO_CAPTURE;
                    buf.memory = c.V4L2_MEMORY_MMAP;
                    buf.index = self.buffers_len;
                    try xioctl(fd, c.VIDIOC_QUERYBUF, &buf);
                    self.buffers[self.buffers_len] = try std.posix.mmap(
                        null,
                        buf.length,
                        .{ .READ = true, .WRITE = true },
                        .{ .TYPE = .SHARED },
                        fd,
                        buf.m.offset,
                    );
                    self.buffers_len += 1;
                    try xioctl(fd, c.VIDIOC_QBUF, &buf);
                }

                var stream_type: c_int = c.V4L2_BUF_TYPE_VIDEO_CAPTURE;
                try xioctl(fd, c.VIDIOC_STREAMON, &stream_type);
                self.streaming = true;
                return self;
            }

            pub fn deinit(self: *ZedV4l2) void {
                close(self.fd, self.buffers[0..self.buffers_len], self.streaming);
                self.* = undefined;
            }

            pub fn capture(self: *ZedV4l2, sample: *sensor_types.Sample) !void {
                const buf = try dequeueLatest(self.fd);
                defer enqueue(self.fd, buf.index) catch {};
                if (buf.index >= self.buffers_len) return error.V4l2BadBufferIndex;
                const frame = self.buffers[buf.index][0..buf.bytesused];
                if (frame.len < @as(usize, self.stride) * self.height) return error.V4l2ShortFrame;

                const half_w = self.width / 2;
                sample.* = .{};
                sample.image_width = half_w;
                sample.image_height = self.height;
                sample.timestamp = timestampNs(&buf);

                const rgb_len = @as(usize, half_w) * self.height * 3;
                yuyvHalfToRgb(frame, self.stride, self.height, half_w, 0, sample.image_bytes[0..rgb_len]);
                yuyvHalfToRgb(frame, self.stride, self.height, half_w, half_w, sample.image_bytes[rgb_len .. rgb_len * 2]);
                sample.image_bytes_len = rgb_len * 2;
            }
        };

        /// Stops streaming, unmaps the buffers from `ZedV4l2.open`, and closes the device.
        pub fn close(fd: c_int, buffers: []const MappedBuffer, streaming: bool) void {
            if (streaming) {
                var stream_type: c_int = c.V4L2_BUF_TYPE_VIDEO_CAPTURE;
                _ = c.ioctl(fd, c.VIDIOC_STREAMOFF, &stream_type);
            }
            for (buffers) |mapped| std.posix.munmap(mapped);
            _ = c.close(fd);
        }

        /// Blocks for a frame, then returns the newest one ready so a slow consumer
        /// doesn't fall behind the camera by up to `buffer_count` frames.
        /// The driver can't write into the returned buffer until it is given back with `enqueue`.
        pub fn dequeueLatest(fd: c_int) !Buffer {
            var fds = [_]std.posix.pollfd{.{ .fd = fd, .events = std.posix.POLL.IN, .revents = 0 }};
            while (true) {
                if (try std.posix.poll(&fds, poll_timeout_ms) == 0) return error.V4l2Timeout;
                if (fds[0].revents & std.posix.POLL.ERR != 0) return error.V4l2DeviceError;
                var latest = (try dequeue(fd)) orelse continue;
                while (try dequeue(fd)) |newer| {
                    try enqueue(fd, latest.index);
                    latest = newer;
                }
                if (latest.flags & c.V4L2_BUF_FLAG_ERROR != 0) {
                    try enqueue(fd, latest.index);
                    continue;
                }
                return latest;
            }
        }

        pub fn enqueue(fd: c_int, index: u32) !void {
            var buf = std.mem.zeroes(Buffer);
            buf.type = c.V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = c.V4L2_MEMORY_MMAP;
            buf.index = index;
            try xioctl(fd, c.VIDIOC_QBUF, &buf);
        }

        /// Driver capture time on CLOCK_MONOTONIC, the same clock IMU samples should use.
        pub fn timestampNs(buf: *const Buffer) u64 {
            return @as(u64, @intCast(buf.timestamp.tv_sec)) * std.time.ns_per_s +
                @as(u64, @intCast(buf.timestamp.tv_usec)) * std.time.ns_per_us;
        }

        pub fn dequeue(fd: c_int) !?Buffer {
            var buf = std.mem.zeroes(Buffer);
            buf.type = c.V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = c.V4L2_MEMORY_MMAP;
            xioctl(fd, c.VIDIOC_DQBUF, &buf) catch |err| switch (err) {
                error.WouldBlock => return null,
                else => return err,
            };
            return buf;
        }

        fn xioctl(fd: c_int, request: c_ulong, arg: *anyopaque) !void {
            while (true) {
                if (c.ioctl(fd, request, arg) >= 0) return;
                switch (std.posix.errno(@as(c_int, -1))) {
                    .INTR => continue,
                    .AGAIN => return error.WouldBlock,
                    else => return error.V4l2IoctlFailed,
                }
            }
        }

        fn yuyvHalfToRgb(yuyv: []const u8, stride: u32, height: u32, half_width: u32, x0: u32, out: []u8) void {
            var y: u32 = 0;
            while (y < height) : (y += 1) {
                const row = @as(usize, y) * stride;
                var x: u32 = 0;
                var o: usize = @as(usize, y) * half_width * 3;
                while (x < half_width) : (x += 1) {
                    const ix = x0 + x;
                    const base = row + ix / 2 * 4;
                    const y_val: i32 = @intCast(yuyv[base + (ix % 2) * 2]);
                    const u_val: i32 = @as(i32, yuyv[base + 1]) - 128;
                    const v_val: i32 = @as(i32, yuyv[base + 3]) - 128;
                    out[o] = clampU8((y_val * 298 + v_val * 409 + 128) >> 8);
                    out[o + 1] = clampU8((y_val * 298 - u_val * 100 - v_val * 208 + 128) >> 8);
                    out[o + 2] = clampU8((y_val * 298 + u_val * 516 + 128) >> 8);
                    o += 3;
                }
            }
        }

        fn clampU8(v: i32) u8 {
            if (v < 0) return 0;
            if (v > 255) return 255;
            return @intCast(v);
        }

        /// Tegra VI bypass; ignore failure on drivers that do not expose the control.
        fn setBypassMode(fd: c_int) void {
            var ctrl = std.mem.zeroes(c.v4l2_control);
            ctrl.id = 0x009a206d;
            ctrl.value = 0;
            _ = c.ioctl(fd, c.VIDIOC_S_CTRL, &ctrl);
        }

        pub fn cardName(device_path: []const u8) ?[32]u8 {
            var path_z: [256:0]u8 = undefined;
            if (device_path.len >= path_z.len) return null;
            @memcpy(path_z[0..device_path.len], device_path);
            path_z[device_path.len] = 0;
            const fd = c.open(&path_z, c.O_RDWR | c.O_NONBLOCK | c.O_CLOEXEC);
            if (fd < 0) return null;
            defer _ = c.close(fd);
            var cap = std.mem.zeroes(c.v4l2_capability);
            xioctl(fd, c.VIDIOC_QUERYCAP, &cap) catch return null;
            return cap.card;
        }
    };

    /// Points `sensor.rgb` at the newest driver buffer without copying it.
    pub fn captureV4l2Frame(sensor: *sensor_types.SensorContext, v4l2: *sensor_types.V4l2Data) !void {
        const ready = if (nano_enabled) try acquireNanoPair(sensor, v4l2, true) else try acquireCameraFrame(sensor, v4l2, true);
        if (!ready) return error.V4l2Timeout;
    }

    fn acquireCameraFrame(sensor: *sensor_types.SensorContext, v4l2: *sensor_types.V4l2Data, comptime blocking: bool) !bool {
        if (!v4l2_enabled) return error.ZedCameraNotBuilt;
        const frame = (try dequeueFrame(v4l2, .yuyv, blocking)) orelse return false;
        if (publishFrame(v4l2, &sensor.rgb, frame)) |old| try zed.enqueue(v4l2.fd, old);
        return true;
    }

    fn acquireNanoPair(sensor: *sensor_types.SensorContext, left: *sensor_types.V4l2Data, comptime blocking: bool) !bool {
        if (!nano_enabled) return error.ZedNanoNotBuilt;
        const right = if (sensor.right) |*eye| eye else return error.CameraNotConfigured;
        if (left.pending == null) left.pending = try dequeueFrame(left, .ba10, blocking);
        if (right.pending == null) right.pending = try dequeueFrame(right, .ba10, blocking);
        const left_frame = left.pending orelse return false;
        const right_frame = right.pending orelse return false;

        const old_left = publishFrame(left, &sensor.rgb, left_frame);
        const old_right = publishFrame(right, &sensor.rgb_right, right_frame);
        left.pending = null;
        right.pending = null;
        const left_release = if (old_left) |index| zed.enqueue(left.fd, index) else {};
        if (old_right) |index| try zed.enqueue(right.fd, index);
        try left_release;
        return true;
    }

    fn dequeueFrame(v4l2: *sensor_types.V4l2Data, format: sensor_types.PixelFormat, comptime blocking: bool) !?sensor_types.CapturedFrame {
        const buf = if (blocking) try zed.dequeueLatest(v4l2.fd) else (try dequeueLatestNonblock(v4l2.fd)) orelse return null;
        if (buf.index >= v4l2.buffer_len) return error.V4l2BadBufferIndex;
        errdefer zed.enqueue(v4l2.fd, buf.index) catch {};
        const bytes = v4l2.buffers[buf.index];
        if (buf.bytesused < @as(usize, v4l2.stride) * v4l2.height) return error.V4l2ShortFrame;
        if (buf.bytesused > bytes.len) return error.V4l2InvalidFrameSize;

        return .{
            .index = buf.index,
            .image = .{
                .data = bytes[0..buf.bytesused],
                .width = v4l2.width,
                .height = v4l2.height,
                .stride = v4l2.stride,
                .format = format,
                .timestamp_ns = zed.timestampNs(&buf),
                .sequence = buf.sequence,
            },
        };
    }

    fn publishFrame(v4l2: *sensor_types.V4l2Data, image: *sensor_types.ImageFrame, frame: sensor_types.CapturedFrame) ?u32 {
        const previous = v4l2.held_index;
        v4l2.held_index = frame.index;
        image.* = frame.image;
        return previous;
    }

    fn dequeueLatestNonblock(fd: c_int) !?zed.Buffer {
        var latest = (try zed.dequeue(fd)) orelse return null;
        while (try zed.dequeue(fd)) |newer| {
            try zed.enqueue(fd, latest.index);
            latest = newer;
        }
        if (latest.flags & zed.c.V4L2_BUF_FLAG_ERROR != 0) {
            try zed.enqueue(fd, latest.index);
            return null;
        }
        return latest;
    }


    fn v4l2FromDevice(device: zed.ZedV4l2) sensor_types.V4l2Data {
        var v4l2: sensor_types.V4l2Data = .{
            .fd = device.fd,
            .width = device.width,
            .height = device.height,
            .stride = device.stride,
            .buffers = undefined,
            .buffer_len = device.buffers_len,
            .streaming = device.streaming,
            .held_index = null,
        };
        @memcpy(v4l2.buffers[0..device.buffers_len], device.buffers[0..device.buffers_len]);
        return v4l2;
    }

    fn openV4l2(sensor: *sensor_types.SensorContext, device_path: []const u8) !void {
        if (!zed_enabled) return error.ZedCameraNotBuilt;
        sensor.platform_data = .{ .Linux = v4l2FromDevice(try zed.ZedV4l2.open(device_path)) };
    }

    fn cardLooksLikeZedx(card: [32]u8) bool {
        const name = std.mem.sliceTo(&card, 0);
        return std.ascii.findIgnoreCase(name, "zedx") != null;
    }

    fn findZedxNodes(left: *[256]u8, right: *[256]u8) !struct { left_len: usize, right_len: usize } {
        var found: usize = 0;
        var left_len: usize = 0;
        var right_len: usize = 0;
        var i: u8 = 0;
        while (i < 32) : (i += 1) {
            var path_buf: [32]u8 = undefined;
            const path = std.fmt.bufPrint(&path_buf, "/dev/video{d}", .{i}) catch continue;
            const card = zed.cardName(path) orelse continue;
            if (!cardLooksLikeZedx(card)) continue;
            if (found == 0) {
                @memcpy(left[0..path.len], path);
                left_len = path.len;
            } else if (found == 1) {
                @memcpy(right[0..path.len], path);
                right_len = path.len;
                return .{ .left_len = left_len, .right_len = right_len };
            }
            found += 1;
        }
        return error.ZedXCameraNotFound;
    }

    fn openNano(sensor: *sensor_types.SensorContext) !void {
        if (!nano_enabled) return error.ZedNanoNotBuilt;
        var left_path: [256]u8 = undefined;
        var right_path: [256]u8 = undefined;
        const lens = try findZedxNodes(&left_path, &right_path);
        sensor.platform_data = .{ .Linux = v4l2FromDevice(try zed.ZedV4l2.openBayer(left_path[0..lens.left_len])) };
        errdefer zed.close(
            sensor.platform_data.Linux.fd,
            sensor.platform_data.Linux.buffers[0..sensor.platform_data.Linux.buffer_len],
            sensor.platform_data.Linux.streaming,
        );
        sensor.right = v4l2FromDevice(try zed.ZedV4l2.openBayer(right_path[0..lens.right_len]));
    }

    pub fn init(state: *State) !void {
        state.sensor = .{ .platform_data = .{ .Linux = .{} } };
        if (comptime !v4l2_enabled) return;
        if (comptime nano_enabled) {
            try openNano(&state.sensor);
            errdefer deinit(state);
            linux_spsc = try zed_spsc.Device.open();
            state.sensor.imu_spsc_fd = linux_spsc.?.fd;
        } else {
            try openV4l2(&state.sensor, context.Configuration.camera_device);
            errdefer deinit(state);
            linux_imu = try zed_hid.Device.open();
            state.sensor.imu_hid_fd = linux_imu.?.fd;
        }
    }

    pub fn deinit(state: *State) void {
        const v4l2 = &state.sensor.platform_data.Linux;
        if (linux_imu) |*imu| {
            imu.close();
            linux_imu = null;
        }
        if (linux_spsc) |*imu| {
            imu.close();
            linux_spsc = null;
        }
        state.sensor.imu_hid_fd = -1;
        state.sensor.imu_spsc_fd = -1;
        if (state.sensor.right) |*right| {
            if (v4l2_enabled) zed.close(right.fd, right.buffers[0..right.buffer_len], right.streaming);
            state.sensor.right = null;
        }
        if (v4l2_enabled) zed.close(v4l2.fd, v4l2.buffers[0..v4l2.buffer_len], v4l2.streaming);
    }

    pub fn acquireCamera(state: *State) !bool {
        const v4l2 = &state.sensor.platform_data.Linux;
        return if (nano_enabled) acquireNanoPair(&state.sensor, v4l2, false) else acquireCameraFrame(&state.sensor, v4l2, false);
    }

    pub fn acquireImu(state: *State) !bool {
        if (comptime !v4l2_enabled) return false;
        const sample = if (comptime nano_enabled) sample: {
            const imu = if (linux_spsc) |*device| device else return error.ImuNotConfigured;
            break :sample imu.readImu() catch |err| switch (err) {
                error.WouldBlock => return false,
                else => return err,
            };
        } else sample: {
            const imu = if (linux_imu) |*device| device else return error.ImuNotConfigured;
            break :sample imu.readImu() catch |err| switch (err) {
                error.WouldBlock, error.HidShortReport, error.HidUnexpectedReport => return false,
                else => return err,
            };
        };
        const measurement = sample orelse return false;
        const buffer = &state.sensor.imu_buffer;
        if (buffer.len == buffer.items.len) {
            std.mem.copyForwards(sensor_types.ImuSample, buffer.items[0 .. buffer.len - 1], buffer.items[1..]);
            buffer.len -= 1;
        }
        try buffer.append(measurement);
        return true;
    }

    pub fn consumeImu(state: *State) void {
        sensor_types.consumeImu(state);
    }

    pub fn cameraFd(state: *const State) !std.posix.fd_t {
        if (state.sensor.platform_data != .Linux) return error.CameraNotConfigured;
        const fd = state.sensor.platform_data.Linux.fd;
        return if (fd >= 0) fd else error.CameraNotConfigured;
    }

    pub fn cameraRightFd(state: *const State) ?std.posix.fd_t {
        const right = if (state.sensor.right) |*eye| eye else return null;
        return if (right.fd >= 0) right.fd else null;
    }

    pub fn cameraPollFd(state: *const State, right_eye: bool) ?std.posix.fd_t {
        if (state.sensor.platform_data != .Linux) return null;
        const v4l2 = if (right_eye)
            if (state.sensor.right) |*right| right else return null
        else
            &state.sensor.platform_data.Linux;
        return if (v4l2.fd >= 0 and v4l2.pending == null) v4l2.fd else null;
    }

    pub fn imuFd(state: *const State) ?std.posix.fd_t {
        if (state.sensor.imu_spsc_fd >= 0) return state.sensor.imu_spsc_fd;
        if (state.sensor.imu_hid_fd < 0) return null;
        return state.sensor.imu_hid_fd;
    }

    pub fn ReceiveSensor(state: *State) !void {
        try captureV4l2Frame(&state.sensor, &state.sensor.platform_data.Linux);
        state.sensor.imu_ok = false;
    }
};
