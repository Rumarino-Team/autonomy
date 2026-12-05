const builtin = @import("builtin");
const std = @import("std");
const IoInterface = @import("IoInterface.zig");

const no_wait: std.Io.Timeout = .{ .duration = .{ .clock = .awake, .raw = .zero } };

pub fn udpOpen(
    io: std.Io,
    local: std.Io.net.IpAddress,
    destination: std.Io.net.IpAddress,
) !IoInterface.UdpChannel {
    const socket = try local.bind(io, .{ .mode = .dgram, .protocol = .udp });
    return .{ .socket = socket, .destination = destination };
}

pub const TcpDriver = struct {
    stream: std.Io.net.Stream,

    pub fn read(self: *TcpDriver, io: std.Io, buf: []u8) !usize {
        if (buf.len == 0) return 0;
        var data = [_][]u8{buf};
        const result = io.operateTimeout(.{ .net_read = .{
            .socket_handle = self.stream.socket.handle,
            .data = &data,
        } }, no_wait) catch |err| switch (err) {
            error.Timeout => return 0,
            else => return err,
        };
        const got = result.net_read catch |err| return err;
        if (got.data_len == 0) return error.EndOfStream;
        return got.data_len;
    }

    pub fn write(self: *TcpDriver, io: std.Io, bytes: []const u8) !usize {
        if (bytes.len == 0) return 0;
        const result = io.operateTimeout(.{ .net_write = .{
            .socket_handle = self.stream.socket.handle,
            .data = &.{bytes},
        } }, no_wait) catch |err| switch (err) {
            error.Timeout => return 0,
            else => return err,
        };
        const n = result.net_write catch |err| return err;
        if (n == 0) return error.BrokenPipe;
        return n;
    }

    pub fn close(self: *TcpDriver, io: std.Io) void {
        self.stream.close(io);
    }
};

pub fn tcpOpen(io: std.Io, destination: std.Io.net.IpAddress) !TcpDriver {
    const stream = try destination.connect(io, .{ .mode = .stream, .protocol = .tcp });
    return .{ .stream = stream };
}

pub const SerialDriver = struct {
    file: std.Io.File,

    pub fn read(self: *SerialDriver, io: std.Io, buf: []u8) !usize {
        return readFile(io, self.file, buf);
    }

    pub fn write(self: *SerialDriver, io: std.Io, bytes: []const u8) !usize {
        return writeFile(io, self.file, bytes);
    }

    pub fn close(self: *SerialDriver, io: std.Io) void {
        self.file.close(io);
    }
};

pub fn serialOpen(io: std.Io, path: [:0]const u8, baud: u32) !SerialDriver {
    return switch (builtin.os.tag) {
        .linux => serialOpenLinux(io, path, baud),
        else => error.SerialUnsupported,
    };
}

fn readFile(io: std.Io, file: std.Io.File, buf: []u8) !usize {
    if (buf.len == 0) return 0;
    const result = io.operateTimeout(.{ .file_read_streaming = .{
        .file = file,
        .data = &.{buf},
    } }, no_wait) catch |err| switch (err) {
        error.Timeout => return 0,
        else => return err,
    };
    return result.file_read_streaming catch |err| switch (err) {
        error.WouldBlock => 0,
        else => return err,
    };
}

fn writeFile(io: std.Io, file: std.Io.File, bytes: []const u8) !usize {
    if (bytes.len == 0) return 0;
    const result = io.operateTimeout(.{ .file_write_streaming = .{
        .file = file,
        .data = &.{bytes},
    } }, no_wait) catch |err| switch (err) {
        error.Timeout => return 0,
        else => return err,
    };
    const n = result.file_write_streaming catch |err| switch (err) {
        error.WouldBlock => return 0,
        else => return err,
    };
    if (n == 0) return error.BrokenPipe;
    return n;
}

fn serialOpenLinux(io: std.Io, path: [:0]const u8, baud: u32) !SerialDriver {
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

    return .{ .file = file };
}

test "udp datagram arrives once" {
    const io = std.testing.io;
    const loopback = try std.Io.net.IpAddress.parseIp4("127.0.0.1", 0);
    var left = try udpOpen(io, loopback, loopback);
    defer left.socket.close(io);
    var right = try udpOpen(io, loopback, loopback);
    defer right.socket.close(io);
    left.destination = right.socket.address;
    right.destination = left.socket.address;

    try left.send(io, "ping");
    var buf: [16]u8 = undefined;
    const n = (try right.receive(io, &buf)).?;
    try std.testing.expectEqualStrings("ping", buf[0..n]);
    try std.testing.expectEqual(null, try right.receive(io, &buf));
}

test "tcp stream channel delivers one packet" {
    const io = std.testing.io;
    const loopback = try std.Io.net.IpAddress.parseIp4("127.0.0.1", 0);
    var listener = try loopback.listen(io, .{});
    defer listener.deinit(io);

    const Channel = IoInterface.StreamChannel(TcpDriver, 64);
    var client: Channel = .{ .driver = try tcpOpen(io, listener.socket.address) };
    defer client.driver.close(io);
    var server: Channel = .{ .driver = .{ .stream = try listener.accept(io) } };
    defer server.driver.close(io);

    const payload = "hello";
    try client.send(io, payload);
    while (client.tx_len != 0) try client.poll(io);

    var buf: [64]u8 = undefined;
    const n = while (true) {
        if (try server.receive(io, &buf)) |len| break len;
    };
    try std.testing.expectEqualStrings(payload, buf[0..n]);
}

test "unknown serial baud is rejected" {
    if (builtin.os.tag != .linux) return;
    try std.testing.expectError(error.UnknownBaud, serialOpen(std.testing.io, "/dev/null", 1));
}
