const builtin = @import("builtin");
const std = @import("std");
const IO = @import("IoInterface.zig");

const no_wait: std.Io.Timeout = .{ .duration = .{ .clock = .awake, .raw = .zero } };
const max_udp_parts = 64;

const SockAddr = extern union {
    any: std.posix.sockaddr,
    in: std.posix.sockaddr.in,
    in6: std.posix.sockaddr.in6,
};

pub const UdpPeer = struct {
    socket: std.Io.net.Socket,
    destination: std.Io.net.IpAddress,
};

/// Binds `local_port` on the same address family as `host` and targets `host:peer_port`.
/// `host` is an IPv4 or IPv6 literal; a bare IPv6 address needs no brackets.
pub fn udpOpenPeer(io: std.Io, host: []const u8, local_port: u16, peer_port: u16) !UdpPeer {
    const destination = (if (host.len >= 2 and host[0] == '[' and host[host.len - 1] == ']')
        std.Io.net.IpAddress.parseIp6(host[1 .. host.len - 1], peer_port)
    else
        std.Io.net.IpAddress.parse(host, peer_port)) catch return error.InvalidPeerAddress;
    const local: std.Io.net.IpAddress = switch (destination) {
        .ip4 => .{ .ip4 = .unspecified(local_port) },
        .ip6 => .{ .ip6 = .unspecified(local_port) },
    };
    const socket = try local.bind(io, .{ .mode = .dgram, .protocol = .udp });
    return .{ .socket = socket, .destination = destination };
}

// The same compile-time predicate controls allocation and the send path.
fn useBorrow(comptime Protocol: type, comptime S: type) bool {
    return S.can_borrow and @hasDecl(Protocol, "sealParts") and S.field_count + 2 <= max_udp_parts;
}

pub fn udpBufferSize(comptime Protocol: type, comptime S: type) usize {
    return if (useBorrow(Protocol, S)) 0 else IO.packetSize(Protocol, S);
}

/// Immediate Linux UDP send. No source reference is retained after return.
/// Caller supplies memory for the snapshot path (zero bytes for borrowing).
/// Source must remain unchanged through CRC calculation and sendmsg.
pub fn udpSend(socket: std.Io.net.Socket, destination: *const std.Io.net.IpAddress, comptime Protocol: type, comptime S: type, source: *const S.Data, buffer: []u8) !void {
    if (comptime useBorrow(Protocol, S)) {
        var header: [Protocol.header_size]u8 = undefined;
        var trailer: [Protocol.trailer_size]u8 = undefined;
        const parts = IO.borrowPacket(Protocol, S, source, &header, &trailer);
        try sendParts(socket, destination, &parts);
    } else {
        const packet = try IO.encodePacket(Protocol, S, source, buffer);
        try sendParts(socket, destination, &.{packet});
    }
}

/// One datagram from all nonempty segments; no intermediate contiguous payload.
/// A normal sendmsg copies into kernel-managed storage, not kernel zero-copy.
/// An empty segment list sends a zero-length datagram.
fn sendParts(socket: std.Io.net.Socket, destination: *const std.Io.net.IpAddress, parts: []const []const u8) !void {
    if (comptime builtin.os.tag != .linux) return error.ScatterGatherUnsupported;
    var iovecs: [max_udp_parts]std.posix.iovec_const = undefined;
    var count: usize = 0;
    var total: usize = 0;
    for (parts) |part| {
        if (part.len == 0) continue;
        if (count == iovecs.len) return error.TooManyParts;
        const sum = @addWithOverflow(total, part.len);
        if (sum[1] != 0) return error.MessageOversize;
        total = sum[0];
        iovecs[count] = .{ .base = part.ptr, .len = part.len };
        count += 1;
    }
    // Do not change the send path for zero or one segment.
    // Supply one empty iovec for an empty datagram.
    if (count == 0) {
        const empty: []const u8 = &.{};
        iovecs[0] = .{ .base = empty.ptr, .len = 0 };
        count = 1;
    }
    var storage: SockAddr = undefined;
    const name, const namelen = addressToSock(destination, &storage);
    const msg: std.posix.msghdr_const = .{
        .name = name,
        .namelen = namelen,
        .iov = iovecs[0..count].ptr,
        .iovlen = count,
        .control = null,
        .controllen = 0,
        .flags = 0,
    };
    // Return control to the caller on EINTR rather than retry indefinitely.
    const rc = std.os.linux.sendmsg(socket.handle, &msg, std.posix.MSG.NOSIGNAL | std.posix.MSG.DONTWAIT);
    switch (std.posix.errno(rc)) {
        .SUCCESS => {
            if (@as(usize, @intCast(rc)) != total) return error.InvalidDriverResult;
        },
        .INTR, .AGAIN => return error.WouldBlock,
        .MSGSIZE => return error.MessageOversize,
        .NOBUFS, .NOMEM => return error.SystemResources,
        .ACCES => return error.AccessDenied,
        .HOSTUNREACH => return error.HostUnreachable,
        .NETUNREACH => return error.NetworkUnreachable,
        .NETDOWN => return error.NetworkDown,
        .CONNRESET => return error.ConnectionResetByPeer,
        .PIPE, .NOTCONN => return error.SocketUnconnected,
        else => return error.Unexpected,
    }
}

fn addressToSock(address: *const std.Io.net.IpAddress, storage: *SockAddr) struct { *const std.posix.sockaddr, std.posix.socklen_t } {
    switch (address.*) {
        .ip4 => |ip4| {
            storage.in = .{
                .port = std.mem.nativeToBig(u16, ip4.port),
                .addr = @bitCast(ip4.bytes),
            };
            return .{ &storage.any, @sizeOf(std.posix.sockaddr.in) };
        },
        .ip6 => |ip6| {
            storage.in6 = .{
                .port = std.mem.nativeToBig(u16, ip6.port),
                .flowinfo = ip6.flow,
                .addr = ip6.bytes,
                .scope_id = ip6.interface.index,
            };
            return .{ &storage.any, @sizeOf(std.posix.sockaddr.in6) };
        },
    }
}

/// The returned data aliases buffer; sender metadata is preserved for peer filtering.
pub fn udpTryReceive(io: std.Io, socket: std.Io.net.Socket, buffer: []u8) !?std.Io.net.IncomingMessage {
    const packet = socket.receiveTimeout(io, buffer, no_wait) catch |err| {
        if (@as(anyerror, err) == error.Timeout or @as(anyerror, err) == error.WouldBlock) return null;
        return err;
    };
    if (packet.flags.trunc) return error.BufferTooSmall;
    return packet;
}

/// Receive one datagram and decode it into caller-owned state. No progress state.
/// expected_peer == null accepts any sender; use a peer filter for commands.
/// A peer address is not authentication. For application validation use
/// udpTryReceive followed by IO.decodePacketIntoChecked.
pub fn udpReceive(io: std.Io, socket: std.Io.net.Socket, expected_peer: ?*const std.Io.net.IpAddress, comptime Protocol: type, comptime S: type, destination: *S.Data, buffer: []u8) !bool {
    const message = (try udpTryReceive(io, socket, buffer)) orelse return false;
    if (expected_peer) |peer| {
        if (!message.from.eql(peer)) return error.UnexpectedPeer;
    }
    try IO.decodePacketInto(Protocol, S, message.data, destination);
    return true;
}

/// Framed serial messages use [u16 little-endian packet length][protocol packet].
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
    pub fn send(self: *SerialDriver, io: std.Io, comptime Protocol: type, comptime S: type, source: *const S.Data) !void {
        if (self.tx_failed) return error.StreamDesynchronized;
        if (self.busy()) return error.WouldBlock;
        self.tx_len = (try self.encodeFrame(Protocol, S, source)).len;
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

    /// Blocking send: the caller must keep the source unchanged until return.
    /// Borrows compatible fields; otherwise encodes in the caller's TX buffer.
    /// Waits for kernel acceptance, not for physical UART drain. This Linux
    /// path uses poll/write directly and does not use std.Io cancellation.
    /// A stalled port has a 1000 ms readiness-wait timeout, not a total deadline.
    /// Never interleave with a pending non-blocking message.
    pub fn sendBlocking(self: *SerialDriver, comptime Protocol: type, comptime S: type, source: *const S.Data) !void {
        if (self.tx_failed) return error.StreamDesynchronized;
        if (self.busy()) return error.WouldBlock;
        if (comptime S.can_borrow and @hasDecl(Protocol, "sealParts")) {
            const frame_len = try serialFrameSize(Protocol, S);
            var prefix: [2]u8 = undefined;
            var header: [Protocol.header_size]u8 = undefined;
            var trailer: [Protocol.trailer_size]u8 = undefined;
            std.mem.writeInt(u16, &prefix, @intCast(frame_len - 2), .little);
            const parts = IO.borrowPacket(Protocol, S, source, &header, &trailer);
            // Conservatively poison TX on any write failure: the receiver
            // might already have received an incomplete frame.
            errdefer self.tx_failed = true;
            try writeAllBlocking(self.file, &prefix);
            for (parts) |part| try writeAllBlocking(self.file, part);
        } else {
            const frame = try self.encodeFrame(Protocol, S, source);
            errdefer self.tx_failed = true;
            try writeAllBlocking(self.file, frame);
        }
    }

    /// Read at most one prefix and one body segment. Return true only after a
    /// complete validated packet was committed. Keep the same schema while
    /// receiving a partial frame. A failed stream requires peer resynchronization.
    pub fn receive(self: *SerialDriver, io: std.Io, comptime Protocol: type, comptime S: type, destination: *S.Data) !bool {
        return self.receiveChecked(io, Protocol, S, destination, IO.acceptAll);
    }

    /// Same as receive, with application validation before committing state.
    /// The length prefix is not authenticated/CRC-protected, so a framing or
    /// packet error can mean alignment was lost: poison RX on any rejected
    /// packet, including validation errors. Recovery must be coordinated with the peer.
    pub fn receiveChecked(self: *SerialDriver, io: std.Io, comptime Protocol: type, comptime S: type, destination: *S.Data, comptime validator: anytype) !bool {
        if (!(try self.receiveFrame(io, Protocol, S))) return false;
        defer self.clearRx();
        IO.decodePacketIntoChecked(Protocol, S, self.rx_buffer[2..self.rx_frame_len], destination, validator) catch |err| {
            self.rx_failed = true;
            return err;
        };
        return true;
    }

    pub fn close(self: *SerialDriver, io: std.Io) void {
        self.file.close(io);
    }

    /// Writes the length prefix and packet into `tx_buffer`; returns the whole frame.
    fn encodeFrame(self: *SerialDriver, comptime Protocol: type, comptime S: type, source: *const S.Data) ![]const u8 {
        const frame_len = try serialFrameSize(Protocol, S);
        if (self.tx_buffer.len < frame_len) return error.BufferTooSmall;
        const packet = try IO.encodePacket(Protocol, S, source, self.tx_buffer[2..frame_len]);
        std.mem.writeInt(u16, self.tx_buffer[0..2], @intCast(packet.len), .little);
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

    fn receiveFrame(self: *SerialDriver, io: std.Io, comptime Protocol: type, comptime S: type) !bool {
        if (self.rx_failed) return error.StreamDesynchronized;
        const expected = try serialFrameSize(Protocol, S);
        if (self.rx_buffer.len < expected) return error.BufferTooSmall;
        if (self.rx_frame_len != 0 and self.rx_frame_len != expected) {
            self.rx_failed = true;
            return error.InvalidFrameLength;
        }
        if (self.rx_frame_len == 0) {
            self.rx_filled += try self.readInto(io, self.rx_buffer[self.rx_filled..2]);
            if (self.rx_filled < 2) return false;
            const packet_len = std.mem.readInt(u16, self.rx_buffer[0..2], .little);
            // Fixed-size schema: reject wrong lengths before reading a body.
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

/// Required caller-owned storage for non-blocking TX, RX, or blocking snapshot.
/// Blocking borrowing can use a zero-length TX buffer instead.
pub fn serialFrameSize(comptime Protocol: type, comptime S: type) !usize {
    const n = IO.packetSize(Protocol, S);
    if (n == 0 or n > 65535 or n > std.math.maxInt(usize) - 2) return error.MessageTooLarge;
    return n + 2;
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

test "udp packet round trip for snapshot and borrowed messages" {
    try expectUdpRoundTrip(@as(struct { a: u32, b: f64, c: bool }, .{ .a = 7, .b = 2.5, .c = true }));
    try expectUdpRoundTrip(@as(struct { a: u32, b: f64 }, .{ .a = 7, .b = 2.5 }));
}

fn expectUdpRoundTrip(sent: anytype) !void {
    const io = std.testing.io;
    const Message = @TypeOf(sent);
    const S = IO.Schema(Message, null);
    const P = IO.RoboticsProtocol;
    const loopback = try std.Io.net.IpAddress.parseIp4("127.0.0.1", 0);
    const left = try loopback.bind(io, .{ .mode = .dgram, .protocol = .udp });
    defer left.close(io);
    const right = try loopback.bind(io, .{ .mode = .dgram, .protocol = .udp });
    defer right.close(io);

    var tx: [udpBufferSize(P, S)]u8 = undefined;
    try udpSend(left, &right.address, P, S, &sent, &tx);

    var rx: [IO.packetSize(P, S)]u8 = undefined;
    var received = std.mem.zeroes(Message);
    try std.testing.expect(try udpReceive(io, right, &left.address, P, S, &received, &rx));
    try std.testing.expectEqual(sent, received);
    try std.testing.expect(!try udpReceive(io, right, &left.address, P, S, &received, &rx));
}

test "unknown serial baud is rejected" {
    if (builtin.os.tag != .linux) return;
    try std.testing.expectError(error.UnknownBaud, serialOpen(std.testing.io, "/dev/null", 1, &.{}, &.{}));
}

test "nonblocking framed serial I/O over a pipe" {
    if (builtin.os.tag != .linux) return;
    const io = std.testing.io;
    const linux = std.os.linux;
    var fds: [2]linux.fd_t = undefined;
    try std.testing.expectEqual(linux.E.SUCCESS, linux.errno(linux.pipe2(&fds, .{ .NONBLOCK = true, .CLOEXEC = true })));
    const Message = struct { value: u32 };
    const S = IO.Schema(Message, null);
    const P = IO.RoboticsProtocol;
    var tx: [try serialFrameSize(P, S)]u8 = undefined;
    var rx: [tx.len]u8 = undefined;
    var reader: SerialDriver = .{ .file = .{ .handle = fds[0], .flags = .{ .nonblocking = true } }, .tx_buffer = &.{}, .rx_buffer = &rx };
    defer reader.close(io);
    var writer: SerialDriver = .{ .file = .{ .handle = fds[1], .flags = .{ .nonblocking = true } }, .tx_buffer = &tx, .rx_buffer = &.{} };
    defer writer.close(io);
    var received: Message = .{ .value = 0 };
    try std.testing.expect(!try reader.receive(io, P, S, &received));
    try writer.send(io, P, S, &.{ .value = 42 });
    try std.testing.expect(try reader.receive(io, P, S, &received));
    try std.testing.expectEqual(@as(u32, 42), received.value);
}
