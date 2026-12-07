//! RVP2 UDP JPEG preview stream for rover-viewer.
const std = @import("std");
const Io = std.Io;
const ImageEncode = @import("ImageEncode.zig");

pub const preview_width = 640;
pub const preview_height = 450;
pub const jpeg_quality: i32 = 80;
pub const max_jpeg = 48 * 1024;
pub const max_datagram = header_size + max_jpeg;
pub const header_size = 24;
pub const min_interval_s: f64 = 1.0 / 30.0;

pub fn encodeJpegFrame(session: u64, seq: u64, bgr: []const u8, width: usize, height: usize, out: []u8) !usize {
    std.debug.assert(bgr.len == width * height * 3);
    const pixels = preview_width * preview_height * 3;
    const small = std.heap.page_allocator.alloc(u8, pixels) catch return error.OutOfMemory;
    defer std.heap.page_allocator.free(small);
    ImageEncode.resizeAreaBgr(bgr, width, height, preview_width, preview_height, small);
    const jpeg = ImageEncode.encodeJpeg(small, preview_width, preview_height, jpeg_quality) catch return error.EncodeFailed;
    defer std.heap.page_allocator.free(jpeg);
    if (jpeg.len < 4 or jpeg.len > max_jpeg or jpeg[0] != 0xff or jpeg[1] != 0xd8) return error.EncodeFailed;
    const total = header_size + jpeg.len;
    if (total > out.len) return error.PacketTooLarge;
    @memcpy(out[0..4], "RVP2");
    std.mem.writeInt(u64, out[4..12], session, .little);
    std.mem.writeInt(u64, out[12..20], seq, .little);
    std.mem.writeInt(u32, out[20..24], @intCast(jpeg.len), .little);
    @memcpy(out[header_size..total], jpeg);
    return total;
}

pub const Sender = struct {
    socket: Io.net.Socket,
    dest: Io.net.IpAddress,

    pub fn open(io: Io, dest_literal: [:0]const u8) !Sender {
        const dest = try Io.net.IpAddress.parseLiteral(dest_literal);
        if (dest != .ip4) return error.UnsupportedAddressFamily;
        const bind: Io.net.IpAddress = .{ .ip4 = .unspecified(0) };
        return .{
            .socket = try bind.bind(io, .{ .mode = .dgram, .protocol = .udp }),
            .dest = dest,
        };
    }

    pub fn send(self: *const Sender, io: Io, bytes: []const u8) void {
        self.socket.send(io, &self.dest, bytes) catch {};
    }

    pub fn close(self: *Sender, io: Io) void {
        self.socket.close(io);
        self.* = undefined;
    }
};

test "rvp2 header size" {
    try std.testing.expectEqual(@as(usize, 24), header_size);
}