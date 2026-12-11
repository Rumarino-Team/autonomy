//! ZED 2i side-by-side capture through V4L2 (YUYV) on Linux.
const std = @import("std");
const Sample = @import("Sample");

const c = @cImport({
    @cInclude("sys/ioctl.h");
    @cInclude("linux/videodev2.h");
});

pub const ZedV4l2 = struct {
    fd: std.posix.fd_t,
    width: u32,
    height: u32,

    pub fn open(device_path: []const u8) !ZedV4l2 {
        const fd = try std.posix.open(device_path, .{ .ACCMODE = .RDONLY }, 0);
        errdefer std.posix.close(fd);

        var fmt: c.v4l2_format = std.mem.zeroes(c.v4l2_format);
        fmt.type = c.V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (c.ioctl(@intCast(fd), c.VIDIOC_G_FMT, &fmt) < 0) return error.V4l2FormatQueryFailed;
        const width: u32 = @intCast(fmt.fmt.pix.width);
        const height: u32 = @intCast(fmt.fmt.pix.height);
        if (width == 0 or height == 0) return error.V4l2InvalidGeometry;
        return .{ .fd = fd, .width = width, .height = height };
    }

    pub fn deinit(self: *ZedV4l2) void {
        std.posix.close(self.fd);
        self.* = undefined;
    }

    pub fn capture(self: *ZedV4l2, sample: *Sample.Sample) !void {
        sample.* = .{};
        sample.image_width = self.width;
        sample.image_height = self.height;
        sample.timestamp = @intCast(std.time.nanoTimestamp());

        const half_w = self.width / 2;
        const row_bytes = self.width * 2;
        const frame_bytes = row_bytes * self.height;
        var yuyv = try std.heap.page_allocator.alloc(u8, frame_bytes);
        defer std.heap.page_allocator.free(yuyv);

        var offset: usize = 0;
        while (offset < frame_bytes) {
            const n = std.posix.read(self.fd, yuyv[offset..]) catch |err| switch (err) {
                error.WouldBlock => {
                    std.Thread.sleep(2 * std.time.ns_per_ms);
                    continue;
                },
                else => return err,
            };
            if (n == 0) return error.EndOfStream;
            offset += n;
        }

        const rgb_len = half_w * self.height * 3;
        if (rgb_len * 2 > Sample.max_rgb_bytes * 2) return error.ImageTooLarge;
        yuyvHalfToRgb(yuyv, self.width, self.height, half_w, 0, sample.image_bytes[0..rgb_len]);
        yuyvHalfToRgb(yuyv, self.width, self.height, half_w, half_w, sample.image_bytes[rgb_len .. rgb_len * 2]);
        sample.image_bytes_len = rgb_len * 2;
    }
};

fn yuyvHalfToRgb(yuyv: []const u8, full_width: u32, height: u32, half_width: u32, x0: u32, out: []u8) void {
    const row_bytes = full_width * 2;
    var y: u32 = 0;
    while (y < height) : (y += 1) {
        const row = y * row_bytes;
        var x: u32 = 0;
        var o: usize = @as(usize, y) * half_width * 3;
        while (x < half_width) : (x += 1) {
            const ix = x0 + x;
            const base = row + ix / 2 * 4;
            if (base + 3 >= yuyv.len) return;
            const y_val: i32 = @intCast(yuyv[base + if (ix % 2 == 0) 0 else 2]);
            const u_val: i32 = @intCast(yuyv[base + 1]) - 128;
            const v_val: i32 = @intCast(yuyv[base + 3]) - 128;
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