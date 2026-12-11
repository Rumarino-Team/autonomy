//! ZED 2i side-by-side capture through V4L2 (YUYV) on Linux.
//! Uses mmap streaming: the driver fills a ring of kernel buffers mapped into this process,
//! so the YUYV to RGB conversion is the only copy after the driver.
const std = @import("std");
const Sample = @import("Sample.zig");

const c = @import("v4l2_c");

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
        fmt.fmt.pix.pixelformat = c.V4L2_PIX_FMT_YUYV;
        fmt.fmt.pix.field = c.V4L2_FIELD_NONE;
        try xioctl(fd, c.VIDIOC_S_FMT, &fmt);
        if (fmt.fmt.pix.pixelformat != c.V4L2_PIX_FMT_YUYV) return error.V4l2YuyvUnsupported;

        self.width = fmt.fmt.pix.width;
        self.height = fmt.fmt.pix.height;
        self.stride = if (fmt.fmt.pix.bytesperline != 0) fmt.fmt.pix.bytesperline else self.width * 2;
        if (self.width < 2 or self.height == 0 or self.stride < self.width * 2) return error.V4l2InvalidGeometry;
        if (@as(usize, self.width / 2) * self.height * 3 > Sample.max_rgb_bytes) return error.ImageTooLarge;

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

    pub fn capture(self: *ZedV4l2, sample: *Sample.Sample) !void {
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

fn dequeue(fd: c_int) !?Buffer {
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
