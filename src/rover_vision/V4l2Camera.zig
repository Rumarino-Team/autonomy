//! Linux V4L2 mmap capture (MentorPi USB cam: MJPEG only).
const std = @import("std");
const linux = std.os.linux;
const posix = std.posix;
const v4l = @import("v4l2_linux");

pub const default_device: [:0]const u8 = "/dev/video0";

extern fn rover_jpeg_to_bgr(
    jpg: [*]const u8,
    jpg_len: usize,
    bgr: [*]u8,
    cap: usize,
    width_out: *u32,
    height_out: *u32,
) c_int;

const MMAP_RING_BUFFER_COUNT = 4;
const CAPTURE_QUEUE_TYPE = v4l.V4L2_BUF_TYPE_VIDEO_CAPTURE;
const CAPTURE_MEMORY_MMAP = v4l.V4L2_MEMORY_MMAP;
const CAPTURE_PIXEL_FORMAT = v4l.V4L2_PIX_FMT_MJPEG;
const MmapSlice = []align(std.heap.page_size_min) u8;

pub const Frame = struct {
    width: u32,
    height: u32,
    stride: u32,
    sampled_at_ns: u64,
    seq: u64,
};

pub const Camera = struct {
    fd: linux.fd_t,
    width: u32,
    height: u32,
    buf_count: u8,
    bufs: [MMAP_RING_BUFFER_COUNT]MmapSlice = @splat(&.{}),
    seq: u64 = 0,

    pub fn open(device: [:0]const u8, width: u32, height: u32) !Camera {
        if (device.len == 0) return error.DeviceOpenFailed;
        const fd: linux.fd_t = while (true) {
            const result = linux.open(device, .{ .ACCMODE = .RDWR, .CLOEXEC = true }, 0);
            switch (linux.errno(result)) {
                .SUCCESS => break @intCast(result),
                .INTR => continue,
                else => return error.DeviceOpenFailed,
            }
        };

        var self: Camera = .{
            .fd = fd,
            .width = width,
            .height = height,
            .buf_count = 0,
        };
        errdefer self.deinit();

        var fmt: v4l.v4l2_format = std.mem.zeroes(v4l.v4l2_format);
        fmt.type = CAPTURE_QUEUE_TYPE;
        fmt.fmt.pix.width = width;
        fmt.fmt.pix.height = height;
        fmt.fmt.pix.field = v4l.V4L2_FIELD_NONE;
        fmt.fmt.pix.pixelformat = CAPTURE_PIXEL_FORMAT;
        if (v4l2Ioctl(self.fd, v4l.VIDIOC_S_FMT, @intFromPtr(&fmt)) != .SUCCESS) return error.DeviceOpenFailed;
        if (fmt.fmt.pix.pixelformat != CAPTURE_PIXEL_FORMAT) return error.UnsupportedPixelFormat;

        if (v4l2Ioctl(self.fd, v4l.VIDIOC_G_FMT, @intFromPtr(&fmt)) != .SUCCESS) return error.DeviceOpenFailed;
        self.width = fmt.fmt.pix.width;
        self.height = fmt.fmt.pix.height;
        std.log.info("v4l2 camera: {s} {d}x{d} MJPEG", .{ device, self.width, self.height });

        var req: v4l.v4l2_requestbuffers = std.mem.zeroes(v4l.v4l2_requestbuffers);
        req.count = MMAP_RING_BUFFER_COUNT;
        req.type = CAPTURE_QUEUE_TYPE;
        req.memory = CAPTURE_MEMORY_MMAP;
        if (v4l2Ioctl(self.fd, v4l.VIDIOC_REQBUFS, @intFromPtr(&req)) != .SUCCESS) return error.DeviceOpenFailed;
        if (req.count < 2) return error.DeviceOpenFailed;

        self.buf_count = @intCast(req.count);
        var i: u32 = 0;
        while (i < req.count) : (i += 1) {
            var vbuf: v4l.v4l2_buffer = std.mem.zeroes(v4l.v4l2_buffer);
            vbuf.type = CAPTURE_QUEUE_TYPE;
            vbuf.memory = CAPTURE_MEMORY_MMAP;
            vbuf.index = i;
            if (v4l2Ioctl(self.fd, v4l.VIDIOC_QUERYBUF, @intFromPtr(&vbuf)) != .SUCCESS) return error.DeviceOpenFailed;

            const memory = posix.mmap(
                null,
                vbuf.length,
                posix.PROT{ .READ = true, .WRITE = true },
                posix.MAP{ .TYPE = .SHARED },
                self.fd,
                vbuf.m.offset,
            ) catch return error.DeviceOpenFailed;
            errdefer {
                posix.munmap(memory);
                self.bufs[i] = &.{};
            }
            self.bufs[i] = memory;
            if (v4l2Ioctl(self.fd, v4l.VIDIOC_QBUF, @intFromPtr(&vbuf)) != .SUCCESS) return error.DeviceOpenFailed;
        }

        var stream_type: i32 = @intCast(CAPTURE_QUEUE_TYPE);
        if (v4l2Ioctl(self.fd, v4l.VIDIOC_STREAMON, @intFromPtr(&stream_type)) != .SUCCESS) return error.DeviceOpenFailed;
        return self;
    }

    pub fn deinit(self: *Camera) void {
        if (self.buf_count > 0) {
            var stream_type: i32 = @intCast(CAPTURE_QUEUE_TYPE);
            _ = v4l2Ioctl(self.fd, v4l.VIDIOC_STREAMOFF, @intFromPtr(&stream_type));
        }
        var i: usize = 0;
        while (i < self.buf_count) : (i += 1) {
            if (self.bufs[i].len != 0) posix.munmap(self.bufs[i]);
        }
        self.buf_count = 0;
        _ = linux.close(self.fd);
        self.* = undefined;
    }

    pub fn captureBgr(self: *Camera, dest: []u8) !Frame {
        var vbuf: v4l.v4l2_buffer = std.mem.zeroes(v4l.v4l2_buffer);
        vbuf.type = CAPTURE_QUEUE_TYPE;
        vbuf.memory = CAPTURE_MEMORY_MMAP;
        if (v4l2Ioctl(self.fd, v4l.VIDIOC_DQBUF, @intFromPtr(&vbuf)) != .SUCCESS) return error.CaptureFailed;
        defer _ = v4l2Ioctl(self.fd, v4l.VIDIOC_QBUF, @intFromPtr(&vbuf));

        const index = vbuf.index;
        if (index >= self.buf_count) return error.CaptureFailed;

        const mapped = self.bufs[index][0..vbuf.bytesused];
        var w: u32 = 0;
        var h: u32 = 0;
        if (rover_jpeg_to_bgr(mapped.ptr, mapped.len, dest.ptr, dest.len, &w, &h) == 0) return error.CaptureFailed;
        self.width = w;
        self.height = h;

        flipBgr180(dest[0 .. @as(usize, self.width) * @as(usize, self.height) * 3], self.width, self.height);

        var ts: linux.timespec = .{ .sec = 0, .nsec = 0 };
        _ = std.c.clock_gettime(std.c.CLOCK.MONOTONIC, &ts);
        self.seq += 1;
        return .{
            .width = self.width,
            .height = self.height,
            .stride = self.width * 3,
            .sampled_at_ns = @as(u64, @intCast(ts.sec)) * 1_000_000_000 + @as(u64, @intCast(ts.nsec)),
            .seq = self.seq,
        };
    }
};

fn v4l2Ioctl(fd: linux.fd_t, request: u32, arg: usize) linux.E {
    while (true) {
        const result = linux.errno(linux.ioctl(fd, request, arg));
        if (result != .INTR) return result;
    }
}

fn flipBgr180(bgr: []u8, width: u32, height: u32) void {
    const pixels = @as(usize, width) * @as(usize, height);
    var i: usize = 0;
    while (i < pixels / 2) : (i += 1) {
        const j = pixels - 1 - i;
        const a = i * 3;
        const b = j * 3;
        const tmp: [3]u8 = .{ bgr[a], bgr[a + 1], bgr[a + 2] };
        bgr[a] = bgr[b];
        bgr[a + 1] = bgr[b + 1];
        bgr[a + 2] = bgr[b + 2];
        bgr[b] = tmp[0];
        bgr[b + 1] = tmp[1];
        bgr[b + 2] = tmp[2];
    }
}