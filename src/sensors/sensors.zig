//! Cameras and sensor capture: the ZED 2i V4L2 driver, the stereo sample layout,
//! the legacy capture `Device`, and the runtime v2 sensor stage.
const std = @import("std");
const math = @import("../math.zig");
const context = @import("../Context.zig");
const State = @import("../Context.zig").State;
const zed_enabled = @import("build_options").zed_camera;
const simulator_enabled = @import("build_options").simulator;
const SimSession = if (simulator_enabled) context.SimulationWorldContext else void;
const SimulationWorld = if (simulator_enabled) @import("../simulator/SimulationWorld.zig") else void;
/// Only usable when built with `-Dzed-camera`; guard every call with `zed_enabled`.
const zed = ZedV4l2Driver;

/// ZED 2i side-by-side capture through V4L2 (YUYV) on Linux.
/// Uses mmap streaming: the driver fills a ring of kernel buffers mapped into this process,
/// so the YUYV to RGB conversion is the only copy after the driver.
const ZedV4l2Driver = struct {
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
            if (@as(usize, self.width / 2) * self.height * 3 > max_rgb_bytes) return error.ImageTooLarge;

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

        pub fn capture(self: *ZedV4l2, sample: *Sample) !void {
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
};

pub const max_rgb_bytes: usize = 1920 * 1200 * 3;

/// Shared stereo sample layout for capture backends and ComputerVision.
pub const Sample = struct {
    timestamp: u64 = 0,
    image_width: u32 = 0,
    image_height: u32 = 0,
    accel: math.Vector3f = @splat(0),
    gyro: math.Vector3f = @splat(0),
    imu_quat: math.Quaternionf = .{ 0, 0, 0, 1 },
    pressure_depth: f64 = 0,
    pressure_depth_ok: bool = false,
    image_bytes: [max_rgb_bytes * 2]u8 = undefined,
    image_bytes_len: usize = 0,
    ground_truth: GroundTruth = .{},
};

pub const GroundTruth = context.GroundTruth;

/// Raw stereo capture and IMU samples. No detection or pose estimation.
pub const Device = struct {
    backend: Backend = .none,
    simulator: if (simulator_enabled) ?*SimSession else ?*u8 = null,
    zed: ?*zed.ZedV4l2 = null,

    pub const Backend = enum {
        none,
        simulator,
        zed_v4l2,
    };

    pub fn initZed(allocator: std.mem.Allocator, device_path: []const u8) !Device {
        if (!zed_enabled) return error.ZedCameraNotBuilt;
        const cam = try allocator.create(zed.ZedV4l2);
        cam.* = try zed.ZedV4l2.open(device_path);
        return .{ .backend = .zed_v4l2, .zed = cam };
    }

    pub fn deinit(self: *Device, allocator: std.mem.Allocator) void {
        if (zed_enabled) if (self.zed) |cam| {
            cam.deinit();
            allocator.destroy(cam);
        };
        self.* = .{};
    }

    pub fn getFrame(self: *Device, io: std.Io, sample: *Sample) !void {
        sample.* = .{};
        switch (self.backend) {
            .none => return error.CameraNotConfigured,
            .simulator => {
                if (!simulator_enabled) return error.CameraNotConfigured;
                const session = self.simulator orelse return error.CameraNotConfigured;
                var sim: context.SensorSimulatedData = .{};
                try captureSimulation(&sim, session);
                sample.timestamp = sim.timestamp_ns;
                sample.image_width = sim.image_width;
                sample.image_height = sim.image_height;
                sample.accel = sim.accel;
                sample.gyro = sim.gyro;
                sample.imu_quat = sim.imu_quat;
                sample.pressure_depth = sim.pressure_depth;
                sample.pressure_depth_ok = sim.pressure_depth_ok;
                sample.ground_truth = sim.ground_truth;
                _ = io;
            },
            .zed_v4l2 => {
                if (!zed_enabled) return error.CameraNotConfigured;
                const cam = self.zed orelse return error.CameraNotConfigured;
                try cam.capture(sample);
            },
        }
    }
};

/// Points `sensor.rgb` at the newest driver buffer without copying it.
pub fn captureV4l2Frame(sensor: *context.SensorContext, v4l2: *context.V4l2Data) !void {
    if (!zed_enabled) return error.ZedCameraNotBuilt;
    if (v4l2.held_index) |index| {
        v4l2.held_index = null;
        try zed.enqueue(v4l2.fd, index);
    }

    const buf = try zed.dequeueLatest(v4l2.fd);
    errdefer zed.enqueue(v4l2.fd, buf.index) catch {};
    if (buf.index >= v4l2.buffer_len) return error.V4l2BadBufferIndex;
    if (buf.bytesused < @as(usize, v4l2.stride) * v4l2.height) return error.V4l2ShortFrame;

    v4l2.held_index = buf.index;
    sensor.rgb = .{
        .data = v4l2.buffers[buf.index][0..buf.bytesused],
        .width = v4l2.width,
        .height = v4l2.height,
        .stride = v4l2.stride,
        .format = .yuyv,
        .timestamp_ns = zed.timestampNs(&buf),
        .sequence = buf.sequence,
    };
}

/// Reads the simulated IMU, pressure, and camera ground truth of the current tick into `sim`.
pub fn captureSimulation(sim: *context.SensorSimulatedData, world: *const context.SimulationWorldContext) !void {
    if (!simulator_enabled) return error.SimulatorNotBuilt;
    const obs = world.observation;
    sim.* = .{};
    sim.timestamp_ns = SimulationWorld.timestamp(world);
    sim.image_width = obs.image_width;
    sim.image_height = obs.image_height;
    sim.accel = obs.accel;
    sim.gyro = obs.gyro;
    sim.imu_quat = obs.imu;
    sim.pressure_depth = @floatCast(obs.depth);
    sim.pressure_depth_ok = obs.depth_ok;
    sim.ground_truth.active = true;
    sim.ground_truth.camera_pose = obs.body;
    sim.ground_truth.position_ok = .{
        obs.position_axes & 1 != 0,
        obs.position_axes & 2 != 0,
        obs.position_axes & 4 != 0,
    };
    sim.ground_truth.attitude_ok = .{
        obs.attitude_axes & 1 != 0,
        obs.attitude_axes & 2 != 0,
        obs.attitude_axes & 4 != 0,
    };
    for (obs.objects[0..@min(obs.objects.len, context.max_objects)], 0..) |object, i| {
        if (object.cls > 255) return error.InvalidObjectClass;
        sim.ground_truth.objects[i] = .{
            .bbox = .{ .pose = object.pose, .size = object.size },
            .top_left = .{ .x = object.x0, .y = object.y0 },
            .bottom_right = .{ .x = object.x1, .y = object.y1 },
            .id = object.id,
            .cls = @intCast(object.cls),
        };
        sim.ground_truth.objects_len += 1;
    }
}

fn openV4l2(sensor: *context.SensorContext, device_path: []const u8) !void {
    if (!zed_enabled) return error.ZedCameraNotBuilt;
    const device = try zed.ZedV4l2.open(device_path);
    var v4l2: context.V4l2Data = .{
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
    sensor.platform_data = .{ .Linux = v4l2 };
}

pub fn init(state: *State) !void {
    switch (context.Configuration.platform) {
        .Linux => try openV4l2(&state.sensor, context.Configuration.camera_device),
        .Simulation => state.sensor.platform_data = .{ .Simulation = .{} },
    }
}

pub fn deinit(state: *State) void {
    switch (state.sensor.platform_data) {
        .Linux => |*v4l2| if (zed_enabled) zed.close(v4l2.fd, v4l2.buffers[0..v4l2.buffer_len], v4l2.streaming),
        .Simulation => {},
    }
}

fn publishSimulationImu(sensor: *context.SensorContext, sim: *const context.SensorSimulatedData) void {
    sensor.imu = .{
        .linear_acceleration = sim.accel,
        .angular_velocity = sim.gyro,
        .orientation = sim.imu_quat,
        .magnetic_field = null,
        .temperature_c = 0,
        .timestamp_ns = sim.timestamp_ns,
    };
    sensor.imu_ok = true;
}

pub fn ReceiveSensor(state: *State) !void {
    switch (state.sensor.platform_data) {
        .Linux => |*v4l2| {
            try captureV4l2Frame(&state.sensor, v4l2);
            state.sensor.imu_ok = false;
        },
        .Simulation => |*sim| {
            try captureSimulation(sim, &state.simulator);
            publishSimulationImu(&state.sensor, sim);
        },
    }
}