//! Cameras and sensor capture: the ZED 2i V4L2 driver, the stereo sample layout,
//! the legacy capture `Device`, simulated sensor generation, and the runtime v2 sensor stage.
const std = @import("std");
const math = @import("../../math.zig");
const context = @import("../../Context.zig");
const State = context.State;
const zed_enabled = @import("build_options").zed_camera;
const nano_enabled = @import("build_options").zed_x_nano;
const v4l2_enabled = zed_enabled or nano_enabled;
const simulator_enabled = @import("build_options").simulator;
const SimulationWorld = if (simulator_enabled) @import("../../simulator/SimulationWorld.zig") else void;
const SimSession = if (simulator_enabled) SimulationWorld.SimulationWorldContext else void;
const abi = @import("../../simulator/Abi.zig");
const runtime = abi.runtime;
const compile = abi.compile;

pub const imu_hz: usize = 400;
pub const imu_samples_per_tick = (imu_hz + context.mission_hz - 1) / context.mission_hz;
pub const imu_buffer_ticks: usize = 3;
pub const imu_buffer_capacity = imu_samples_per_tick * imu_buffer_ticks;

pub const ImuSample = struct {
    /// Body frame, m/s^2, gravity included.
    linear_acceleration: context.Vector3,
    /// Body frame, rad/s.
    angular_velocity: context.Vector3,
    /// Only present if the IMU fuses orientation onboard.
    orientation: ?context.Vector4,
    magnetic_field: ?context.Vector3,
    temperature_c: f32,
    timestamp_ns: u64,
};
pub const ImuNoise = struct {
    accel_noise_density: f64,
    accel_random_walk: f64,
    gyro_noise_density: f64,
    gyro_random_walk: f64,
};

pub const ImuBuffer = struct {
    items: [imu_buffer_capacity]ImuSample = undefined,
    len: usize = 0,

    pub fn append(self: *ImuBuffer, sample: ImuSample) !void {
        if (self.len == self.items.len)
            return error.ImuBuferFull;
        self.items[self.len] = sample;
        self.len += 1;
    }
    pub fn measurements(self: *const ImuBuffer) []const ImuSample {
        return self.items[0..self.len];
    }
    pub fn reset(self: *ImuBuffer) void {
        self.len = 0;
    }
};

const CameraType = enum(u8) {
    DepthCamera,
    MonocularCamera,
    // I'm not considering other type of cameras for now
};

pub const PixelFormat = enum(u8) { rgb8, bgr8, rgba8, mono8, yuyv, ba10 };
pub const DepthEncoding = enum(u8) { u16_mm, f32_m };
pub const DistortionModel = enum(u8) { none, plumb_bob, equidistant }; // radtan / fisheye
pub const CameraIntrinsics = struct {
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    distortion_model: DistortionModel,
    /// k1 k2 p1 p2 k3 for plumb_bob; k1..k4 for equidistant.
    distortion: [5]f64,
};
/// Sensor frame expressed in the body frame.
pub const Extrinsics = struct {
    translation: context.Vector3,
    rotation: context.Vector4,
};
pub const ImageFrame = struct {
    data: []const u8,
    width: u32,
    height: u32,
    /// Bytes per row; can be larger than width * bytes_per_pixel when rows are padded.
    stride: u32,
    format: PixelFormat,
    timestamp_ns: u64,
    sequence: u32,
};
pub const DepthFrame = struct {
    data: []const u8,
    width: u32,
    height: u32,
    stride: u32,
    encoding: DepthEncoding,
    /// Multiply the raw value by this to get meters (0.001 for u16_mm).
    depth_scale: f32,
    min_range_m: f32,
    max_range_m: f32,
    timestamp_ns: u64,
    sequence: u32,
};

pub const V4l2Data = struct {
    fd: c_int,
    /// Full side-by-side width; the left eye is the first `width / 2` pixels of each row.
    width: u32,
    height: u32,
    /// Bytes per row. Can exceed `width * 2` because the driver may pad rows for alignment.
    stride: u32,
    /// Driver buffers mapped into this process; reading them needs no copy out of the kernel.
    buffers: [4][]align(std.heap.page_size_min) u8,
    buffer_len: u32,
    /// Whether VIDIOC_STREAMON succeeded, so shutdown knows to call VIDIOC_STREAMOFF.
    streaming: bool,
    /// Buffer that `SensorContext.rgb` points into. The driver can't reuse it until it is queued again.
    held_index: ?u32,
};

/// Simulator ground truth carried with a sensor sample.
pub const GroundTruth = struct {
    active: bool = false,
    camera_pose: math.Pose = .{ .pos = @splat(0), .quat = .{ 0, 0, 0, 1 } },
    position_ok: context.AxisOk = @splat(false),
    attitude_ok: context.AxisOk = @splat(false),
    objects_len: u8 = 0,
    objects: [context.max_objects]context.Object = undefined,
};

pub const SensorSimulatedData = struct {
    // Fill with the data of the simulation
    // In my arquitecture I think that Simulation things
    // Should be more of a platform rather than a separated object
    // In the applications.
    timestamp_ns: u64 = 0,
    image_width: u32 = 0,
    image_height: u32 = 0,
    accel: context.Vector3 = @splat(0),
    gyro: context.Vector3 = @splat(0),
    imu_quat: context.Vector4 = .{ 0, 0, 0, 1 },
    pressure_depth: f64 = 0,
    pressure_depth_ok: bool = false,
    ground_truth: GroundTruth = .{},
    /// Last generated robot-sensor readings. Camera object slices point into `detections`.
    samples: []runtime.SensorSample = &.{},
    detections: []runtime.Detection = &.{},
};

pub const PlatformData = union(context.PlatformType) {
    Linux: V4l2Data,
    Simulation: SensorSimulatedData,
};

pub const SensorContext = struct {
    platform_data: PlatformData,
    imu_buffer: ImuBuffer = .{},
    /// Latest RGB view; on Linux this may alias a mapped V4L2 buffer (see V4l2Data.held_index).
    rgb: ImageFrame = .{
        .data = &.{},
        .width = 0,
        .height = 0,
        .stride = 0,
        .format = .yuyv,
        .timestamp_ns = 0,
        .sequence = 0,
    },
    /// Latest IMU sample. Simulation fills this each tick; Linux stays `imu_ok = false` until a driver exists.
    imu: ImuSample = .{
        .linear_acceleration = @splat(0),
        .angular_velocity = @splat(0),
        .orientation = null,
        .magnetic_field = null,
        .temperature_c = 0,
        .timestamp_ns = 0,
    },
    imu_ok: bool = false,
    /// Linux ZED MCU hidraw fd. `-1` when the HID IMU is closed.
    imu_hid_fd: c_int = -1,
    /// Linux ZED X Nano right eye. `null` on ZED 2i and simulation.
    right: ?V4l2Data = null,
    /// Latest right-eye view; on Nano this aliases a mapped V4L2 buffer.
    rgb_right: ImageFrame = .{
        .data = &.{},
        .width = 0,
        .height = 0,
        .stride = 0,
        .format = .ba10,
        .timestamp_ns = 0,
        .sequence = 0,
    },
    /// Linux ZED X SPSC IMU fd. `-1` when the SPSC device is closed.
    imu_spsc_fd: c_int = -1,
};
const max_sim_sensors = 64;
/// Only usable when built with `-Dzed-camera` or `-Dzed-x-nano`.
const zed = ZedV4l2Driver;
const zed_hid = if (simulator_enabled) struct {} else @import("zed_hid.zig");
const zed_spsc = if (simulator_enabled) struct {} else @import("zed_spsc.zig");
var linux_imu: if (simulator_enabled) void else ?zed_hid.Device = if (simulator_enabled) {} else null;
var linux_spsc: if (simulator_enabled) void else ?zed_spsc.Device = if (simulator_enabled) {} else null;
var nano_left_ready = false;
var nano_right_ready = false;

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
            if (@as(usize, rgb_width) * self.height * 3 > max_rgb_bytes) return error.ImageTooLarge;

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
                if (session.sensor_len > max_sim_sensors) return error.SceneCapacity;
                var samples: [max_sim_sensors]runtime.SensorSample = @splat(.{});
                var detections: [context.max_objects]runtime.Detection = undefined;
                var sim: SensorSimulatedData = .{
                    .samples = samples[0..session.sensor_len],
                    .detections = detections[0..],
                };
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
pub fn captureV4l2Frame(sensor: *SensorContext, v4l2: *V4l2Data) !void {
    const ready = if (nano_enabled) try acquireNanoPair(sensor, v4l2, true) else try acquireCameraFrame(sensor, v4l2, true);
    if (!ready) return error.V4l2Timeout;
}

fn acquireCameraFrame(sensor: *SensorContext, v4l2: *V4l2Data, comptime blocking: bool) !bool {
    if (!v4l2_enabled) return error.ZedCameraNotBuilt;
    if (v4l2.held_index) |index| {
        v4l2.held_index = null;
        try zed.enqueue(v4l2.fd, index);
    }

    const buf = if (blocking) try zed.dequeueLatest(v4l2.fd) else (try dequeueLatestNonblock(v4l2.fd)) orelse return false;
    errdefer zed.enqueue(v4l2.fd, buf.index) catch {};
    if (buf.index >= v4l2.buffer_len) return error.V4l2BadBufferIndex;
    if (buf.bytesused < @as(usize, v4l2.stride) * v4l2.height) return error.V4l2ShortFrame;

    v4l2.held_index = buf.index;
    sensor.rgb = .{
        .data = v4l2.buffers[buf.index][0..buf.bytesused],
        .width = v4l2.width,
        .height = v4l2.height,
        .stride = v4l2.stride,
        .format = if (nano_enabled) .ba10 else .yuyv,
        .timestamp_ns = zed.timestampNs(&buf),
        .sequence = buf.sequence,
    };
    return true;
}

fn acquireNanoPair(sensor: *SensorContext, left: *V4l2Data, comptime blocking: bool) !bool {
    if (!nano_enabled) return error.ZedNanoNotBuilt;
    const right = if (sensor.right) |*eye| eye else return error.CameraNotConfigured;
    if (!nano_left_ready) nano_left_ready = try acquireCameraFrame(sensor, left, blocking);
    if (!nano_right_ready) {
        nano_right_ready = try acquireRightFrame(sensor, right, blocking);
    }
    if (!nano_left_ready or !nano_right_ready) return false;
    nano_left_ready = false;
    nano_right_ready = false;
    return true;
}

fn acquireRightFrame(sensor: *SensorContext, v4l2: *V4l2Data, comptime blocking: bool) !bool {
    if (!nano_enabled) return error.ZedNanoNotBuilt;
    if (v4l2.held_index) |index| {
        v4l2.held_index = null;
        try zed.enqueue(v4l2.fd, index);
    }
    const buf = if (blocking) try zed.dequeueLatest(v4l2.fd) else (try dequeueLatestNonblock(v4l2.fd)) orelse return false;
    errdefer zed.enqueue(v4l2.fd, buf.index) catch {};
    if (buf.index >= v4l2.buffer_len) return error.V4l2BadBufferIndex;
    if (buf.bytesused < @as(usize, v4l2.stride) * v4l2.height) return error.V4l2ShortFrame;
    v4l2.held_index = buf.index;
    sensor.rgb_right = .{
        .data = v4l2.buffers[buf.index][0..buf.bytesused],
        .width = v4l2.width,
        .height = v4l2.height,
        .stride = v4l2.stride,
        .format = .ba10,
        .timestamp_ns = zed.timestampNs(&buf),
        .sequence = buf.sequence,
    };
    return true;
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

pub fn captureSimulation(sim: *SensorSimulatedData, world: *const SimSession) !void {
    if (comptime !simulator_enabled) return error.SimulatorNotBuilt;
    return captureSimulationEnabled(sim, world);
}


fn captureSimulationEnabled(sim: *SensorSimulatedData, world: *const SimSession) !void {
    if (comptime !simulator_enabled) return error.SimulatorNotBuilt;
    if (!world.live) return error.SimulationNotInitialized;
    if (sim.samples.len != world.sensor_len) return error.SensorScratchMissing;

    const samples = sim.samples;
    const detections = sim.detections;
    sim.timestamp_ns = 0;
    sim.image_width = 0;
    sim.image_height = 0;
    sim.accel = @splat(0);
    sim.gyro = @splat(0);
    sim.imu_quat = .{ 0, 0, 0, 1 };
    sim.pressure_depth = 0;
    sim.pressure_depth_ok = false;
    sim.ground_truth = .{};
    sim.samples = samples;
    sim.detections = detections;

    const obs = try sampleWorld(sim, world);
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

fn initSimulation(sim: *SensorSimulatedData, world: *const SimSession) !void {
    if (comptime !simulator_enabled) return error.SimulatorNotBuilt;
    if (!world.live) return error.SimulationNotInitialized;
    sim.samples = try world.allocator.alloc(runtime.SensorSample, world.sensor_len);
    errdefer world.allocator.free(sim.samples);
    sim.detections = try world.allocator.alloc(runtime.Detection, world.sensor_len * world.objects.len);
    @memset(sim.samples, .{});
}

fn deinitSimulation(sim: *SensorSimulatedData, allocator: std.mem.Allocator) void {
    if (comptime !simulator_enabled) return;
    if (sim.detections.len != 0) allocator.free(sim.detections);
    if (sim.samples.len != 0) allocator.free(sim.samples);
    sim.samples = &.{};
    sim.detections = &.{};
}

/// Samples every due robot sensor from `world`, then assembles the body-frame observation.
fn sampleWorld(sim: *SensorSimulatedData, world: *const SimSession) !runtime.Observation {
    if (comptime !simulator_enabled) return error.SimulatorNotBuilt;
    const bodies = world.states;
    const previous_linear = world.previous_linear;
    const previous_angular = world.previous_angular;
    const tick = world.tick;
    const dt = timestep(world);
    const robot_entity = world.objects[0].robot();
    const sensors = world.robot_catalog.column("sensors");
    const links = world.robot_catalog.column("link_head_references");
    var routing = runtime.Routing.initFill(null);
    for (0..world.sensor_len) |index| {
        const record = compile.childAt(compile.Sensor, sensors, links, robot_entity.sensor_children, index);
        const kind: runtime.SensorKind = @enumFromInt(@intFromEnum(record.kind));
        routing.set(kind, @fromBackingInt(@intCast(index)));
        const reading = &sim.samples[index];
        if (tick != 0 and tick % record.period_ticks != 0) continue;
        reading.* = .{ .tick = tick };
        if (record.enabled == 0) continue;

        const body_index = compile.sceneBodyIndex(links, record.scene_bodies);
        const body = bodies[body_index];
        const mount = SimulationWorld.poseCompose(SimulationWorld.bodyPose(body), .{ .pos = fromAbi3(record.pos), .quat = fromAbi4(record.quat) });
        reading.value = switch (record.kind) {
            .pose => .{ .pose = .{
                .pose = mount,
                .axes = .{ .position_axes = @intCast(record.position_axes), .attitude_axes = @intCast(record.attitude_axes) },
            } },
            .imu => blk: {
                const arm = mount.pos - fromAbi3(body.com);
                const alpha = (fromAbi3(body.angular_vel) - fromAbi3(previous_angular[body_index])) * @as(runtime.Vec3, @splat(1 / dt));
                const acceleration = (fromAbi3(body.linear_vel) - fromAbi3(previous_linear[body_index])) * @as(runtime.Vec3, @splat(1 / dt)) +
                    math.cross3f(alpha, arm) +
                    math.cross3f(fromAbi3(body.angular_vel), math.cross3f(fromAbi3(body.angular_vel), arm));
                break :blk .{ .imu = .{
                    .orientation = mount.quat,
                    .gyro = math.quaternionRotate(math.quaternionConjugate(mount.quat), fromAbi3(body.angular_vel)),
                    .accel = math.quaternionRotate(math.quaternionConjugate(mount.quat), acceleration - world.gravity),
                } };
            },
            .pressure => .{ .pressure = mount.pos[2] },
            .camera => .{ .camera = .{
                .pose = mount,
                .objects = cameraSample(world, record, cameraFrom(record), bodies, sim.detections, mount),
            } },
        };
    }

    var out: runtime.Observation = .{};
    const tracking_index = if (routing.get(.pose)) |ref| @backingInt(ref) else null;
    const tracking = if (tracking_index) |index| sim.samples[index].value else null;
    if (tracking) |value| {
        const tracking_sensor = compile.childAt(compile.Sensor, sensors, links, robot_entity.sensor_children, tracking_index.?);
        const mount: runtime.Pose = .{ .pos = fromAbi3(tracking_sensor.pos), .quat = fromAbi4(tracking_sensor.quat) };
        out.body.quat = math.quaternionMul(value.pose.pose.quat, math.quaternionConjugate(mount.quat));
        out.attitude_axes = value.pose.axes.attitude_axes;
    }
    if (routing.get(.imu)) |ref| if (sim.samples[@backingInt(ref)].value) |value| {
        const s = compile.childAt(compile.Sensor, sensors, links, robot_entity.sensor_children, @intCast(@backingInt(ref)));
        const mount: runtime.Pose = .{ .pos = fromAbi3(s.pos), .quat = fromAbi4(s.quat) };
        out.imu = math.quaternionMul(value.imu.orientation, math.quaternionConjugate(mount.quat));
        out.gyro = math.quaternionRotate(mount.quat, value.imu.gyro);
        out.accel = math.quaternionRotate(mount.quat, value.imu.accel);
        if (out.attitude_axes != 7) {
            out.body.quat = out.imu;
            out.attitude_axes = 7;
        }
    };
    if (tracking) |value| {
        const s = compile.childAt(compile.Sensor, sensors, links, robot_entity.sensor_children, tracking_index.?);
        const mount: runtime.Pose = .{ .pos = fromAbi3(s.pos), .quat = fromAbi4(s.quat) };
        if (out.attitude_axes == 7 or math.length3f(mount.pos) == 0) {
            out.body.pos = value.pose.pose.pos - math.quaternionRotate(out.body.quat, mount.pos);
            out.position_axes = value.pose.axes.position_axes;
        }
    }
    if (routing.get(.pressure)) |ref| if (sim.samples[@backingInt(ref)].value) |value| {
        const s = compile.childAt(compile.Sensor, sensors, links, robot_entity.sensor_children, @intCast(@backingInt(ref)));
        const mount: runtime.Pose = .{ .pos = fromAbi3(s.pos), .quat = fromAbi4(s.quat) };
        out.depth = value.pressure;
        out.depth_ok = true;
        if (out.position_axes & 4 == 0 and (out.attitude_axes == 7 or math.length3f(mount.pos) == 0)) {
            out.body.pos[2] = @floatCast(out.depth - math.quaternionRotate(out.body.quat, mount.pos)[2]);
            out.position_axes |= 4;
        }
    };
    if (routing.get(.camera)) |ref| {
        const index = @backingInt(ref);
        const record = compile.childAt(compile.Sensor, sensors, links, robot_entity.sensor_children, index);
        const camera = cameraFrom(record);
        out.image_width = camera.width;
        out.image_height = camera.height;
        if (sim.samples[index].value) |value| {
            out.camera = value.camera.pose;
            out.objects = value.camera.objects;
        }
    }
    return out;
}

fn cameraFrom(record: *const compile.Sensor) runtime.Camera {
    return .{
        .width = record.width,
        .height = record.height,
        .horizontal_fov = record.horizontal_fov,
        .near_range = record.near_range,
        .far_range = record.far_range,
    };
}

fn project(camera: runtime.Camera, corners: [8]runtime.Vec3, out: *runtime.Detection) bool {
    @setFloatMode(.strict);
    var x0: f64 = std.math.inf(f64);
    var y0: f64 = std.math.inf(f64);
    var x1: f64 = -std.math.inf(f64);
    var y1: f64 = -std.math.inf(f64);
    const focal = @as(f64, @floatFromInt(camera.width)) * 0.5 / @tan(camera.horizontal_fov * std.math.pi / 360);
    const extendPixel = struct {
        fn apply(px0: *f64, py0: *f64, px1: *f64, py1: *f64, cam: runtime.Camera, f: f64, p: runtime.Vec3) void {
            const x = @as(f64, @floatFromInt(cam.width)) * 0.5 + f * p[0] / p[2];
            const y = @as(f64, @floatFromInt(cam.height)) * 0.5 + f * p[1] / p[2];
            px0.* = @min(px0.*, x);
            px1.* = @max(px1.*, x);
            py0.* = @min(py0.*, y);
            py1.* = @max(py1.*, y);
        }
    }.apply;
    var a: u32 = 0;
    while (a < 8) : (a += 1) {
        var axis: u32 = 0;
        while (axis < 3) : (axis += 1) {
            const b = a ^ (@as(u32, 1) << @intCast(axis));
            if (a > b) continue;
            const p = corners[a];
            const delta = corners[b] - p;
            var first: f64 = 0;
            var last: f64 = 1;
            if (@abs(delta[2]) < 1e-15) {
                if (p[2] < camera.near_range or p[2] > camera.far_range) continue;
            } else {
                var near = (camera.near_range - p[2]) / delta[2];
                var far = (camera.far_range - p[2]) / delta[2];
                if (near > far) std.mem.swap(f64, &near, &far);
                first = @max(first, near);
                last = @min(last, far);
                if (first > last) continue;
            }
            extendPixel(&x0, &y0, &x1, &y1, camera, focal, p + delta * @as(runtime.Vec3, @splat(first)));
            extendPixel(&x0, &y0, &x1, &y1, camera, focal, p + delta * @as(runtime.Vec3, @splat(last)));
        }
    }
    if (!std.math.isFinite(x0) or x1 < 0 or y1 < 0 or x0 >= @as(f64, @floatFromInt(camera.width)) or y0 >= @as(f64, @floatFromInt(camera.height))) return false;
    const width: f64 = @floatFromInt(camera.width - 1);
    const height: f64 = @floatFromInt(camera.height - 1);
    out.x0 = @intFromFloat(@floor(std.math.clamp(x0, 0, width)));
    out.y0 = @intFromFloat(@floor(std.math.clamp(y0, 0, height)));
    out.x1 = @intFromFloat(@ceil(std.math.clamp(x1, 0, width)));
    out.y1 = @intFromFloat(@ceil(std.math.clamp(y1, 0, height)));
    return true;
}

fn cameraSample(
    scene: *const SimSession,
    sensor: *const compile.Sensor,
    camera: runtime.Camera,
    bodies: []const runtime.BodyState,
    objects: []runtime.Detection,
    mount: runtime.Pose,
) []const runtime.Detection {
    if (comptime !simulator_enabled) return &.{};
    @setFloatMode(.strict);
    var count: usize = 0;
    const inverse = math.quaternionConjugate(mount.quat);
    const sensor_body = compile.sceneBodyIndex(scene.robot_catalog.column("link_head_references"), sensor.scene_bodies);
    for (scene.objects, bodies, 0..) |slot, body, index| {
        const e = slot.body();
        if (e.tracked == 0 or index == sensor_body) continue;
        const lo = scene.local_bounds[index].lo;
        const hi = scene.local_bounds[index].hi;
        var observation: runtime.Detection = .{
            .id = e.id,
            .cls = e.cls,
            .pose = blk2: {
                const pose = SimulationWorld.bodyPose(body);
                break :blk2 .{ .pos = posePoint(pose, (lo + hi) * @as(runtime.Vec3, @splat(0.5))), .quat = pose.quat };
            },
            .size = hi - lo,
        };
        var corners: [8]runtime.Vec3 = undefined;
        var k: u32 = 0;
        while (k < 8) : (k += 1) {
            corners[k] = math.quaternionRotate(inverse, posePoint(SimulationWorld.bodyPose(body), .{
                if (k & 1 != 0) hi[0] else lo[0],
                if (k & 2 != 0) hi[1] else lo[1],
                if (k & 4 != 0) hi[2] else lo[2],
            }) - mount.pos);
        }
        if (project(camera, corners, &observation)) {
            if (count == objects.len) break;
            objects[count] = observation;
            count += 1;
        }
    }
    return objects[0..count];
}

fn timestep(world: *const SimSession) f64 {
    if (comptime !simulator_enabled) return 0;
    return @as(f64, @floatFromInt(world.dt_numerator)) / @as(f64, @floatFromInt(world.dt_denominator));
}

fn fromAbi3(v: compile.Vec3f) runtime.Vec3 {
    return .{ @floatCast(v[0]), @floatCast(v[1]), @floatCast(v[2]) };
}

fn fromAbi4(v: compile.Quatf) runtime.Quat {
    return .{ @floatCast(v[0]), @floatCast(v[1]), @floatCast(v[2]), @floatCast(v[3]) };
}

fn posePoint(pose: runtime.Pose, point: runtime.Vec3) runtime.Vec3 {
    return pose.pos + math.quaternionRotate(pose.quat, point);
}

fn v4l2FromDevice(device: zed.ZedV4l2) V4l2Data {
    var v4l2: V4l2Data = .{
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

fn openV4l2(sensor: *SensorContext, device_path: []const u8) !void {
    if (!zed_enabled) return error.ZedCameraNotBuilt;
    sensor.platform_data = .{ .Linux = v4l2FromDevice(try zed.ZedV4l2.open(device_path)) };
}

fn cardLooksLikeZedx(card: [32]u8) bool {
    const name = std.mem.sliceTo(&card, 0);
    return std.ascii.indexOfIgnoreCase(name, "zedx") != null;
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

fn openNano(sensor: *SensorContext) !void {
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
    nano_left_ready = false;
    nano_right_ready = false;
}

pub fn init(state: *State) !void {
    switch (context.Configuration.platform) {
        .Linux => {
            if (comptime simulator_enabled) unreachable;
            if (comptime nano_enabled) {
                try openNano(&state.sensor);
                linux_spsc = try zed_spsc.Device.open();
                state.sensor.imu_spsc_fd = linux_spsc.?.fd;
            } else {
                try openV4l2(&state.sensor, context.Configuration.camera_device);
                errdefer zed.close(
                    state.sensor.platform_data.Linux.fd,
                    state.sensor.platform_data.Linux.buffers[0..state.sensor.platform_data.Linux.buffer_len],
                    state.sensor.platform_data.Linux.streaming,
                );
                if (!zed_enabled) return error.ZedCameraNotBuilt;
                linux_imu = try zed_hid.Device.open();
                state.sensor.imu_hid_fd = linux_imu.?.fd;
            }
        },
        .Simulation => {
            state.sensor.platform_data = .{ .Simulation = .{} };
            const sim = &state.sensor.platform_data.Simulation;
            try initSimulation(sim, &state.simulator);
            try captureSimulation(sim, &state.simulator);
            try publishSimulationImu(&state.sensor);
        },
    }
}

pub fn deinit(state: *State) void {
    switch (state.sensor.platform_data) {
        .Linux => |*v4l2| {
            if (comptime !simulator_enabled) {
                if (linux_imu) |*imu| {
                    imu.close();
                    linux_imu = null;
                }
                if (linux_spsc) |*imu| {
                    imu.close();
                    linux_spsc = null;
                }
            }
            state.sensor.imu_hid_fd = -1;
            state.sensor.imu_spsc_fd = -1;
            if (state.sensor.right) |*right| {
                if (v4l2_enabled) zed.close(right.fd, right.buffers[0..right.buffer_len], right.streaming);
                state.sensor.right = null;
            }
            if (v4l2_enabled) zed.close(v4l2.fd, v4l2.buffers[0..v4l2.buffer_len], v4l2.streaming);
        },
        .Simulation => |*sim| if (simulator_enabled) deinitSimulation(sim, state.simulator.allocator),
    }
}

fn publishSimulationImu(sensor: *SensorContext) !void {
    const simulation_data = sensor.platform_data.Simulation;
    try sensor.imu_buffer.append(.{
        .linear_acceleration = simulation_data.accel,
        .angular_velocity = simulation_data.gyro,
        .orientation = simulation_data.imu_quat,
        .magnetic_field = null,
        .temperature_c = 0,
        .timestamp_ns = simulation_data.timestamp_ns,
    });
    sensor.imu_ok = true;
}

pub fn acquireCamera(state: *State) !bool {
    return switch (state.sensor.platform_data) {
        .Linux => |*v4l2| if (nano_enabled) acquireNanoPair(&state.sensor, v4l2, false) else acquireCameraFrame(&state.sensor, v4l2, false),
        .Simulation => false,
    };
}

pub fn acquireCameraEye(state: *State, right_eye: bool) !void {
    if (!nano_enabled) return;
    switch (state.sensor.platform_data) {
        .Linux => |*v4l2| {
            if (right_eye) {
                const right = if (state.sensor.right) |*eye| eye else return error.CameraNotConfigured;
                if (!nano_right_ready) nano_right_ready = try acquireRightFrame(&state.sensor, right, false);
            } else if (!nano_left_ready) {
                nano_left_ready = try acquireCameraFrame(&state.sensor, v4l2, false);
            }
        },
        .Simulation => {},
    }
}

pub fn nanoPairReady() bool {
    return nano_enabled and nano_left_ready and nano_right_ready;
}

pub fn finishNanoPair() void {
    nano_left_ready = false;
    nano_right_ready = false;
}

pub fn acquireImu(state: *State) !void {
    if (comptime simulator_enabled) return else {
        if (comptime nano_enabled) {
            const imu = if (linux_spsc) |*device| device else return error.ImuNotConfigured;
            const sample = imu.readImu() catch |err| switch (err) {
                error.WouldBlock => return,
                else => return err,
            } orelse return;
            try state.sensor.imu_buffer.append(sample);
            return;
        }
        const imu = if (linux_imu) |*device| device else return error.ImuNotConfigured;
        const sample = imu.readImu() catch |err| switch (err) {
            error.WouldBlock, error.HidShortReport, error.HidUnexpectedReport => return,
            else => return err,
        } orelse return;
        try state.sensor.imu_buffer.append(sample);
    }
}

pub fn consumeImu(state: *State) void {
    const sensor = &state.sensor;
    const samples = sensor.imu_buffer.measurements();

    sensor.imu_ok = samples.len != 0;

    if (!sensor.imu_ok) return;

    sensor.imu = samples[samples.len - 1];
}

pub fn cameraFd(state: *const State) !std.posix.fd_t {
    return switch (state.sensor.platform_data) {
        .Linux => |v4l2| v4l2.fd,
        .Simulation => error.CameraNotConfigured,
    };
}

pub fn cameraRightFd(state: *const State) ?std.posix.fd_t {
    const right = state.sensor.right orelse return null;
    if (right.fd < 0) return null;
    return right.fd;
}

pub fn imuFd(state: *const State) ?std.posix.fd_t {
    if (state.sensor.imu_spsc_fd >= 0) return state.sensor.imu_spsc_fd;
    if (state.sensor.imu_hid_fd < 0) return null;
    return state.sensor.imu_hid_fd;
}

pub fn ReceiveSensor(state: *State) !void {
    switch (state.sensor.platform_data) {
        .Linux => |*v4l2| {
            try captureV4l2Frame(&state.sensor, v4l2);
            state.sensor.imu_ok = false;
        },
        .Simulation => |*sim| {
            state.sensor.imu_buffer.reset();
            try captureSimulationEnabled(sim, &state.simulator);
            try publishSimulationImu(&state.sensor);
        },
    }
}