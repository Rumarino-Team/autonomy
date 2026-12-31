//! Linux camera and IMU context. Shared sample layouts live in `src/sensors.zig`.
const std = @import("std");
const shared = @import("../sensors.zig");

pub const ImuSample = shared.ImuSample;
pub const ImuBuffer = shared.ImuBuffer;
pub const ImageFrame = shared.ImageFrame;
pub const PixelFormat = shared.PixelFormat;
pub const Sample = shared.Sample;
pub const max_rgb_bytes = shared.max_rgb_bytes;
pub const consumeImu = shared.consumeImu;

pub const CapturedFrame = struct {
    index: u32,
    image: ImageFrame,
};

pub const V4l2Data = struct {
    fd: c_int = -1,
    /// Full side-by-side width; the left eye is the first `width / 2` pixels of each row.
    width: u32 = 0,
    height: u32 = 0,
    /// Bytes per row. Can exceed `width * 2` because the driver may pad rows for alignment.
    stride: u32 = 0,
    /// Driver buffers mapped into this process; reading them needs no copy out of the kernel.
    buffers: [4][]align(std.heap.page_size_min) u8 = undefined,
    buffer_len: u32 = 0,
    /// Whether VIDIOC_STREAMON succeeded, so shutdown knows to call VIDIOC_STREAMOFF.
    streaming: bool = false,
    /// Buffer that `LinuxSensorContext.rgb` points into. The driver can't reuse it until it is queued again.
    held_index: ?u32 = null,
    pending: ?CapturedFrame = null,
};

pub const LinuxSensorContext = struct {
    v4l2: V4l2Data = .{},
    imu_buffer: ImuBuffer = .{},
    /// Latest RGB view; this may alias a mapped V4L2 buffer (see V4l2Data.held_index).
    rgb: ImageFrame = shared.empty_image,
    imu: ImuSample = shared.empty_imu,
    imu_ok: bool = false,
    /// Linux ZED MCU hidraw fd. `-1` when the HID IMU is closed.
    imu_hid_fd: c_int = -1,
    /// Linux ZED X Nano right eye. `null` on ZED 2i.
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
