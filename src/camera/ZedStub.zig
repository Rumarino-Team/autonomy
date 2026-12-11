//! Stand-in when the binary is built without `-Dzed-camera`.
const std = @import("std");
const Sample = @import("Sample.zig");

pub const buffer_count = 0;
pub const MappedBuffer = []align(std.heap.page_size_min) u8;

pub const Buffer = struct {
    index: u32 = 0,
    bytesused: u32 = 0,
    sequence: u32 = 0,
};

pub const ZedV4l2 = struct {
    fd: c_int = -1,
    width: u32 = 0,
    height: u32 = 0,
    stride: u32 = 0,
    buffers: [buffer_count]MappedBuffer = .{},
    buffers_len: u32 = 0,
    streaming: bool = false,

    pub fn open(_: []const u8) !ZedV4l2 {
        return error.ZedCameraNotBuilt;
    }

    pub fn deinit(_: *ZedV4l2) void {}

    pub fn capture(_: *ZedV4l2, _: *Sample.Sample) !void {
        return error.ZedCameraNotBuilt;
    }
};

pub fn close(_: c_int, _: anytype, _: bool) void {}

pub fn dequeueLatest(_: c_int) !Buffer {
    return error.ZedCameraNotBuilt;
}

pub fn enqueue(_: c_int, _: u32) !void {
    return error.ZedCameraNotBuilt;
}

pub fn timestampNs(_: *const Buffer) u64 {
    return 0;
}
