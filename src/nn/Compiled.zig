//! Bindings to tinygrad-exported C networks in `vendor/nn/`.
const std = @import("std");
const ObjectMap = @import("../vision/ObjectMap.zig");
const nn_enabled = @import("build_options").nn;

extern fn autonomy_nn_yolo_ready() c_int;
extern fn autonomy_nn_stereo_ready() c_int;
extern fn autonomy_nn_yolo_net(input0: [*]f32, output0: [*]f32) void;
extern fn autonomy_nn_yolo_pack_rgb(
    rgb: [*]const u8,
    rgb_len: usize,
    width: u32,
    height: u32,
    nchw: [*]f32,
    nchw_floats: usize,
) usize;
extern fn autonomy_nn_stereo_net(left: [*]f32, right: [*]f32, disparity: [*]f32) void;
extern fn autonomy_nn_stereo_pack_rgb(
    rgb: [*]const u8,
    rgb_len: usize,
    width: u32,
    height: u32,
    nchw: [*]f32,
    nchw_floats: usize,
) usize;

pub const yolo_available: bool = nn_enabled;
pub const stereo_available: bool = nn_enabled;

const yolo_in_floats: usize = 1 * 3 * 640 * 640;
const yolo_out_floats: usize = 1 * 84 * 8400;

/// LightStereo-S SceneFlow export shape (NCHW).
pub const stereo_width: u32 = 1248;
pub const stereo_height: u32 = 384;
const stereo_in_floats: usize = 1 * 3 * @as(usize, stereo_height) * @as(usize, stereo_width);
const stereo_out_floats: usize = @as(usize, stereo_height) * @as(usize, stereo_width);

pub fn runYolo(
    left_rgb: []const u8,
    image_width: u32,
    image_height: u32,
    _: f32,
    _: f32,
    _: *[32]ObjectMap.Detection,
) usize {
    if (!nn_enabled or left_rgb.len == 0) return 0;
    if (autonomy_nn_yolo_ready() == 0) return 0;

    var nchw: [yolo_in_floats]f32 = undefined;
    var output: [yolo_out_floats]f32 = undefined;
    const nbytes = autonomy_nn_yolo_pack_rgb(
        left_rgb.ptr,
        left_rgb.len,
        image_width,
        image_height,
        &nchw,
        nchw.len,
    );
    if (nbytes == 0) return 0;
    autonomy_nn_yolo_net(&nchw, &output);
    return 0;
}

pub fn runStereo(
    left: []const u8,
    right: []const u8,
    width: u32,
    height: u32,
    disparity: []f32,
) bool {
    if (!nn_enabled or left.len == 0 or right.len == 0) return false;
    if (autonomy_nn_stereo_ready() == 0) return false;
    if (width != stereo_width or height != stereo_height) return false;
    if (disparity.len < stereo_out_floats) return false;

    const nchw = std.heap.page_allocator.alloc(f32, stereo_in_floats) catch return false;
    defer std.heap.page_allocator.free(nchw);
    const right_nchw = std.heap.page_allocator.alloc(f32, stereo_in_floats) catch return false;
    defer std.heap.page_allocator.free(right_nchw);

    if (autonomy_nn_stereo_pack_rgb(left.ptr, left.len, width, height, nchw.ptr, nchw.len) == 0) return false;
    if (autonomy_nn_stereo_pack_rgb(right.ptr, right.len, width, height, right_nchw.ptr, right_nchw.len) == 0) return false;

    autonomy_nn_stereo_net(nchw.ptr, right_nchw.ptr, disparity.ptr);
    return true;
}