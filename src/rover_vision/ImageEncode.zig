//! JPEG/PNG helpers via stb_image_write.
const std = @import("std");

const c = struct {
    pub extern fn rover_write_jpeg(bgr: [*]const u8, width: c_int, height: c_int, quality: c_int, out: *?[*]u8, len: *c_int) c_int;
    pub extern fn rover_write_png(bgr: [*]const u8, width: c_int, height: c_int, out: *?[*]u8, len: *c_int) c_int;
    pub extern fn rover_free_buffer(buf: ?[*]u8) void;
};

pub fn encodeJpeg(bgr: []const u8, width: usize, height: usize, quality: i32) ![]u8 {
    var out: ?[*]u8 = null;
    var len: c_int = 0;
    if (c.rover_write_jpeg(bgr.ptr, @intCast(width), @intCast(height), quality, &out, &len) == 0 or out == null or len <= 0) {
        return error.EncodeFailed;
    }
    const slice = out.?[0..@intCast(len)];
    const copy = try std.heap.page_allocator.dupe(u8, slice);
    c.rover_free_buffer(out);
    return copy;
}

pub fn encodePng(bgr: []const u8, width: usize, height: usize) ![]u8 {
    var out: ?[*]u8 = null;
    var len: c_int = 0;
    if (c.rover_write_png(bgr.ptr, @intCast(width), @intCast(height), &out, &len) == 0 or out == null or len <= 0) {
        return error.EncodeFailed;
    }
    const slice = out.?[0..@intCast(len)];
    const copy = try std.heap.page_allocator.dupe(u8, slice);
    c.rover_free_buffer(out);
    return copy;
}

pub fn resizeAreaBgr(src: []const u8, sw: usize, sh: usize, dw: usize, dh: usize, dst: []u8) void {
    std.debug.assert(src.len == sw * sh * 3);
    std.debug.assert(dst.len == dw * dh * 3);
    var y: usize = 0;
    while (y < dh) : (y += 1) {
        const sy = y * sh / dh;
        var x: usize = 0;
        while (x < dw) : (x += 1) {
            const sx = x * sw / dw;
            const si = (sy * sw + sx) * 3;
            const di = (y * dw + x) * 3;
            dst[di] = src[si];
            dst[di + 1] = src[si + 1];
            dst[di + 2] = src[si + 2];
        }
    }
}