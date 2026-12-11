//! ZED RIGHT_HANDED_Z_UP_X_FWD to autonomy (+X right, +Y fwd, +Z down).
const math = @import("../math.zig");

pub fn zedWorldToAutonomy(zx: f32, zy: f32, zz: f32) math.Vector3f {
    return .{ -@as(f64, zy), @as(f64, zx), -@as(f64, zz) };
}

pub fn imuQuatToAutonomy(q: math.Quaternionf) math.Quaternionf {
    const ox: f32 = @floatCast(q[0]);
    const oy: f32 = @floatCast(q[1]);
    const oz: f32 = @floatCast(q[2]);
    const ow: f32 = @floatCast(q[3]);
    const m = quatToMat3(ox, oy, oz, ow);
    const conv = [3][3]f32{
        .{ 0, -1, 0 },
        .{ 1, 0, 0 },
        .{ 0, 0, -1 },
    };
    var out: [3][3]f32 = undefined;
    matMul(&conv, &m, &out);
    return mat3ToQuat(&out);
}

fn quatToMat3(ox: f32, oy: f32, oz: f32, ow: f32) [3][3]f32 {
    const xx = ox * ox;
    const yy = oy * oy;
    const zz = oz * oz;
    const xy = ox * oy;
    const xz = ox * oz;
    const yz = oy * oz;
    const wx = ow * ox;
    const wy = ow * oy;
    const wz = ow * oz;
    return .{
        .{ 1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy) },
        .{ 2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx) },
        .{ 2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy) },
    };
}

fn matMul(a: *const [3][3]f32, b: *const [3][3]f32, out: *[3][3]f32) void {
    for (0..3) |row| {
        for (0..3) |col| {
            out[row][col] = a[row][0] * b[0][col] + a[row][1] * b[1][col] + a[row][2] * b[2][col];
        }
    }
}

fn mat3ToQuat(m: *const [3][3]f32) math.Quaternionf {
    var t = m[0][0] + m[1][1] + m[2][2];
    if (t > 0) {
        t = @sqrt(t + 1);
        const s = 0.5 / t;
        return .{ @floatCast((m[2][1] - m[1][2]) * s), @floatCast((m[0][2] - m[2][0]) * s), @floatCast((m[1][0] - m[0][1]) * s), @floatCast(0.5 * t) };
    }
    if (m[0][0] > m[1][1] and m[0][0] > m[2][2]) {
        t = @sqrt(1 + m[0][0] - m[1][1] - m[2][2]);
        const s = 0.5 / t;
        return .{ @floatCast(0.5 * t), @floatCast((m[0][1] + m[1][0]) * s), @floatCast((m[0][2] + m[2][0]) * s), @floatCast((m[2][1] - m[1][2]) * s) };
    }
    if (m[1][1] > m[2][2]) {
        t = @sqrt(1 + m[1][1] - m[0][0] - m[2][2]);
        const s = 0.5 / t;
        return .{ @floatCast((m[0][1] + m[1][0]) * s), @floatCast(0.5 * t), @floatCast((m[1][2] + m[2][1]) * s), @floatCast((m[0][2] - m[2][0]) * s) };
    }
    t = @sqrt(1 + m[2][2] - m[0][0] - m[1][1]);
    const s = 0.5 / t;
    return .{ @floatCast((m[0][2] + m[2][0]) * s), @floatCast((m[1][2] + m[2][1]) * s), @floatCast(0.5 * t), @floatCast((m[1][0] - m[0][1]) * s) };
}