//AI-GENERATED CODE
// ALGORITHM NEEDS REVISION 
const std = @import("std");
const math = @import("../../math.zig");
const sensors = @import("../../sensors.zig");

pub const Vector2f = math.Vector2f;
pub const Vector3f = math.Vector3f;
pub const Quaternionf = math.Quaternionf;

pub const work_width_max: u32 = 640;
pub const work_height_max: u32 = 360;
pub const max_features: usize = 256;
pub const max_matches: usize = 256;
pub const desc_bytes: usize = 32;
pub const ekf_n: usize = 15;

pub const gravity_sim: Vector3f = .{ 0, 0, 9.81 };
pub const gravity_hardware: Vector3f = .{ 0, 0, -9.81 };
pub const gravity_mag: f64 = 9.81;

pub const AccelConvention = enum { simulation, hardware };

pub const Keypoint = struct {
    x: f32 = 0,
    y: f32 = 0,
    score: f32 = 0,
    angle: f32 = 0,
};

pub const Descriptor = [desc_bytes]u8;

pub const Match = struct {
    prev: u16,
    curr: u16,
};

pub const GrayImage = struct {
    pixels: []const u8,
    width: u32,
    height: u32,
};

pub const RelativePose = struct {
    rotation: Quaternionf,
    translation: Vector3f,
    inliers: u32,
};

pub const Estimate = struct {
    position: Vector3f,
    attitude: Quaternionf,
    velocity: Vector3f,
    angular_velocity: Vector3f,
    acceleration: Vector3f,
    dt: f64,
    position_ok: bool,
    attitude_ok: bool,
    width: u32,
    height: u32,
};

pub const VioState = struct {
    initialized: bool = false,
    has_prev: bool = false,
    convention: AccelConvention = .simulation,
    width: u32 = 0,
    height: u32 = 0,
    fx: f64 = 0,
    fy: f64 = 0,
    cx: f64 = 0,
    cy: f64 = 0,

    curr_gray: [work_width_max * work_height_max]u8 = @splat(0),
    prev_gray: [work_width_max * work_height_max]u8 = @splat(0),

    curr_kps: [max_features]Keypoint = @splat(.{}),
    prev_kps: [max_features]Keypoint = @splat(.{}),
    curr_desc: [max_features]Descriptor = @splat(@splat(0)),
    prev_desc: [max_features]Descriptor = @splat(@splat(0)),
    curr_count: u32 = 0,
    prev_count: u32 = 0,

    p: Vector3f = @splat(0),
    v: Vector3f = @splat(0),
    q: Quaternionf = .{ 0, 0, 0, 1 },
    ba: Vector3f = @splat(0),
    bg: Vector3f = @splat(0),
    P: [ekf_n][ekf_n]f64 = identityP(),

    p_frame: Vector3f = @splat(0),
    q_frame: Quaternionf = .{ 0, 0, 0, 1 },
    last_timestamp_ns: u64 = 0,
    last_image_ns: u64 = 0,

    gyro_sum: Vector3f = @splat(0),
    gyro_samples: u32 = 0,
};

fn identityP() [ekf_n][ekf_n]f64 {
    var P: [ekf_n][ekf_n]f64 = @splat(@splat(0));
    for (0..ekf_n) |i| P[i][i] = 1e-3;
    P[9][9] = 1e-2;
    P[10][10] = 1e-2;
    P[11][11] = 1e-2;
    P[12][12] = 1e-4;
    P[13][13] = 1e-4;
    P[14][14] = 1e-4;
    return P;
}

pub fn reset(vio: *VioState) void {
    vio.* = .{};
}

pub fn defaultIntrinsics(width: u32, height: u32) sensors.CameraIntrinsics {
    const w: f64 = @floatFromInt(width);
    const hfov_deg: f64 = 110.0;
    const fx = w * 0.5 / @tan(hfov_deg * std.math.pi / 360.0);
    return .{
        .fx = fx,
        .fy = fx,
        .cx = w * 0.5,
        .cy = @as(f64, @floatFromInt(height)) * 0.5,
        .distortion_model = .none,
        .distortion = @splat(0),
    };
}

/// Camera +Z (optical) maps to body +Y (`camera_forward`). Camera +X stays body +X, camera +Y maps to body -Z.
pub fn cameraToBodyRotation() Quaternionf {
    const half = std.math.pi / 4.0;
    return .{ -@sin(half), 0, 0, @cos(half) };
}

pub fn gravityFor(convention: AccelConvention) Vector3f {
    return switch (convention) {
        .simulation => gravity_sim,
        .hardware => gravity_hardware,
    };
}

/// Convert a raw accelerometer sample into world-frame kinematic acceleration.
pub fn kinematicAccel(q: Quaternionf, accel: Vector3f, bias: Vector3f, convention: AccelConvention) Vector3f {
    return math.quaternionRotate(q, accel - bias) + gravityFor(convention);
}

pub fn quatFromRotationVector(w: Vector3f) Quaternionf {
    const angle = math.length3f(w);
    if (angle < 1e-12) {
        const q: Quaternionf = .{ 0.5 * w[0], 0.5 * w[1], 0.5 * w[2], 1 };
        return math.normalize4f(q);
    }
    const half = 0.5 * angle;
    const s = @sin(half) / angle;
    return .{ w[0] * s, w[1] * s, w[2] * s, @cos(half) };
}

pub fn propagateImu(vio: *VioState, imu: sensors.ImuSample, dt: f64) void {
    if (!(dt > 0) or !std.math.isFinite(dt)) return;
    const gyro = imu.angular_velocity - vio.bg;
    const accel = imu.linear_acceleration;
    const dt32: f32 = @floatCast(dt);
    vio.q = math.normalize4f(math.quaternionMul(vio.q, quatFromRotationVector(gyro * @as(Vector3f, @splat(dt32)))));
    const a_world = kinematicAccel(vio.q, accel, vio.ba, vio.convention);
    vio.p += vio.v * @as(Vector3f, @splat(dt32)) + a_world * @as(Vector3f, @splat(0.5 * dt32 * dt32));
    vio.v += a_world * @as(Vector3f, @splat(dt32));
    propagateCovariance(vio, accel - vio.ba, dt);
}

fn propagateCovariance(vio: *VioState, accel_unbiased: Vector3f, dt: f64) void {
    var F: [ekf_n][ekf_n]f64 = @splat(@splat(0));
    for (0..ekf_n) |i| F[i][i] = 1;
    for (0..3) |i| F[i][3 + i] = dt;

    const R = rotationMatrix(vio.q);
    const acc_skew = skew(accel_unbiased);
    const R_acc = mat3Mul(R, acc_skew);
    for (0..3) |r| {
        for (0..3) |c| {
            F[3 + r][6 + c] = -R_acc[r][c] * dt;
            F[3 + r][9 + c] = -R[r][c] * dt;
            F[6 + r][12 + c] = -dt * @as(f64, if (r == c) 1 else 0);
        }
    }

    var FP: [ekf_n][ekf_n]f64 = undefined;
    matMulN(&FP, &F, &vio.P);
    var Ft: [ekf_n][ekf_n]f64 = undefined;
    transposeN(&Ft, &F);
    matMulN(&vio.P, &FP, &Ft);

    const accel_n = 0.08;
    const gyro_n = 0.01;
    const accel_rw = 0.001;
    const gyro_rw = 0.0001;
    const q_a = accel_n * accel_n * dt;
    const q_g = gyro_n * gyro_n * dt;
    const q_ba = accel_rw * accel_rw * dt;
    const q_bg = gyro_rw * gyro_rw * dt;
    for (0..3) |i| {
        vio.P[3 + i][3 + i] += q_a;
        vio.P[6 + i][6 + i] += q_g;
        vio.P[9 + i][9 + i] += q_ba;
        vio.P[12 + i][12 + i] += q_bg;
    }
}

pub fn extractLeftGray(image: sensors.ImageFrame, out: []u8, out_w: *u32, out_h: *u32) bool {
    if (image.data.len == 0 or image.width == 0 or image.height == 0) return false;
    const src_w = if (image.format == .yuyv) image.width / 2 else image.width;
    if (src_w == 0) return false;
    var dst_w = src_w;
    var dst_h = image.height;
    if (dst_w > work_width_max or dst_h > work_height_max) {
        const sx = @as(f64, @floatFromInt(work_width_max)) / @as(f64, @floatFromInt(dst_w));
        const sy = @as(f64, @floatFromInt(work_height_max)) / @as(f64, @floatFromInt(dst_h));
        const s = @min(sx, sy);
        dst_w = @max(1, @as(u32, @intFromFloat(@as(f64, @floatFromInt(dst_w)) * s)));
        dst_h = @max(1, @as(u32, @intFromFloat(@as(f64, @floatFromInt(dst_h)) * s)));
    }
    if (out.len < @as(usize, dst_w) * dst_h) return false;

    var y: u32 = 0;
    while (y < dst_h) : (y += 1) {
        const src_y = y * image.height / dst_h;
        var x: u32 = 0;
        while (x < dst_w) : (x += 1) {
            const src_x = x * src_w / dst_w;
            out[@as(usize, y) * dst_w + x] = sampleGray(image, src_x, src_y, src_w);
        }
    }
    out_w.* = dst_w;
    out_h.* = dst_h;
    return true;
}

fn sampleGray(image: sensors.ImageFrame, x: u32, y: u32, left_width: u32) u8 {
    const stride = if (image.stride != 0) image.stride else defaultStride(image);
    switch (image.format) {
        .mono8 => {
            const i = @as(usize, y) * stride + x;
            return if (i < image.data.len) image.data[i] else 0;
        },
        .yuyv => {
            const i = @as(usize, y) * stride + x * 2;
            return if (i < image.data.len) image.data[i] else 0;
        },
        .ba10 => {
            const i = @as(usize, y) * stride + x * 2;
            if (i + 1 >= image.data.len) return 0;
            const raw = std.mem.readInt(u16, image.data[i..][0..2], .little);
            return @intCast(raw >> 8);
        },
        .rgb8, .bgr8 => {
            const i = @as(usize, y) * stride + x * 3;
            if (i + 2 >= image.data.len) return 0;
            const r, const g, const b = if (image.format == .rgb8)
                .{ image.data[i], image.data[i + 1], image.data[i + 2] }
            else
                .{ image.data[i + 2], image.data[i + 1], image.data[i] };
            _ = left_width;
            return rgbToGray(r, g, b);
        },
        .rgba8 => {
            const i = @as(usize, y) * stride + x * 4;
            if (i + 2 >= image.data.len) return 0;
            return rgbToGray(image.data[i], image.data[i + 1], image.data[i + 2]);
        },
    }
}

fn defaultStride(image: sensors.ImageFrame) u32 {
    return switch (image.format) {
        .mono8 => image.width,
        .yuyv => image.width * 2,
        .ba10 => image.width * 2,
        .rgb8, .bgr8 => image.width * 3,
        .rgba8 => image.width * 4,
    };
}

fn rgbToGray(r: u8, g: u8, b: u8) u8 {
    const y = (@as(u32, r) * 77 + @as(u32, g) * 150 + @as(u32, b) * 29) >> 8;
    return @intCast(@min(y, 255));
}

const fast_circle = [16][2]i32{
    .{ 0, 3 },  .{ 1, 3 },  .{ 2, 2 },  .{ 3, 1 },
    .{ 3, 0 },  .{ 3, -1 }, .{ 2, -2 }, .{ 1, -3 },
    .{ 0, -3 }, .{ -1, -3 },.{ -2, -2 },.{ -3, -1 },
    .{ -3, 0 }, .{ -3, 1 }, .{ -2, 2 }, .{ -1, 3 },
};

pub fn detectFast(image: GrayImage, out: []Keypoint, threshold: u8) u32 {
    if (image.width < 7 or image.height < 7) return 0;
    var scores: [work_width_max * work_height_max]u16 = @splat(0);
    const w = image.width;
    const h = image.height;
    var y: u32 = 3;
    while (y + 3 < h) : (y += 1) {
        var x: u32 = 3;
        while (x + 3 < w) : (x += 1) {
            scores[@as(usize, y) * w + x] = fastScore(image, x, y, threshold);
        }
    }
    var count: u32 = 0;
    y = 3;
    while (y + 3 < h) : (y += 1) {
        var x: u32 = 3;
        while (x + 3 < w) : (x += 1) {
            const s = scores[@as(usize, y) * w + x];
            if (s == 0) continue;
            if (!isLocalMax(scores[0 .. @as(usize, w) * h], w, x, y, s)) continue;
            if (count >= out.len) return keepStrongest(out, count);
            out[count] = .{
                .x = @floatFromInt(x),
                .y = @floatFromInt(y),
                .score = @floatFromInt(s),
            };
            count += 1;
        }
    }
    return keepStrongest(out, count);
}

fn keepStrongest(out: []Keypoint, count: u32) u32 {
    if (count <= max_features) return count;
    var i: usize = 0;
    while (i < count) : (i += 1) {
        var best = i;
        var j = i + 1;
        while (j < count) : (j += 1) {
            if (out[j].score > out[best].score) best = j;
        }
        const tmp = out[i];
        out[i] = out[best];
        out[best] = tmp;
        if (i + 1 == max_features) break;
    }
    return @intCast(max_features);
}

fn isLocalMax(scores: []const u16, w: u32, x: u32, y: u32, s: u16) bool {
    var dy: i32 = -1;
    while (dy <= 1) : (dy += 1) {
        var dx: i32 = -1;
        while (dx <= 1) : (dx += 1) {
            if (dx == 0 and dy == 0) continue;
            const nx: u32 = @intCast(@as(i32, @intCast(x)) + dx);
            const ny: u32 = @intCast(@as(i32, @intCast(y)) + dy);
            if (scores[@as(usize, ny) * w + nx] > s) return false;
        }
    }
    return true;
}

fn fastScore(image: GrayImage, x: u32, y: u32, threshold: u8) u16 {
    const center = pix(image, x, y);
    var brighter: u16 = 0;
    var darker: u16 = 0;
    var ring: [16]i16 = undefined;
    for (fast_circle, 0..) |off, i| {
        const v = pix(image, @intCast(@as(i32, @intCast(x)) + off[0]), @intCast(@as(i32, @intCast(y)) + off[1]));
        ring[i] = @as(i16, v) - @as(i16, center);
        if (@as(u16, v) > @as(u16, center) + threshold) brighter += 1;
        if (@as(u16, v) + threshold < center) darker += 1;
    }
    if (brighter < 9 and darker < 9) return 0;
    if (!contiguous9(ring, threshold, true) and !contiguous9(ring, threshold, false)) return 0;
    var score: u16 = 0;
    for (ring) |d| score += @intCast(@abs(d));
    return score;
}

fn contiguous9(ring: [16]i16, threshold: u8, bright: bool) bool {
    var run: u8 = 0;
    var i: u8 = 0;
    while (i < 16 + 8) : (i += 1) {
        const d = ring[i % 16];
        const hit = if (bright) d > threshold else d < -@as(i16, threshold);
        if (hit) {
            run += 1;
            if (run >= 9) return true;
        } else run = 0;
    }
    return false;
}

fn pix(image: GrayImage, x: u32, y: u32) u8 {
    return image.pixels[@as(usize, y) * image.width + x];
}

const orb_pattern = makeOrbPattern();

fn makeOrbPattern() [256][4]i8 {
    @setEvalBranchQuota(20_000);
    var pattern: [256][4]i8 = undefined;
    var seed: u32 = 0xC0FFEE;
    for (&pattern) |*pair| {
        pair[0] = patternCoord(&seed);
        pair[1] = patternCoord(&seed);
        pair[2] = patternCoord(&seed);
        pair[3] = patternCoord(&seed);
    }
    return pattern;
}

fn patternCoord(seed: *u32) i8 {
    seed.* = seed.* *% 1664525 +% 1013904223;
    const v: i32 = @intCast(seed.* % 27);
    return @intCast(v - 13);
}

pub fn computeOrb(image: GrayImage, kps: []Keypoint, desc: []Descriptor) void {
    for (kps, 0..) |*kp, i| {
        kp.angle = intensityAngle(image, kp.x, kp.y);
        desc[i] = steeredBrief(image, kp.x, kp.y, kp.angle);
    }
}

fn intensityAngle(image: GrayImage, x: f32, y: f32) f32 {
    const cx: i32 = @intFromFloat(@round(x));
    const cy: i32 = @intFromFloat(@round(y));
    var m10: i32 = 0;
    var m01: i32 = 0;
    var dy: i32 = -15;
    while (dy <= 15) : (dy += 1) {
        var dx: i32 = -15;
        while (dx <= 15) : (dx += 1) {
            if (dx * dx + dy * dy > 15 * 15) continue;
            const px = cx + dx;
            const py = cy + dy;
            if (px < 0 or py < 0 or px >= image.width or py >= image.height) continue;
            const v: i32 = pix(image, @intCast(px), @intCast(py));
            m10 += dx * v;
            m01 += dy * v;
        }
    }
    return @floatCast(std.math.atan2(@as(f64, @floatFromInt(m01)), @as(f64, @floatFromInt(m10))));
}

fn steeredBrief(image: GrayImage, x: f32, y: f32, angle: f32) Descriptor {
    var desc: Descriptor = @splat(0);
    const c = @cos(angle);
    const s = @sin(angle);
    const cx: i32 = @intFromFloat(@round(x));
    const cy: i32 = @intFromFloat(@round(y));
    for (orb_pattern, 0..) |pair, bit| {
        const x0 = rotateSample(image, cx, cy, pair[0], pair[1], c, s);
        const x1 = rotateSample(image, cx, cy, pair[2], pair[3], c, s);
        if (x0 < x1) desc[bit / 8] |= @as(u8, 1) << @intCast(bit % 8);
    }
    return desc;
}

fn rotateSample(image: GrayImage, cx: i32, cy: i32, dx: i8, dy: i8, c: f32, s: f32) u8 {
    const rx = c * @as(f32, @floatFromInt(dx)) - s * @as(f32, @floatFromInt(dy));
    const ry = s * @as(f32, @floatFromInt(dx)) + c * @as(f32, @floatFromInt(dy));
    const px = cx + @as(i32, @intFromFloat(@round(rx)));
    const py = cy + @as(i32, @intFromFloat(@round(ry)));
    if (px < 0 or py < 0 or px >= image.width or py >= image.height) return 0;
    return pix(image, @intCast(px), @intCast(py));
}

pub fn hamming(a: Descriptor, b: Descriptor) u32 {
    var d: u32 = 0;
    for (a, b) |x, y| d += @popCount(x ^ y);
    return d;
}

pub fn matchOrb(
    prev_desc: []const Descriptor,
    curr_desc: []const Descriptor,
    out: []Match,
    max_distance: u32,
    ratio: f32,
) u32 {
    var count: u32 = 0;
    for (curr_desc, 0..) |curr, ci| {
        var best: u32 = 256;
        var second: u32 = 256;
        var best_i: u16 = 0;
        for (prev_desc, 0..) |prev, pi| {
            const d = hamming(prev, curr);
            if (d < best) {
                second = best;
                best = d;
                best_i = @intCast(pi);
            } else if (d < second) second = d;
        }
        if (best > max_distance) continue;
        if (second < 256 and @as(f32, @floatFromInt(best)) > ratio * @as(f32, @floatFromInt(second))) continue;
        if (count >= out.len) break;
        out[count] = .{ .prev = best_i, .curr = @intCast(ci) };
        count += 1;
    }
    return count;
}

pub fn estimateRelativePose(
    prev_kps: []const Keypoint,
    curr_kps: []const Keypoint,
    matches: []const Match,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
) ?RelativePose {
    if (matches.len < 8) return null;
    var rng: u32 = 0xA341316C;
    var best_inliers: u32 = 0;
    var best_E: [3][3]f64 = undefined;
    var iter: u32 = 0;
    while (iter < 80) : (iter += 1) {
        var sample: [8]Match = undefined;
        var ok = true;
        for (&sample, 0..) |*m, i| {
            m.* = matches[randIndex(&rng, matches.len)];
            for (sample[0..i]) |prev| {
                if (prev.prev == m.prev and prev.curr == m.curr) ok = false;
            }
        }
        if (!ok) continue;
        const E = eightPoint(prev_kps, curr_kps, &sample, fx, fy, cx, cy) orelse continue;
        const inliers = countInliers(prev_kps, curr_kps, matches, E, fx, fy, cx, cy, 0.004);
        if (inliers > best_inliers) {
            best_inliers = inliers;
            best_E = E;
        }
    }
    if (best_inliers < 8) return null;

    var inlier_matches: [max_matches]Match = undefined;
    var n: usize = 0;
    for (matches) |m| {
        if (sampson(prev_kps[m.prev], curr_kps[m.curr], best_E, fx, fy, cx, cy) < 0.004) {
            inlier_matches[n] = m;
            n += 1;
        }
    }
    const refined = eightPoint(prev_kps, curr_kps, inlier_matches[0..n], fx, fy, cx, cy) orelse best_E;
    const recovered = recoverPose(refined, prev_kps, curr_kps, inlier_matches[0..n], fx, fy, cx, cy) orelse return null;
    return .{
        .rotation = recovered.rotation,
        .translation = recovered.translation,
        .inliers = best_inliers,
    };
}

fn randIndex(rng: *u32, n: usize) usize {
    rng.* = rng.* *% 1664525 +% 1013904223;
    return rng.* % n;
}

fn eightPoint(
    prev_kps: []const Keypoint,
    curr_kps: []const Keypoint,
    matches: []const Match,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
) ?[3][3]f64 {
    if (matches.len < 8) return null;
    var A: [max_matches][9]f64 = undefined;
    var i: usize = 0;
    while (i < matches.len) : (i += 1) {
        const p = undistort(prev_kps[matches[i].prev], fx, fy, cx, cy);
        const c = undistort(curr_kps[matches[i].curr], fx, fy, cx, cy);
        A[i] = .{ c[0] * p[0], c[0] * p[1], c[0], c[1] * p[0], c[1] * p[1], c[1], p[0], p[1], 1 };
    }
    var ATA: [9][9]f64 = @splat(@splat(0));
    i = 0;
    while (i < matches.len) : (i += 1) {
        for (0..9) |r| {
            for (0..9) |c| ATA[r][c] += A[i][r] * A[i][c];
        }
    }
    const e = smallestEigenvector9(ATA);
    var E: [3][3]f64 = .{
        .{ e[0], e[1], e[2] },
        .{ e[3], e[4], e[5] },
        .{ e[6], e[7], e[8] },
    };
    enforceRank2(&E);
    return E;
}

fn undistort(kp: Keypoint, fx: f64, fy: f64, cx: f64, cy: f64) Vector2f {
    return .{
        @floatCast((@as(f64, kp.x) - cx) / fx),
        @floatCast((@as(f64, kp.y) - cy) / fy),
    };
}

fn enforceRank2(E: *[3][3]f64) void {
    var U: [3][3]f64 = undefined;
    var S: [3]f64 = undefined;
    var V: [3][3]f64 = undefined;
    svd3(E.*, &U, &S, &V);
    const s = 0.5 * (S[0] + S[1]);
    const D: [3][3]f64 = .{
        .{ s, 0, 0 },
        .{ 0, s, 0 },
        .{ 0, 0, 0 },
    };
    const UD = mat3Mul(U, D);
    E.* = mat3Mul(UD, mat3T(V));
}

fn countInliers(
    prev_kps: []const Keypoint,
    curr_kps: []const Keypoint,
    matches: []const Match,
    E: [3][3]f64,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    thresh: f64,
) u32 {
    var n: u32 = 0;
    for (matches) |m| {
        if (sampson(prev_kps[m.prev], curr_kps[m.curr], E, fx, fy, cx, cy) < thresh) n += 1;
    }
    return n;
}

fn sampson(a: Keypoint, b: Keypoint, E: [3][3]f64, fx: f64, fy: f64, cx: f64, cy: f64) f64 {
    const x1 = undistort(a, fx, fy, cx, cy);
    const x2 = undistort(b, fx, fy, cx, cy);
    const p1: Vector3f = .{ x1[0], x1[1], 1 };
    const p2: Vector3f = .{ x2[0], x2[1], 1 };
    const Ep1 = mat3Vec(E, p1);
    const Etp2 = mat3Vec(mat3T(E), p2);
    const err: f64 = math.dot3f(p2, Ep1);
    const denom: f64 = @as(f64, Ep1[0]) * Ep1[0] + @as(f64, Ep1[1]) * Ep1[1] + @as(f64, Etp2[0]) * Etp2[0] + @as(f64, Etp2[1]) * Etp2[1];
    if (denom < 1e-18) return std.math.inf(f64);
    return (err * err) / denom;
}

fn recoverPose(
    E: [3][3]f64,
    prev_kps: []const Keypoint,
    curr_kps: []const Keypoint,
    matches: []const Match,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
) ?RelativePose {
    var U: [3][3]f64 = undefined;
    var S: [3]f64 = undefined;
    var V: [3][3]f64 = undefined;
    svd3(E, &U, &S, &V);
    if (mat3Det(U) < 0) {
        for (0..3) |r| U[r][2] = -U[r][2];
    }
    if (mat3Det(V) < 0) {
        for (0..3) |r| V[r][2] = -V[r][2];
    }
    const W: [3][3]f64 = .{
        .{ 0, -1, 0 },
        .{ 1, 0, 0 },
        .{ 0, 0, 1 },
    };
    const R1 = mat3Mul(mat3Mul(U, W), mat3T(V));
    const R2 = mat3Mul(mat3Mul(U, mat3T(W)), mat3T(V));
    const t: Vector3f = .{ @floatCast(U[0][2]), @floatCast(U[1][2]), @floatCast(U[2][2]) };
    const candidates = [_]struct { R: [3][3]f64, t: Vector3f }{
        .{ .R = R1, .t = t },
        .{ .R = R1, .t = -t },
        .{ .R = R2, .t = t },
        .{ .R = R2, .t = -t },
    };
    var best_count: u32 = 0;
    var best_R = R1;
    var best_t = t;
    for (candidates) |cand| {
        const n = cheirality(cand.R, cand.t, prev_kps, curr_kps, matches, fx, fy, cx, cy);
        if (n > best_count) {
            best_count = n;
            best_R = cand.R;
            best_t = cand.t;
        }
    }
    if (best_count < 6) return null;
    // recoverPose returns cam2-from-cam1. Invert to camera motion in cam1.
    const R_cam = mat3T(best_R);
    const t_cam = mat3Vec(R_cam, -best_t);
    const t_len = math.length3f(t_cam);
    const t_unit = if (t_len > 1e-9) t_cam / @as(Vector3f, @splat(t_len)) else Vector3f{ 0, 0, 0 };
    return .{
        .rotation = quatFromMatrix(R_cam),
        .translation = t_unit,
        .inliers = best_count,
    };
}

fn cheirality(
    R: [3][3]f64,
    t: Vector3f,
    prev_kps: []const Keypoint,
    curr_kps: []const Keypoint,
    matches: []const Match,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
) u32 {
    var n: u32 = 0;
    for (matches) |m| {
        const x1 = undistort(prev_kps[m.prev], fx, fy, cx, cy);
        const x2 = undistort(curr_kps[m.curr], fx, fy, cx, cy);
        const X = triangulate(x1, x2, R, t) orelse continue;
        const X2 = mat3Vec(R, X) + t;
        if (X[2] > 0 and X2[2] > 0) n += 1;
    }
    return n;
}

fn triangulate(x1: Vector2f, x2: Vector2f, R: [3][3]f64, t: Vector3f) ?Vector3f {
    // Midpoint of the two rays in camera 1.
    const d1: Vector3f = .{ x1[0], x1[1], 1 };
    const d2_cam2: Vector3f = .{ x2[0], x2[1], 1 };
    const d2 = mat3Vec(mat3T(R), d2_cam2);
    const c2 = mat3Vec(mat3T(R), -t);
    const n1 = math.dot3f(d1, d1);
    const n2 = math.dot3f(d2, d2);
    const d12 = math.dot3f(d1, d2);
    const denom = n1 * n2 - d12 * d12;
    if (@abs(denom) < 1e-12) return null;
    const r = c2;
    const a = (math.dot3f(d1, r) * n2 - math.dot3f(d2, r) * d12) / denom;
    const b = (math.dot3f(d1, r) * d12 - math.dot3f(d2, r) * n1) / denom;
    const p1 = d1 * @as(Vector3f, @splat(a));
    const p2 = c2 + d2 * @as(Vector3f, @splat(b));
    return (p1 + p2) * @as(Vector3f, @splat(0.5));
}

pub fn update(
    vio: *VioState,
    image: sensors.ImageFrame,
    imu: sensors.ImuSample,
    imu_ok: bool,
    convention: AccelConvention,
    dt_hint: f64,
) Estimate {
    vio.convention = convention;
    const timestamp = if (image.timestamp_ns != 0) image.timestamp_ns else imu.timestamp_ns;
    var dt = dt_hint;
    if (vio.last_timestamp_ns != 0 and timestamp > vio.last_timestamp_ns) {
        dt = @as(f64, @floatFromInt(timestamp - vio.last_timestamp_ns)) / 1e9;
    }
    if (!(dt > 0) or dt > 0.5) dt = if (dt_hint > 0) dt_hint else 0.02;

    var width: u32 = 0;
    var height: u32 = 0;
    const have_image = extractLeftGray(image, &vio.curr_gray, &width, &height);
    if (have_image) {
        vio.width = width;
        vio.height = height;
        const K = defaultIntrinsics(width, height);
        vio.fx = K.fx;
        vio.fy = K.fy;
        vio.cx = K.cx;
        vio.cy = K.cy;
    }

    if (imu_ok) {
        maybeInitFromImu(vio, imu);
        if (vio.initialized) propagateImu(vio, imu, dt);
        vio.last_timestamp_ns = timestamp;
    }

    var visual_ok = false;
    if (have_image) {
        const gray = GrayImage{ .pixels = vio.curr_gray[0 .. @as(usize, width) * height], .width = width, .height = height };
        vio.curr_count = detectFast(gray, &vio.curr_kps, 20);
        computeOrb(gray, vio.curr_kps[0..vio.curr_count], vio.curr_desc[0..vio.curr_count]);
        if (vio.has_prev and vio.curr_count >= 8 and vio.prev_count >= 8) {
            var matches: [max_matches]Match = undefined;
            const n = matchOrb(vio.prev_desc[0..vio.prev_count], vio.curr_desc[0..vio.curr_count], &matches, 64, 0.8);
            if (estimateRelativePose(vio.prev_kps[0..vio.prev_count], vio.curr_kps[0..vio.curr_count], matches[0..n], vio.fx, vio.fy, vio.cx, vio.cy)) |rel| {
                applyVisual(vio, rel, imu_ok);
                visual_ok = true;
            }
        }
        @memcpy(vio.prev_gray[0 .. @as(usize, width) * height], vio.curr_gray[0 .. @as(usize, width) * height]);
        vio.prev_kps = vio.curr_kps;
        vio.prev_desc = vio.curr_desc;
        vio.prev_count = vio.curr_count;
        vio.has_prev = true;
        vio.p_frame = vio.p;
        vio.q_frame = vio.q;
        vio.last_image_ns = image.timestamp_ns;
        if (!imu_ok) vio.last_timestamp_ns = timestamp;
        if (!vio.initialized and visual_ok) vio.initialized = true;
    }

    const finite = std.math.isFinite(vio.p[0]) and std.math.isFinite(vio.p[1]) and std.math.isFinite(vio.p[2]) and
        std.math.isFinite(vio.q[0]) and std.math.isFinite(vio.q[3]);
    return .{
        .position = vio.p,
        .attitude = vio.q,
        .velocity = vio.v,
        .angular_velocity = if (imu_ok) imu.angular_velocity else @splat(0),
        .acceleration = if (imu_ok) imu.linear_acceleration else @splat(0),
        .dt = dt,
        .position_ok = finite and vio.initialized and imu_ok and visual_ok,
        .attitude_ok = finite and vio.initialized and (visual_ok or imu_ok),
        .width = vio.width,
        .height = vio.height,
    };
}

fn maybeInitFromImu(vio: *VioState, imu: sensors.ImuSample) void {
    const acc = imu.linear_acceleration;
    const acc_n = math.length3f(acc);
    const gyro_n = math.length3f(imu.angular_velocity);
    if (gyro_n < 0.08 and @abs(acc_n - gravity_mag) < 1.5) {
        vio.gyro_sum += imu.angular_velocity;
        vio.gyro_samples += 1;
        if (vio.gyro_samples >= 8) vio.bg = vio.gyro_sum / @as(Vector3f, @splat(@floatFromInt(vio.gyro_samples)));
    }
    if (vio.initialized) return;
    if (acc_n < 1) return;
    vio.q = alignAttitude(acc, vio.convention);
    vio.p = @splat(0);
    vio.v = @splat(0);
    vio.initialized = true;
    vio.p_frame = vio.p;
    vio.q_frame = vio.q;
}

fn alignAttitude(accel: Vector3f, convention: AccelConvention) Quaternionf {
    // Simulation rest accel points along world -Z in the body frame.
    // Hardware rest accel points along world +Z (specific force).
    const body_up = switch (convention) {
        .simulation => -accel,
        .hardware => accel,
    };
    const up_n = math.length3f(body_up);
    if (up_n < 1e-6) return .{ 0, 0, 0, 1 };
    const up = body_up / @as(Vector3f, @splat(up_n));
    const world_up: Vector3f = .{ 0, 0, 1 };
    const axis = math.cross3f(up, world_up);
    const axis_n = math.length3f(axis);
    const c = std.math.clamp(math.dot3f(up, world_up), -1, 1);
    if (axis_n < 1e-8) {
        return if (c > 0) .{ 0, 0, 0, 1 } else .{ 1, 0, 0, 0 };
    }
    const angle = std.math.acos(c);
    return quatFromRotationVector(axis / @as(Vector3f, @splat(axis_n)) * @as(Vector3f, @splat(angle)));
}

fn applyVisual(vio: *VioState, rel_cam: RelativePose, imu_ok: bool) void {
    const q_bc = cameraToBodyRotation();
    const q_cb = math.quaternionConjugate(q_bc);
    const q_body = math.quaternionMul(q_bc, math.quaternionMul(rel_cam.rotation, q_cb));
    var t_body = math.quaternionRotate(q_bc, rel_cam.translation);

    if (imu_ok) {
        const dp = vio.p - vio.p_frame;
        const dist = math.length3f(dp);
        const t_len = math.length3f(t_body);
        if (t_len > 1e-6 and dist > 1e-4) {
            t_body = t_body * @as(Vector3f, @splat(dist / t_len));
        } else {
            t_body = @splat(0);
        }
        const z_p = vio.p_frame + math.quaternionRotate(vio.q_frame, t_body);
        const z_q = math.normalize4f(math.quaternionMul(vio.q_frame, q_body));
        ekfUpdatePose(vio, z_p, z_q);
    } else {
        vio.q = math.normalize4f(math.quaternionMul(vio.q, q_body));
        vio.initialized = true;
    }
}

pub fn ekfUpdatePose(vio: *VioState, z_p: Vector3f, z_q: Quaternionf) void {
    var innov: [6]f64 = undefined;
    const dp = z_p - vio.p;
    const dq = math.quaternionToRotationVector(math.quaternionMul(math.quaternionConjugate(vio.q), z_q));
    innov[0] = @floatCast(dp[0]);
    innov[1] = @floatCast(dp[1]);
    innov[2] = @floatCast(dp[2]);
    innov[3] = @floatCast(dq[0]);
    innov[4] = @floatCast(dq[1]);
    innov[5] = @floatCast(dq[2]);

    var H: [6][ekf_n]f64 = @splat(@splat(0));
    for (0..3) |i| {
        H[i][i] = 1;
        H[3 + i][6 + i] = 1;
    }
    var PHt: [ekf_n][6]f64 = @splat(@splat(0));
    for (0..ekf_n) |r| {
        for (0..6) |c| {
            var s: f64 = 0;
            for (0..ekf_n) |k| s += vio.P[r][k] * H[c][k];
            PHt[r][c] = s;
        }
    }
    var S: [6][6]f64 = @splat(@splat(0));
    for (0..6) |r| {
        for (0..6) |c| {
            var s: f64 = 0;
            for (0..ekf_n) |k| s += H[r][k] * PHt[k][c];
            S[r][c] = s;
        }
        S[r][r] += if (r < 3) 0.05 else 0.02;
    }
    const Sinv = invert6(S) orelse return;
    var K: [ekf_n][6]f64 = @splat(@splat(0));
    for (0..ekf_n) |r| {
        for (0..6) |c| {
            var s: f64 = 0;
            for (0..6) |k| s += PHt[r][k] * Sinv[k][c];
            K[r][c] = s;
        }
    }
    var dx: [ekf_n]f64 = @splat(0);
    for (0..ekf_n) |r| {
        var s: f64 = 0;
        for (0..6) |c| s += K[r][c] * innov[c];
        dx[r] = s;
    }
    vio.p += .{ @floatCast(dx[0]), @floatCast(dx[1]), @floatCast(dx[2]) };
    vio.v += .{ @floatCast(dx[3]), @floatCast(dx[4]), @floatCast(dx[5]) };
    vio.q = math.normalize4f(math.quaternionMul(vio.q, quatFromRotationVector(.{ @floatCast(dx[6]), @floatCast(dx[7]), @floatCast(dx[8]) })));
    vio.ba += .{ @floatCast(dx[9]), @floatCast(dx[10]), @floatCast(dx[11]) };
    vio.bg += .{ @floatCast(dx[12]), @floatCast(dx[13]), @floatCast(dx[14]) };

    var IKH: [ekf_n][ekf_n]f64 = @splat(@splat(0));
    for (0..ekf_n) |i| IKH[i][i] = 1;
    for (0..ekf_n) |r| {
        for (0..ekf_n) |c| {
            var s: f64 = 0;
            for (0..6) |k| s += K[r][k] * H[k][c];
            IKH[r][c] -= s;
        }
    }
    var tmp: [ekf_n][ekf_n]f64 = undefined;
    matMulN(&tmp, &IKH, &vio.P);
    var IKHt: [ekf_n][ekf_n]f64 = undefined;
    transposeN(&IKHt, &IKH);
    var joseph: [ekf_n][ekf_n]f64 = undefined;
    matMulN(&joseph, &tmp, &IKHt);
    var KR: [ekf_n][6]f64 = @splat(@splat(0));
    for (0..ekf_n) |r| {
        for (0..6) |c| KR[r][c] = K[r][c] * @as(f64, if (c < 3) 0.05 else 0.02);
    }
    for (0..ekf_n) |r| {
        for (0..ekf_n) |c| {
            var s: f64 = 0;
            for (0..6) |k| s += KR[r][k] * K[c][k];
            vio.P[r][c] = joseph[r][c] + s;
        }
    }
}

// --- small dense linear algebra ---

fn rotationMatrix(q_in: Quaternionf) [3][3]f64 {
    const q = math.normalize4f(q_in);
    const x: f64 = q[0];
    const y: f64 = q[1];
    const z: f64 = q[2];
    const w: f64 = q[3];
    return .{
        .{ 1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w) },
        .{ 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w) },
        .{ 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y) },
    };
}

fn quatFromMatrix(R: [3][3]f64) Quaternionf {
    const t = R[0][0] + R[1][1] + R[2][2];
    var q: Quaternionf = undefined;
    if (t > 0) {
        const s = @sqrt(t + 1.0) * 2;
        q = .{ @floatCast((R[2][1] - R[1][2]) / s), @floatCast((R[0][2] - R[2][0]) / s), @floatCast((R[1][0] - R[0][1]) / s), @floatCast(0.25 * s) };
    } else if (R[0][0] > R[1][1] and R[0][0] > R[2][2]) {
        const s = @sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2;
        q = .{ @floatCast(0.25 * s), @floatCast((R[0][1] + R[1][0]) / s), @floatCast((R[0][2] + R[2][0]) / s), @floatCast((R[2][1] - R[1][2]) / s) };
    } else if (R[1][1] > R[2][2]) {
        const s = @sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2;
        q = .{ @floatCast((R[0][1] + R[1][0]) / s), @floatCast(0.25 * s), @floatCast((R[1][2] + R[2][1]) / s), @floatCast((R[0][2] - R[2][0]) / s) };
    } else {
        const s = @sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2;
        q = .{ @floatCast((R[0][2] + R[2][0]) / s), @floatCast((R[1][2] + R[2][1]) / s), @floatCast(0.25 * s), @floatCast((R[1][0] - R[0][1]) / s) };
    }
    return math.normalize4f(q);
}

fn skew(v: Vector3f) [3][3]f64 {
    return .{
        .{ 0, -@as(f64, v[2]), v[1] },
        .{ v[2], 0, -@as(f64, v[0]) },
        .{ -@as(f64, v[1]), v[0], 0 },
    };
}

fn mat3Mul(A: [3][3]f64, B: [3][3]f64) [3][3]f64 {
    var C: [3][3]f64 = @splat(@splat(0));
    for (0..3) |r| {
        for (0..3) |c| {
            C[r][c] = A[r][0] * B[0][c] + A[r][1] * B[1][c] + A[r][2] * B[2][c];
        }
    }
    return C;
}

fn mat3T(A: [3][3]f64) [3][3]f64 {
    return .{
        .{ A[0][0], A[1][0], A[2][0] },
        .{ A[0][1], A[1][1], A[2][1] },
        .{ A[0][2], A[1][2], A[2][2] },
    };
}

fn mat3Vec(A: [3][3]f64, v: Vector3f) Vector3f {
    const x: f64 = v[0];
    const y: f64 = v[1];
    const z: f64 = v[2];
    return .{
        @floatCast(A[0][0] * x + A[0][1] * y + A[0][2] * z),
        @floatCast(A[1][0] * x + A[1][1] * y + A[1][2] * z),
        @floatCast(A[2][0] * x + A[2][1] * y + A[2][2] * z),
    };
}

fn mat3Det(A: [3][3]f64) f64 {
    return A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) -
        A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) +
        A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
}

fn matMulN(C: *[ekf_n][ekf_n]f64, A: *const [ekf_n][ekf_n]f64, B: *const [ekf_n][ekf_n]f64) void {
    for (0..ekf_n) |r| {
        for (0..ekf_n) |c| {
            var s: f64 = 0;
            for (0..ekf_n) |k| s += A[r][k] * B[k][c];
            C[r][c] = s;
        }
    }
}

fn transposeN(T: *[ekf_n][ekf_n]f64, A: *const [ekf_n][ekf_n]f64) void {
    for (0..ekf_n) |r| {
        for (0..ekf_n) |c| T[r][c] = A[c][r];
    }
}

fn invert6(A_in: [6][6]f64) ?[6][6]f64 {
    var A = A_in;
    var I: [6][6]f64 = @splat(@splat(0));
    for (0..6) |i| I[i][i] = 1;
    for (0..6) |k| {
        var pivot = k;
        var best = @abs(A[k][k]);
        var r = k + 1;
        while (r < 6) : (r += 1) {
            if (@abs(A[r][k]) > best) {
                best = @abs(A[r][k]);
                pivot = r;
            }
        }
        if (best < 1e-18) return null;
        if (pivot != k) {
            const tmpA = A[k];
            A[k] = A[pivot];
            A[pivot] = tmpA;
            const tmpI = I[k];
            I[k] = I[pivot];
            I[pivot] = tmpI;
        }
        const diag = A[k][k];
        for (0..6) |c| {
            A[k][c] /= diag;
            I[k][c] /= diag;
        }
        for (0..6) |r2| {
            if (r2 == k) continue;
            const f = A[r2][k];
            for (0..6) |c| {
                A[r2][c] -= f * A[k][c];
                I[r2][c] -= f * I[k][c];
            }
        }
    }
    return I;
}

fn smallestEigenvector9(A_in: [9][9]f64) [9]f64 {
    var A = A_in;
    var V: [9][9]f64 = @splat(@splat(0));
    for (0..9) |i| V[i][i] = 1;
    var iter: u32 = 0;
    while (iter < 40) : (iter += 1) {
        var p: usize = 0;
        var q: usize = 1;
        var maxv: f64 = 0;
        for (0..9) |i| {
            for (i + 1..9) |j| {
                const v = @abs(A[i][j]);
                if (v > maxv) {
                    maxv = v;
                    p = i;
                    q = j;
                }
            }
        }
        if (maxv < 1e-14) break;
        const app = A[p][p];
        const aqq = A[q][q];
        const apq = A[p][q];
        const tau = (aqq - app) / (2 * apq);
        const t = std.math.sign(tau) / (@abs(tau) + @sqrt(1 + tau * tau));
        const c = 1 / @sqrt(1 + t * t);
        const s = t * c;
        A[p][p] = app - t * apq;
        A[q][q] = aqq + t * apq;
        A[p][q] = 0;
        A[q][p] = 0;
        for (0..9) |k| {
            if (k == p or k == q) continue;
            const aik = A[k][p];
            const aiq = A[k][q];
            A[k][p] = c * aik - s * aiq;
            A[p][k] = A[k][p];
            A[k][q] = s * aik + c * aiq;
            A[q][k] = A[k][q];
        }
        for (0..9) |k| {
            const vip = V[k][p];
            const viq = V[k][q];
            V[k][p] = c * vip - s * viq;
            V[k][q] = s * vip + c * viq;
        }
    }
    var min_i: usize = 0;
    for (1..9) |i| {
        if (A[i][i] < A[min_i][min_i]) min_i = i;
    }
    var v: [9]f64 = undefined;
    var n: f64 = 0;
    for (0..9) |i| {
        v[i] = V[i][min_i];
        n += v[i] * v[i];
    }
    n = @sqrt(n);
    if (n > 0) {
        for (0..9) |i| v[i] /= n;
    }
    return v;
}

fn svd3(A: [3][3]f64, U: *[3][3]f64, S: *[3]f64, V: *[3][3]f64) void {
    const AtA = mat3Mul(mat3T(A), A);
    eigenSym3(AtA, V, S);
    for (0..3) |i| S[i] = @sqrt(@max(S[i], 0));
    // Sort descending.
    var i: usize = 0;
    while (i < 3) : (i += 1) {
        var best = i;
        var j = i + 1;
        while (j < 3) : (j += 1) {
            if (S[j] > S[best]) best = j;
        }
        if (best != i) {
            const ts = S[i];
            S[i] = S[best];
            S[best] = ts;
            for (0..3) |r| {
                const tv = V[r][i];
                V[r][i] = V[r][best];
                V[r][best] = tv;
            }
        }
    }
    for (0..3) |c| {
        const vcol: Vector3f = .{ @floatCast(V[0][c]), @floatCast(V[1][c]), @floatCast(V[2][c]) };
        const ucol = if (S[c] > 1e-12) mat3Vec(A, vcol) / @as(Vector3f, @splat(@as(f32, @floatCast(S[c])))) else fallbackU(U, c);
        U[0][c] = @floatCast(ucol[0]);
        U[1][c] = @floatCast(ucol[1]);
        U[2][c] = @floatCast(ucol[2]);
    }
    orthonormalizeU(U);
}

fn fallbackU(U: *const [3][3]f64, c: usize) Vector3f {
    _ = U;
    return switch (c) {
        0 => .{ 1, 0, 0 },
        1 => .{ 0, 1, 0 },
        else => .{ 0, 0, 1 },
    };
}

fn orthonormalizeU(U: *[3][3]f64) void {
    var col0: Vector3f = .{ @floatCast(U[0][0]), @floatCast(U[1][0]), @floatCast(U[2][0]) };
    var col1: Vector3f = .{ @floatCast(U[0][1]), @floatCast(U[1][1]), @floatCast(U[2][1]) };
    if (math.length3f(col0) < 1e-9) col0 = .{ 1, 0, 0 };
    col0 = math.normalize3f(col0);
    col1 = col1 - col0 * @as(Vector3f, @splat(math.dot3f(col0, col1)));
    if (math.length3f(col1) < 1e-9) col1 = math.cross3f(col0, .{ 0, 0, 1 });
    if (math.length3f(col1) < 1e-9) col1 = math.cross3f(col0, .{ 0, 1, 0 });
    col1 = math.normalize3f(col1);
    const col2 = math.cross3f(col0, col1);
    U[0][0] = @floatCast(col0[0]);
    U[1][0] = @floatCast(col0[1]);
    U[2][0] = @floatCast(col0[2]);
    U[0][1] = @floatCast(col1[0]);
    U[1][1] = @floatCast(col1[1]);
    U[2][1] = @floatCast(col1[2]);
    U[0][2] = @floatCast(col2[0]);
    U[1][2] = @floatCast(col2[1]);
    U[2][2] = @floatCast(col2[2]);
}

fn eigenSym3(A_in: [3][3]f64, V: *[3][3]f64, evals: *[3]f64) void {
    var A = A_in;
    V.* = .{
        .{ 1, 0, 0 },
        .{ 0, 1, 0 },
        .{ 0, 0, 1 },
    };
    var iter: u32 = 0;
    while (iter < 24) : (iter += 1) {
        var p: usize = 0;
        var q: usize = 1;
        var maxv = @abs(A[0][1]);
        if (@abs(A[0][2]) > maxv) {
            maxv = @abs(A[0][2]);
            p = 0;
            q = 2;
        }
        if (@abs(A[1][2]) > maxv) {
            maxv = @abs(A[1][2]);
            p = 1;
            q = 2;
        }
        if (maxv < 1e-15) break;
        const app = A[p][p];
        const aqq = A[q][q];
        const apq = A[p][q];
        const tau = (aqq - app) / (2 * apq);
        const t = std.math.sign(tau) / (@abs(tau) + @sqrt(1 + tau * tau));
        const c = 1 / @sqrt(1 + t * t);
        const s = t * c;
        A[p][p] = app - t * apq;
        A[q][q] = aqq + t * apq;
        A[p][q] = 0;
        A[q][p] = 0;
        for (0..3) |k| {
            if (k == p or k == q) continue;
            const aik = A[k][p];
            const aiq = A[k][q];
            A[k][p] = c * aik - s * aiq;
            A[p][k] = A[k][p];
            A[k][q] = s * aik + c * aiq;
            A[q][k] = A[k][q];
        }
        for (0..3) |k| {
            const vip = V[k][p];
            const viq = V[k][q];
            V[k][p] = c * vip - s * viq;
            V[k][q] = s * vip + c * viq;
        }
    }
    evals[0] = A[0][0];
    evals[1] = A[1][1];
    evals[2] = A[2][2];
}

// --- tests ---

fn blankImu(accel: Vector3f, gyro: Vector3f, timestamp_ns: u64) sensors.ImuSample {
    return .{
        .linear_acceleration = accel,
        .angular_velocity = gyro,
        .orientation = null,
        .magnetic_field = null,
        .temperature_c = 0,
        .timestamp_ns = timestamp_ns,
    };
}

fn paintBlobs(buf: []u8, w: u32, h: u32, shift_x: i32) void {
    @memset(buf[0 .. @as(usize, w) * h], 18);
    const blobs = [_][4]i32{
        .{ 12, 12, 28, 28 },
        .{ 40, 16, 58, 34 },
        .{ 18, 44, 36, 62 },
        .{ 50, 48, 70, 68 },
        .{ 72, 20, 88, 40 },
    };
    for (blobs) |b| {
        var y = b[1];
        while (y < b[3]) : (y += 1) {
            var x = b[0] + shift_x;
            const x1 = b[2] + shift_x;
            while (x < x1) : (x += 1) {
                if (x < 0 or y < 0) continue;
                const ux: u32 = @intCast(x);
                const uy: u32 = @intCast(y);
                if (ux >= w or uy >= h) continue;
                buf[@as(usize, uy) * w + ux] = 230;
            }
        }
    }
}

test "FAST finds blob corners" {
    const w: u32 = 96;
    const h: u32 = 96;
    var pixels: [96 * 96]u8 = undefined;
    paintBlobs(&pixels, w, h, 0);
    var kps: [max_features]Keypoint = undefined;
    const n = detectFast(.{ .pixels = &pixels, .width = w, .height = h }, &kps, 20);
    try std.testing.expect(n >= 8);
}

test "ORB descriptors match a translated image" {
    const w: u32 = 96;
    const h: u32 = 96;
    var a: [96 * 96]u8 = undefined;
    var b: [96 * 96]u8 = undefined;
    paintBlobs(&a, w, h, 0);
    paintBlobs(&b, w, h, 4);
    var kps_a: [max_features]Keypoint = undefined;
    var kps_b: [max_features]Keypoint = undefined;
    var desc_a: [max_features]Descriptor = undefined;
    var desc_b: [max_features]Descriptor = undefined;
    const na = detectFast(.{ .pixels = &a, .width = w, .height = h }, &kps_a, 20);
    const nb = detectFast(.{ .pixels = &b, .width = w, .height = h }, &kps_b, 20);
    try std.testing.expect(na >= 8);
    try std.testing.expect(nb >= 8);
    computeOrb(.{ .pixels = &a, .width = w, .height = h }, kps_a[0..na], desc_a[0..na]);
    computeOrb(.{ .pixels = &b, .width = w, .height = h }, kps_b[0..nb], desc_b[0..nb]);
    var matches: [max_matches]Match = undefined;
    const nm = matchOrb(desc_a[0..na], desc_b[0..nb], &matches, 80, 0.9);
    try std.testing.expect(nm >= 4);
}

test "simulation rest IMU produces near-zero world acceleration" {
    const q: Quaternionf = .{ 0, 0, 0, 1 };
    const a = kinematicAccel(q, .{ 0, 0, -9.81 }, @splat(0), .simulation);
    try std.testing.expect(math.length3f(a) < 1e-9);
}

test "IMU propagate integrates constant acceleration" {
    var vio: VioState = .{};
    vio.initialized = true;
    vio.convention = .hardware;
    const imu = blankImu(.{ 1, 0, 9.81 }, @splat(0), 0);
    const dt = 0.1;
    var i: u32 = 0;
    while (i < 10) : (i += 1) propagateImu(&vio, imu, dt);
    try std.testing.expectApproxEqAbs(@as(f32, 0.5), vio.p[0], 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 1.0), vio.v[0], 1e-5);
    try std.testing.expectApproxEqAbs(@as(f32, 0.0), vio.p[2], 1e-5);
}

test "EKF visual update reduces pose error versus IMU-only drift" {
    var imu_only: VioState = .{};
    imu_only.initialized = true;
    imu_only.convention = .hardware;
    var fused: VioState = imu_only;
    const noisy = blankImu(.{ 1.15, 0.02, 9.81 }, .{ 0, 0, 0.01 }, 0);
    const dt = 0.05;
    var i: u32 = 0;
    while (i < 20) : (i += 1) {
        propagateImu(&imu_only, noisy, dt);
        propagateImu(&fused, noisy, dt);
    }
    const true_p: Vector3f = .{ 0.5 * 1.0 * 1.0, 0, 0 };
    const err_imu = math.length3f(imu_only.p - true_p);
    ekfUpdatePose(&fused, true_p, .{ 0, 0, 0, 1 });
    const err_fused = math.length3f(fused.p - true_p);
    try std.testing.expect(err_fused < err_imu);
}

test "essential matrix recovers known two-view pose" {
    const fx = 80.0;
    const fy = 80.0;
    const cx = 48.0;
    const cy = 48.0;
    const yaw: f64 = 0.08;
    const R_true = rotationMatrix(.{ 0, 0, @floatCast(@sin(yaw / 2.0)), @floatCast(@cos(yaw / 2.0)) });
    const t_true: Vector3f = .{ 0.15, 0.02, 0.03 };
    var prev: [24]Keypoint = undefined;
    var curr: [24]Keypoint = undefined;
    var matches: [24]Match = undefined;
    var n: usize = 0;
    var i: i32 = 0;
    while (i < 24) : (i += 1) {
        const X: Vector3f = .{
            0.15 * @as(f32, @floatFromInt(@mod(i, 6))) - 0.4,
            0.12 * @as(f32, @floatFromInt(@divTrunc(i, 6))) - 0.2,
            2.0 + 0.05 * @as(f32, @floatFromInt(@mod(i, 5))),
        };
        const X2 = mat3Vec(R_true, X) + t_true;
        if (X[2] <= 0.1 or X2[2] <= 0.1) continue;
        prev[n] = .{ .x = @floatCast(fx * @as(f64, X[0]) / @as(f64, X[2]) + cx), .y = @floatCast(fy * @as(f64, X[1]) / @as(f64, X[2]) + cy) };
        curr[n] = .{ .x = @floatCast(fx * @as(f64, X2[0]) / @as(f64, X2[2]) + cx), .y = @floatCast(fy * @as(f64, X2[1]) / @as(f64, X2[2]) + cy) };
        matches[n] = .{ .prev = @intCast(n), .curr = @intCast(n) };
        n += 1;
    }
    try std.testing.expect(n >= 12);
    const pose = estimateRelativePose(prev[0..n], curr[0..n], matches[0..n], fx, fy, cx, cy) orelse {
        try std.testing.expect(false);
        return;
    };
    const R_est = rotationMatrix(pose.rotation);
    const R_motion = mat3T(R_true);
    var rot_err: f64 = 0;
    for (0..3) |r| {
        for (0..3) |c| rot_err += @abs(R_est[r][c] - R_motion[r][c]);
    }
    try std.testing.expect(rot_err < 0.6);
    try std.testing.expect(pose.inliers >= 8);
}
