const std = @import("std");

pub const Vector2f = @Vector(2, f32);
pub const Vector3f = @Vector(3, f32);
pub const Vector6f = @Vector(6, f32);
pub const Quaternionf = @Vector(4, f32);

pub const Pose = struct {
    pos: Vector3f,
    quat: Quaternionf,
};

pub const BoundingBox = struct {
    pose: Pose,
    size: Vector3f,
};

pub inline fn xy(v: Vector3f) Vector2f {
    return .{ v[0], v[1] };
}

pub inline fn dot2f(a: Vector2f, b: Vector2f) f32 {
    return @reduce(.Add, a * b);
}

pub inline fn length2f(v: Vector2f) f32 {
    return @sqrt(dot2f(v, v));
}

pub inline fn normalize2f(v: Vector2f) Vector2f {
    const len = length2f(v);
    return v / @as(Vector2f, @splat(len));
}

pub inline fn dot3f(a: Vector3f, b: Vector3f) f32 {
    return @reduce(.Add, a * b);
}

pub inline fn length3f(v: Vector3f) f32 {
    return @sqrt(dot3f(v, v));
}

pub inline fn normalize3f(v: Vector3f) Vector3f {
    const len = length3f(v);
    return v / @as(Vector3f, @splat(len));
}

pub inline fn cross3f(a: Vector3f, b: Vector3f) Vector3f {
    const a_yzx = @shuffle(f32, a, undefined, Vector3f{ 1, 2, 0 });
    const a_zxy = @shuffle(f32, a, undefined, Vector3f{ 2, 0, 1 });
    const b_yzx = @shuffle(f32, b, undefined, Vector3f{ 1, 2, 0 });
    const b_zxy = @shuffle(f32, b, undefined, Vector3f{ 2, 0, 1 });

    return a_yzx * b_zxy - a_zxy * b_yzx;
}

pub inline fn normalize4f(v: Quaternionf) Quaternionf {
    const len = @sqrt(@reduce(.Add, v * v));
    return v / @as(Quaternionf, @splat(len));
}

pub inline fn quaternionConjugate(q: Quaternionf) Quaternionf {
    return Quaternionf{ -1, -1, -1, 1 } * q;
}

pub inline fn quaternionMul(a: Quaternionf, b: Quaternionf) Quaternionf {
    const av: Vector3f = .{ a[0], a[1], a[2] };
    const bv: Vector3f = .{ b[0], b[1], b[2] };

    const xyz =
        @as(Vector3f, @splat(a[3])) * bv +
        @as(Vector3f, @splat(b[3])) * av +
        cross3f(av, bv);

    const w = a[3] * b[3] - dot3f(av, bv);

    return .{ xyz[0], xyz[1], xyz[2], w };
}

pub inline fn quaternionRotate(q: Quaternionf, v: Vector3f) Vector3f {
    const qv: Vector3f = .{ q[0], q[1], q[2] };
    const t = @as(Vector3f, @splat(2.0)) * cross3f(qv, v);

    return v + @as(Vector3f, @splat(q[3])) * t + cross3f(qv, t);
}

/// Shortest-path rotation vector (axis * angle, rad) of a unit quaternion {x, y, z, w}.
pub inline fn quaternionToRotationVector(q: Quaternionf) Vector3f {
    const s: f32 = if (q[3] < 0) -1 else 1;
    const v: Vector3f = .{ s * q[0], s * q[1], s * q[2] };
    const n = length3f(v);
    if (n < 1e-9) return @as(Vector3f, @splat(2.0)) * v;
    return @as(Vector3f, @splat(2.0 * std.math.atan2(n, s * q[3]) / n)) * v;
}

pub inline fn quaternionToEuler(q: Quaternionf) Vector3f {
    const x, const y, const z, const w = q;

    const sinr_cosp: f32 = 2.0 * (w * x + y * z);
    const cosr_cosp: f32 = 1.0 - 2.0 * (x * x + y * y);
    const roll: f32 = std.math.atan2(sinr_cosp, cosr_cosp);

    const sinp: f32 = 2.0 * (w * y - z * x);
    const pitch: f32 = if (@abs(sinp) >= 1.0)
        if (sinp < 0.0) -std.math.pi / 2.0 else std.math.pi / 2.0
    else
        std.math.asin(sinp);

    const siny_cosp: f32 = 2.0 * (w * z + x * y);
    const cosy_cosp: f32 = 1.0 - 2.0 * (y * y + z * z);
    const yaw: f32 = std.math.atan2(siny_cosp, cosy_cosp);

    return .{ roll, pitch, yaw };
}

pub fn withinDeadband(err: f64, deadband: f64) f64 {
    if (@abs(err) <= deadband) return 0;
    return err;
}

pub const BoxMetrics2d = struct {
    cx: f64,
    cy: f64,
    height: f64,
};

pub const Ibvs_vector = struct {
    cx: f64,
    cy: f64,
    height: f64,
};

/// Normalized image errors: cx/cy in roughly [-1, 1] from image center; height in [0, 1].
/// `top_left` and `bottom_right` are pixel corners `{x, y}`.
pub fn boxMetrics(
    image_width: u32,
    image_height: u32,
    top_left: [2]u32,
    bottom_right: [2]u32,
) BoxMetrics2d {
    const w = @as(f64, @floatFromInt(image_width));
    const h = @as(f64, @floatFromInt(image_height));
    const center_x = (@as(f64, @floatFromInt(top_left[0])) + @as(f64, @floatFromInt(bottom_right[0]))) * 0.5;
    const center_y = (@as(f64, @floatFromInt(top_left[1])) + @as(f64, @floatFromInt(bottom_right[1]))) * 0.5;
    const cx = (center_x / w - 0.5) * 2.0;
    const cy = (center_y / h - 0.5) * 2.0;
    const height = @as(f64, @floatFromInt(bottom_right[1] - top_left[1])) / h;
    return .{ .cx = cx, .cy = cy, .height = height };
}

// Body-frame control geometry: constrained looks.
pub const identity: Quaternionf = .{ 0, 0, 0, 1 }; // x,y,z,w
pub const Error = error{ InvalidVector, InvalidQuaternion, InvalidAngle, InvalidTolerance };

const vec_eps: f32 = 1e-6;

/// Rotation alpha around arbitrary camera-forward BODY axis.
/// This is only an axis-angle quaternion; it does not align a look direction.
pub fn forwardRotation(forward_body: Vector3f, alpha: f32) Error!Quaternionf {
    const forward_len = length3f(forward_body);
    if (!std.math.isFinite(forward_len) or forward_len <= vec_eps) return error.InvalidVector;
    const f = normalize3f(forward_body);
    if (!std.math.isFinite(alpha)) return error.InvalidAngle;
    const v = f * @as(Vector3f, @splat(std.math.sin(alpha / 2)));
    return .{ v[0], v[1], v[2], std.math.cos(alpha / 2) };
}

pub fn normalizedQuat(q: Quaternionf) Error!Quaternionf {
    const n2 = @reduce(.Add, q * q);
    if (!std.math.isFinite(n2) or n2 <= vec_eps * vec_eps) return error.InvalidQuaternion;
    return normalize4f(q);
}

/// Point `forward_body` at `look_world` using only body X, then Z, then Y, each clamped
/// to `±max_abs`. Heading (Z) is solved first, then nod (X), then twist (Y).
/// A zero limit leaves that axis at `reference_q`.
pub fn lookWithinLimits(forward_body: Vector3f, look_world: Vector3f, reference_q: Quaternionf, max_abs: Vector3f) Error!Quaternionf {
    const axes = [3]Vector3f{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } };
    const limits = [3]f32{ max_abs[0], max_abs[1], max_abs[2] };
    const order = [3]usize{ 2, 0, 1 };
    var q = try normalizedQuat(reference_q);
    for (order) |i| {
        const limit = @abs(limits[i]);
        if (limit == 0) continue;
        const angle = axisAimAngle(axes[i], forward_body, look_world, q) catch |err| switch (err) {
            error.InvalidVector => continue,
            else => |e| return e,
        } orelse continue;
        q = try normalizedQuat(quaternionMul(q, try forwardRotation(axes[i], std.math.clamp(angle, -limit, limit))));
    }
    return q;
}

fn axisAimAngle(axis_body: Vector3f, forward_body: Vector3f, look_world: Vector3f, reference_q: Quaternionf) Error!?f32 {
    const axis_len = length3f(axis_body);
    if (!std.math.isFinite(axis_len) or axis_len <= vec_eps) return error.InvalidVector;
    const axis = normalize3f(axis_body);
    const forward_len = length3f(forward_body);
    if (!std.math.isFinite(forward_len) or forward_len <= vec_eps) return error.InvalidVector;
    const forward = normalize3f(forward_body);
    const look_len = length3f(look_world);
    if (!std.math.isFinite(look_len) or look_len <= vec_eps) return error.InvalidVector;
    const look = normalize3f(look_world);
    const reference = try normalizedQuat(reference_q);
    const f = forward - axis * @as(Vector3f, @splat(dot3f(axis, forward)));
    if (length3f(f) <= vec_eps) return error.InvalidVector;
    const look_body = quaternionRotate(quaternionConjugate(reference), look);
    const l = look_body - axis * @as(Vector3f, @splat(dot3f(axis, look_body)));
    if (length3f(l) <= vec_eps) return null;
    return std.math.atan2(dot3f(axis, cross3f(f, l)), dot3f(f, l));
}
