const std = @import("std");

pub const Vector2f = @Vector(2, f64);
pub const Vector3f = @Vector(3, f64);
pub const Vector6f = @Vector(6, f64);
pub const Quaternionf = @Vector(4, f64);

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

pub inline fn dot2f(a: Vector2f, b: Vector2f) f64 {
    return @reduce(.Add, a * b);
}

pub inline fn length2f(v: Vector2f) f64 {
    return @sqrt(dot2f(v, v));
}

pub inline fn normalize2f(v: Vector2f) Vector2f {
    const len = length2f(v);
    return v / @as(Vector2f, @splat(len));
}

pub inline fn dot3f(a: Vector3f, b: Vector3f) f64 {
    return @reduce(.Add, a * b);
}

/// Body X, Y, Z, roll, pitch, yaw.
pub const interaction_output_len = 6;

pub const InteractionMapError = error{
    InteractionRowCountMismatch,
    InteractionColumnCountMismatch,
};

/// Each interaction row is dotted with `error_vector`. Row count must be [`interaction_output_len`]; every row length must match `error_vector.len`.
pub fn mapInteraction(
    interaction: []const []const f64,
    error_vector: []const f64,
) InteractionMapError![interaction_output_len]f64 {
    if (interaction.len != interaction_output_len)
        return error.InteractionRowCountMismatch;
    var mapped: [interaction_output_len]f64 = undefined;
    for (interaction, &mapped) |row, *out| {
        if (row.len != error_vector.len)
            return error.InteractionColumnCountMismatch;
        var sum: f64 = 0;
        for (row, error_vector) |gain, err| sum += gain * err;
        out.* = sum;
    }
    return mapped;
}

pub inline fn length3f(v: Vector3f) f64 {
    return @sqrt(dot3f(v, v));
}

pub inline fn normalize3f(v: Vector3f) Vector3f {
    const len = length3f(v);
    return v / @as(Vector3f, @splat(len));
}

pub inline fn cross3f(a: Vector3f, b: Vector3f) Vector3f {
    const a_yzx = @shuffle(f64, a, undefined, Vector3f{ 1, 2, 0 });
    const a_zxy = @shuffle(f64, a, undefined, Vector3f{ 2, 0, 1 });
    const b_yzx = @shuffle(f64, b, undefined, Vector3f{ 1, 2, 0 });
    const b_zxy = @shuffle(f64, b, undefined, Vector3f{ 2, 0, 1 });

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
    const s: f64 = if (q[3] < 0) -1 else 1;
    const v: Vector3f = .{ s * q[0], s * q[1], s * q[2] };
    const n = length3f(v);
    if (n < 1e-9) return @as(Vector3f, @splat(2.0)) * v;
    return @as(Vector3f, @splat(2.0 * std.math.atan2(n, s * q[3]) / n)) * v;
}

pub inline fn quaternionToEuler(q: Quaternionf) Vector3f {
    const x, const y, const z, const w = q;

    const sinr_cosp: f64 = 2.0 * (w * x + y * z);
    const cosr_cosp: f64 = 1.0 - 2.0 * (x * x + y * y);
    const roll: f64 = std.math.atan2(sinr_cosp, cosr_cosp);

    const sinp: f64 = 2.0 * (w * y - z * x);
    const pitch: f64 = if (@abs(sinp) >= 1.0)
        if (sinp < 0.0) -std.math.pi / 2.0 else std.math.pi / 2.0
    else
        std.math.asin(sinp);

    const siny_cosp: f64 = 2.0 * (w * z + x * y);
    const cosy_cosp: f64 = 1.0 - 2.0 * (y * y + z * z);
    const yaw: f64 = std.math.atan2(siny_cosp, cosy_cosp);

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


pub const Ibvs_vector =  struct {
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

pub fn tamMul(tam: []const Vector6f, v: Vector6f, out: []f64) []f64 {
    const result = out[0..tam.len];

    for (tam, result) |row, *r| {
        r.* = @reduce(.Add, row * v);
    }

    return result;
}

/// Max thrusters in a TAM buffer. Active rows are the robot's `tam_len`.
pub const max_thrusters = 8;
/// Linear map from 6-DOF command to per-thruster values: t_i = dot(tam[i], input).
/// Clamps to ±`thrustor_saturate`, then divides by `output_scale`.
/// `out` must be at least `tam.len` elements; returns `out[0..tam.len]`.
/// Mixed thruster commands; narrow to f32 only at the hardware / telemetry boundary.
pub fn tamToThrusters(
    tam: []const Vector6f,
    input: Vector6f,
    thrustor_saturate: f64,
    output_scale: f64,
    out: []f64,
) []f64 {
    std.debug.assert(out.len >= tam.len);
    std.debug.assert(output_scale > 0);
    const thruster_values = tamMul(tam, input, out);
    for (thruster_values) |*value| {
        value.* = std.math.clamp(value.*, -thrustor_saturate, thrustor_saturate);
        value.* /= output_scale;
    }
    return thruster_values;
}

// Body-frame control geometry: constrained looks, thrust subspace, and PID errors.
pub const identity: Quaternionf = .{ 0, 0, 0, 1 }; // x,y,z,w
pub const Error = error{ InvalidVector, InvalidQuaternion, InvalidAngle, InvalidTolerance };

const vec_eps: f64 = 1e-6;

/// Rotation alpha around arbitrary camera-forward BODY axis.
/// This is only an axis-angle quaternion; it does not align a look direction.
pub fn forwardRotation(forward_body: Vector3f, alpha: f64) Error!Quaternionf {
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
    const limits = [3]f64{ max_abs[0], max_abs[1], max_abs[2] };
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

fn axisAimAngle(axis_body: Vector3f, forward_body: Vector3f, look_world: Vector3f, reference_q: Quaternionf) Error!?f64 {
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

/// Body directions this vehicle can thrust along. Position commands off these
/// directions are dropped, so an omitted axis (Proteus body X) never moves.
/// Stored as an orthonormal basis of the directions you pass in.
pub const ThrustDirections = struct {
    basis: [3]Vector3f = .{ .{ 0, 0, 0 }, .{ 0, 0, 0 }, .{ 0, 0, 0 } },
    rank: usize = 0,

    /// `directions` are body-frame thrust axes, such as sway `.{0,1,0}` and heave `.{0,0,1}`.
    /// Zero directions are ignored. A direction already covered by an earlier one is ignored
    /// when the leftover fraction of its length is below `distinct_direction_tolerance`.
    /// Use 1e-5 for ordinary f32 axis directions.
    pub fn fromBodyDirections(directions: []const Vector3f, distinct_direction_tolerance: f64) Error!ThrustDirections {
        if (!std.math.isFinite(distinct_direction_tolerance) or distinct_direction_tolerance <= 0 or distinct_direction_tolerance >= 1)
            return error.InvalidTolerance;
        var thrust: ThrustDirections = .{};
        for (directions) |direction| {
            const n = length3f(direction);
            if (!std.math.isFinite(n)) return error.InvalidVector;
            if (n <= vec_eps) continue;
            var v = direction * @as(Vector3f, @splat(1 / n));
            for (0..2) |_| {
                for (thrust.basis[0..thrust.rank]) |b| v -= b * @as(Vector3f, @splat(dot3f(b, v)));
            }
            const r = length3f(v);
            if (r > distinct_direction_tolerance and thrust.rank < 3) {
                thrust.basis[thrust.rank] = v * @as(Vector3f, @splat(1 / r));
                thrust.rank += 1;
            }
        }
        return thrust;
    }
    /// Part of a body-frame vector the thrusters can produce. The rest becomes zero.
    pub fn alongThrust(self: ThrustDirections, body: Vector3f) Vector3f {
        var result: Vector3f = .{ 0, 0, 0 };
        for (self.basis[0..self.rank]) |b| result += b * @as(Vector3f, @splat(dot3f(b, body)));
        return result;
    }

    /// Body axes the TAM actually mixes into thruster force. Each row is one thruster,
    /// columns are Fx, Fy, Fz, Mx, My, Mz. A force column whose energy is below 1e-3 of
    /// the strongest force column is unused, so a zero surge column never commands body X.
    pub fn fromTamLinearForces(rows: []const Vector6f) Error!ThrustDirections {
        return fromColumns(rows, 0);
    }

    /// Body axes the TAM can torque about. Columns Mx, My, Mz, same energy test as `fromTamLinearForces`.
    pub fn fromTamMoments(rows: []const Vector6f) Error!ThrustDirections {
        return fromColumns(rows, 3);
    }

    fn fromColumns(rows: []const Vector6f, comptime first_column: usize) Error!ThrustDirections {
        const relative_tolerance: f64 = 1e-3;
        var energy: [3]f64 = .{ 0, 0, 0 };
        for (rows) |row| {
            inline for (0..3) |axis| {
                const gain = row[first_column + axis];
                if (!std.math.isFinite(gain)) return error.InvalidVector;
                energy[axis] += gain * gain;
            }
        }
        var strongest: f64 = 0;
        for (energy) |e| strongest = @max(strongest, e);
        const axis_directions = [3]Vector3f{
            .{ 1, 0, 0 },
            .{ 0, 1, 0 },
            .{ 0, 0, 1 },
        };
        var directions: [3]Vector3f = undefined;
        var count: usize = 0;
        if (strongest > 0) {
            const cutoff = relative_tolerance * relative_tolerance * strongest;
            for (energy, 0..) |e, axis| {
                if (e > cutoff) {
                    directions[count] = axis_directions[axis];
                    count += 1;
                }
            }
        }
        return fromBodyDirections(directions[0..count], 1e-5);
    }
};

pub const Tilt = struct { axis: Vector3f, angle: f64 };

pub const ForceCoverage = struct {
    force: Vector3f,
    tilt: ?Tilt = null,
};

/// Swing one available thruster onto the part of `force` the map cannot produce.
/// `sideways = F_thruster * tan(angle)`, and `angle` stays inside `rotation_limit`.
/// A request past that is cut. A thruster force near zero cannot buy sideways force,
/// so that part is dropped and no tilt is commanded.
/// Among thrusters that can hold the tilt, the one that keeps the most sideways force wins.
pub fn coverForce(
    force_dirs: ThrustDirections,
    moment_dirs: ThrustDirections,
    force: Vector3f,
    rotation_limit: Vector3f,
    camera_forward: Vector3f,
) ForceCoverage {
    const available = force_dirs.alongThrust(force);
    const missing = force - available;
    const missing_len = length3f(missing);
    if (missing_len <= vec_eps) return .{ .force = force };

    const Candidate = struct {
        axis: Vector3f,
        angle: f64,
        force: Vector3f,
        delivered: f64,
        alignment: f64,
    };
    var best: ?Candidate = null;
    const half_pi = std.math.pi / 2.0;
    const missing_hat = missing / @as(Vector3f, @splat(missing_len));
    for (force_dirs.basis[0..force_dirs.rank]) |thrust| {
        const axis_raw = cross3f(thrust, missing);
        const axis_len = length3f(axis_raw);
        if (axis_len <= vec_eps) continue;
        const axis = axis_raw / @as(Vector3f, @splat(axis_len));
        const held = moment_dirs.alongThrust(axis);
        if (length3f(axis - held) > 0.25) continue;
        var room: f64 = std.math.inf(f64);
        inline for (0..3) |i| {
            const component = @abs(axis[i]);
            if (component > 1e-4) room = @min(room, @abs(rotation_limit[i]) / component);
        }
        const theta_max = @min(room, half_pi - 0.05);
        if (!(theta_max > 1e-4)) continue;
        const along = dot3f(force, thrust);
        if (@abs(along) <= 1e-4) continue;
        const capacity = @abs(along) * @tan(theta_max);
        if (!std.math.isFinite(capacity) or capacity <= 1e-4) continue;
        const clamped = @min(missing_len, capacity);
        if (clamped <= 1e-4) continue;
        var angle = std.math.atan2(clamped, along);
        if (angle > half_pi) angle -= std.math.pi;
        if (angle < -half_pi) angle += std.math.pi;
        angle = std.math.clamp(angle, -theta_max, theta_max);
        if (@abs(angle) <= 1e-4) continue;
        const reshaped = available + missing_hat * @as(Vector3f, @splat(clamped));
        const alignment = @abs(dot3f(axis, camera_forward));
        const take = if (best) |chosen|
            clamped > chosen.delivered + 1e-3 or (@abs(clamped - chosen.delivered) <= 1e-3 and alignment > chosen.alignment)
        else
            true;
        if (take) best = .{
            .axis = axis,
            .angle = angle,
            .force = reshaped,
            .delivered = clamped,
            .alignment = alignment,
        };
    }
    const chosen = best orelse return .{ .force = available };
    return .{ .force = chosen.force, .tilt = .{ .axis = chosen.axis, .angle = chosen.angle } };
}
