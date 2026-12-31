//! The lanes of a block are triangles of one hull, including for a single robot.
const std = @import("std");
const math = @import("../math.zig");
const abi = @import("Abi.zig");
const Vec = math.Vector3f;
const width = std.simd.suggestVectorLength(f32) orelse 1;
const Lane = @Vector(width, f32);
const Triple = [3]Lane;
const zeros: Lane = @splat(0);
const Coordinates = [3][width]f32;
pub const simd_width = width;
pub const Block = struct {
    center: Coordinates = @splat(@splat(0)),
    area_normal: Coordinates = @splat(@splat(0)),
};

pub fn blockCount(triangle_count: usize) usize {
    return (triangle_count + simd_width - 1) / simd_width;
}

pub const Hull = struct {
    blocks: []const Block = &.{},
    radius: f32 = 0,

    pub fn init(allocator: std.mem.Allocator, vertices: []const abi.compile.Vec3f) !Hull {
        if (vertices.len % 3 != 0) return error.InvalidHull;
        const blocks = try allocator.alloc(Block, blockCount(vertices.len / 3));
        return initBlocks(blocks, vertices);
    }

    pub fn initBlocks(blocks: []Block, vertices: []const abi.compile.Vec3f) Hull {
        @memset(blocks, .{});
        const count = vertices.len / 3;
        var max_sq: f32 = 0;
        for (0..count) |i| {
            const a = expand(vertices[i * 3]);
            const b = expand(vertices[i * 3 + 1]);
            const c = expand(vertices[i * 3 + 2]);
            max_sq = @max(max_sq, math.dot3f(a, a), math.dot3f(b, b), math.dot3f(c, c));
            const center = (a + b + c) * @as(Vec, @splat(1.0 / 3.0));
            const normal = math.cross3f(b - a, c - a);
            const block = &blocks[i / width];
            inline for (0..3) |axis| {
                block.center[axis][i % width] = center[axis];
                block.area_normal[axis][i % width] = normal[axis];
            }
        }
        return .{ .blocks = blocks, .radius = @sqrt(max_sq) };
    }

    pub fn deinit(self: Hull, allocator: std.mem.Allocator) void {
        allocator.free(self.blocks);
    }

    /// Only a hull that might intersect the waterline needs exact vertex extrema.
    pub fn immersion(self: Hull, pose: math.Pose, vertices: []const abi.compile.Vec3f) Extent {
        if (vertices.len == 0) return .{};
        const z = pose.pos[2];
        // The serialized quaternion may differ slightly from unit length.
        const q2 = @reduce(.Add, pose.quat * pose.quat);
        const bound = self.radius * (@max(1, 2 * q2 - 1) + 1e-6);
        if (@abs(z) > bound) return .{ .lo = z - bound, .hi = z + bound };
        var extent: Extent = .{};
        for (vertices) |vertex| {
            const depth = z + math.quaternionRotate(pose.quat, expand(vertex))[2];
            extent.lo = @min(extent.lo, depth);
            extent.hi = @max(extent.hi, depth);
        }
        return extent;
    }

    pub fn drag(self: Hull, pose: math.Pose, body: abi.runtime.BodyState, current: Vec, surface: bool) Drag {
        const r = rotationColumns(pose.quat);
        // A cross product transforms with the cofactor matrix. Using the
        // rotation directly assumes an exactly unit quaternion after f32 storage.
        const cof = [3]Vec{ math.cross3f(r[1], r[2]), math.cross3f(r[2], r[0]), math.cross3f(r[0], r[1]) };
        const omega = broadcast(body.angular_vel);
        const linear = broadcast(body.linear_vel);
        const com = broadcast(body.com);
        var pressure: Accumulator = .{};
        var skin: Accumulator = .{};
        for (self.blocks) |*block| {
            const center = add(broadcast(pose.pos), transform(r, block.center));
            const area_normal = transform(cof, block.area_normal);
            const twice = @sqrt(dot(area_normal, area_normal));
            var valid = twice >= @as(Lane, @splat(1e-6));
            if (surface) valid = @select(bool, center[2] > zeros, valid, @as(@Vector(width, bool), @splat(false)));
            // Zero-area padding and dry or degenerate triangles contribute nothing.
            const area = @select(f32, valid, twice * @as(Lane, @splat(0.5)), zeros);
            const one: Lane = @splat(1);
            const normal = mul(area_normal, one / @select(f32, valid, twice, one));
            const arm = sub(center, com);
            const relative = sub(broadcast(current), add(linear, cross(omega, arm)));
            const vn = dot(relative, normal);
            const scale = @select(f32, vn < @as(Lane, @splat(-1e-6)), -vn, zeros);
            pressure.addForce(arm, mul(relative, @sqrt(dot(relative, relative)) * scale * area));
            const tangent = sub(relative, mul(normal, vn));
            skin.addForce(arm, mul(tangent, @select(f32, dot(tangent, tangent) > @as(Lane, @splat(1e-6)), area, zeros)));
        }
        return .{
            .pressure_linear = sum(pressure.force),
            .pressure_angular = sum(pressure.torque),
            .skin_linear = sum(skin.force),
            .skin_angular = sum(skin.torque),
        };
    }
};

pub const Extent = struct { lo: f32 = std.math.inf(f32), hi: f32 = -std.math.inf(f32) };
pub const Drag = struct { pressure_linear: Vec, pressure_angular: Vec, skin_linear: Vec, skin_angular: Vec };
const Accumulator = struct {
    force: Triple = @splat(zeros),
    torque: Triple = @splat(zeros),
    inline fn addForce(self: *Accumulator, arm: Triple, f: Triple) void {
        self.force = add(self.force, f);
        self.torque = add(self.torque, cross(arm, f));
    }
};

inline fn expand(v: abi.compile.Vec3f) Vec {
    return .{ v[0], v[1], v[2] };
}
inline fn rotationColumns(q: math.Quaternionf) [3]Vec {
    return .{ math.quaternionRotate(q, .{ 1, 0, 0 }), math.quaternionRotate(q, .{ 0, 1, 0 }), math.quaternionRotate(q, .{ 0, 0, 1 }) };
}
inline fn transform(columns: [3]Vec, coordinates: Coordinates) Triple {
    const v: Triple = .{ coordinates[0], coordinates[1], coordinates[2] };
    var result: Triple = undefined;
    inline for (0..3) |i| result[i] = v[0] * @as(Lane, @splat(columns[0][i])) + v[1] * @as(Lane, @splat(columns[1][i])) + v[2] * @as(Lane, @splat(columns[2][i]));
    return result;
}
inline fn broadcast(v: Vec) Triple {
    return .{ @splat(v[0]), @splat(v[1]), @splat(v[2]) };
}
inline fn add(a: Triple, b: Triple) Triple {
    return .{ a[0] + b[0], a[1] + b[1], a[2] + b[2] };
}
inline fn sub(a: Triple, b: Triple) Triple {
    return .{ a[0] - b[0], a[1] - b[1], a[2] - b[2] };
}
inline fn mul(v: Triple, k: Lane) Triple {
    return .{ v[0] * k, v[1] * k, v[2] * k };
}
inline fn dot(a: Triple, b: Triple) Lane {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
inline fn cross(a: Triple, b: Triple) Triple {
    return .{ a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
}
inline fn sum(v: Triple) Vec {
    return .{ @reduce(.Add, v[0]), @reduce(.Add, v[1]), @reduce(.Add, v[2]) };
}

// Independent world-space calculation for testing the precomputed geometry.
fn referenceDrag(vertices: []const abi.compile.Vec3f, pose: math.Pose, body: abi.runtime.BodyState, current: Vec) Drag {
    var result: Drag = std.mem.zeroes(Drag);
    var i: usize = 0;
    while (i < vertices.len) : (i += 3) {
        const a = pose.pos + math.quaternionRotate(pose.quat, expand(vertices[i]));
        const b = pose.pos + math.quaternionRotate(pose.quat, expand(vertices[i + 1]));
        const c = pose.pos + math.quaternionRotate(pose.quat, expand(vertices[i + 2]));
        const center = (a + b + c) * @as(Vec, @splat(1.0 / 3.0));
        const n = math.cross3f(b - a, c - a);
        const twice = math.length3f(n);
        if (twice < 1e-6 or center[2] <= 0) continue;
        const normal = n * @as(Vec, @splat(1 / twice));
        const arm = center - body.com;
        const v = current - (body.linear_vel + math.cross3f(body.angular_vel, arm));
        const vn = math.dot3f(v, normal);
        if (vn < -1e-6) {
            const f = v * @as(Vec, @splat(math.length3f(v) * -vn * 0.5 * twice));
            result.pressure_linear += f;
            result.pressure_angular += math.cross3f(arm, f);
        }
        const tangent = v - normal * @as(Vec, @splat(vn));
        if (math.dot3f(tangent, tangent) > 1e-6) {
            const f = tangent * @as(Vec, @splat(0.5 * twice));
            result.skin_linear += f;
            result.skin_angular += math.cross3f(arm, f);
        }
    }
    return result;
}

test "hull drag matches scalar triangles at the surface and underwater, with padding and degenerate faces" {
    const vertices = [_]abi.compile.Vec3f{
        .{ 0, 0, 1 },  .{ 1, 0, 1 },  .{ 0, 1, 1 },
        .{ 0, 0, -1 }, .{ 1, 0, -1 }, .{ 0, 1, -1 },
        .{ 0, 0, 0 },  .{ 1, 0, 0 },  .{ 2, 0, 0 },
        .{ 0, 0, 1 },  .{ 0, 1, 1 },  .{ 0, 1, 0 },
        .{ 1, 0, 0 },  .{ 1, 0, 1 },  .{ 0, 0, 1 },
    };
    const hull = try Hull.init(std.testing.allocator, &vertices);
    defer hull.deinit(std.testing.allocator);
    try std.testing.expectError(error.InvalidHull, Hull.init(std.testing.allocator, vertices[0..2]));
    const body = abi.runtime.BodyState{ .id = 1, .pose_pos = @splat(0), .pose_quat = .{ 0, 0, 0, 1 }, .com = .{ 0.1, 0.2, 0.3 }, .linear_vel = .{ 0.3, 0.8, 2.1 }, .angular_vel = .{ 0.02, -0.4, 0.2 } };
    const current: Vec = .{ 0.05, 0.12, -0.3 };
    for ([_]f32{ -3, 0, 0.5, 3 }) |z| {
        const pose = math.Pose{ .pos = .{ 0, 0, z }, .quat = .{ 0, 0.70710677, 0, 0.70710677 } };
        const extent = hull.immersion(pose, &vertices);
        if (z == 0) {
            try std.testing.expectApproxEqAbs(-2.0, extent.lo, 1e-6);
            try std.testing.expectApproxEqAbs(0.0, extent.hi, 1e-6);
        }
        if (z == 3) try std.testing.expect(extent.lo > 0);
        if (z == -3) try std.testing.expect(extent.hi < 0);
        const actual = hull.drag(pose, body, current, extent.lo <= 0);
        const expected = referenceDrag(&vertices, pose, body, current);
        inline for (@typeInfo(Drag).@"struct".field_names) |name| {
            inline for (0..3) |axis| try std.testing.expectApproxEqAbs(@field(expected, name)[axis], @field(actual, name)[axis], 1e-5);
        }
    }
}
