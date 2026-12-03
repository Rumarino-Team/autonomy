const std = @import("std");
const sim = @import("support.zig");
const math = @import("../math.zig");
const Scene = @import("Scene.zig");
const Session = @import("Session.zig");
const abi = @import("Abi.zig");
const runtime = abi.runtime;
const compile = abi.compile;
const State = @This();

fn extend(lo: *runtime.Vec3, hi: *runtime.Vec3, p: runtime.Vec3) void {
    inline for (0..3) |k| {
        lo[k] = @min(lo[k], p[k]);
        hi[k] = @max(hi[k], p[k]);
    }
}

fn objectBounds(slot: compile.BodySlot, lo: *runtime.Vec3, hi: *runtime.Vec3) void {
    @setFloatMode(.strict);
    lo.* = @splat(std.math.inf(f64));
    hi.* = @splat(-std.math.inf(f64));
    const collider_head = slot.body().collider_children;
    const count: usize = @intCast(collider_head.count);
    for (0..count) |ki| {
        const c = compile.childAt(compile.Collider, slot.colliders, slot.link_head_references, collider_head, ki);
        const pose: runtime.Pose = .{ .pos = sim.fromAbi3(c.pos), .quat = sim.fromAbi4(c.quat) };
        const shape: runtime.Shape = switch (c.shape) {
            .box => .box,
            .sphere => .sphere,
            .cylinder => .cylinder,
            .mesh => .{ .mesh = .{
                .positions = compile.rna.vec3s(slot.positions, c.vertex_start, c.vertex_count),
                .triangles = compile.rna.triangles(slot.triangle_indices, c.triangle_start, c.triangle_count),
            } },
        };
        switch (shape) {
            .mesh => |mesh| {
                for (mesh.positions) |position| extend(lo, hi, sim.posePoint(pose, sim.fromAbi3(position)));
            },
            else => {
                var size = sim.fromAbi3(c.size);
                if (shape == .sphere) size = .{ size[0], size[0], size[0] };
                if (shape == .cylinder) size[1] = size[0];
                var k: u32 = 0;
                while (k < 8) : (k += 1) {
                    extend(lo, hi, sim.posePoint(pose, .{
                        if (k & 1 != 0) size[0] else -size[0],
                        if (k & 2 != 0) size[1] else -size[1],
                        if (k & 4 != 0) size[2] else -size[2],
                    }));
                }
            },
        }
    }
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
    scene: *const Scene,
    sensor: *const compile.Sensor,
    camera: runtime.Camera,
    bodies: []const runtime.BodyState,
    objects: []runtime.Detection,
    mount: runtime.Pose,
) []const runtime.Detection {
    @setFloatMode(.strict);
    var count: usize = 0;
    const inverse = math.quaternionConjugate(mount.quat);
    const sensor_body = compile.sceneBodyIndex(scene.robot_catalog.column("link_head_references"), sensor.scene_bodies);
    for (scene.objects, bodies, 0..) |slot, body, index| {
        const e = slot.body();
        if (e.tracked == 0 or index == sensor_body) continue;
        var lo: runtime.Vec3 = undefined;
        var hi: runtime.Vec3 = undefined;
        objectBounds(slot, &lo, &hi);
        var observation: runtime.Detection = .{
            .id = e.id,
            .cls = e.cls,
            .pose = blk2: {
                const pose = sim.bodyPose(body);
                break :blk2 .{ .pos = sim.posePoint(pose, (lo + hi) * @as(runtime.Vec3, @splat(0.5))), .quat = pose.quat };
            },
            .size = hi - lo,
        };
        var corners: [8]runtime.Vec3 = undefined;
        var k: u32 = 0;
        while (k < 8) : (k += 1) {
            corners[k] = math.quaternionRotate(inverse, sim.posePoint(sim.bodyPose(body), .{
                if (k & 1 != 0) hi[0] else lo[0],
                if (k & 2 != 0) hi[1] else lo[1],
                if (k & 4 != 0) hi[2] else lo[2],
            }) - mount.pos);
        }
        if (project(camera, corners, &observation)) {
            objects[count] = observation;
            count += 1;
        }
    }
    return objects[0..count];
}

samples: []runtime.SensorSample,
detections: []runtime.Detection,
observation: runtime.Observation = .{},

pub fn init(allocator: std.mem.Allocator, scene: *const Scene) !State {
    const samples = try allocator.alloc(runtime.SensorSample, scene.sensor_len);
    errdefer allocator.free(samples);
    @memset(samples, .{});
    return .{
        .samples = samples,
        .detections = try allocator.alloc(runtime.Detection, scene.sensor_len * scene.objects.len),
    };
}

pub fn deinit(self: *State, allocator: std.mem.Allocator) void {
    allocator.free(self.detections);
    allocator.free(self.samples);
    self.* = undefined;
}

fn assemble(self: *State, scene: *const Scene) void {
    var out: runtime.Observation = .{};
    const robot = scene.robot();
    const robot_entity = robot.robot();
    const tracking_index = if (scene.routing.get(.pose)) |ref| @backingInt(ref) else null;
    const tracking = if (tracking_index) |index| self.samples[index].value else null;
    if (tracking) |value| {
        const tracking_sensor = compile.childAt(compile.Sensor, scene.robot_catalog.column("sensors"), scene.robot_catalog.column("link_head_references"), robot_entity.sensor_children, tracking_index.?);
        const mount: runtime.Pose = .{ .pos = sim.fromAbi3(tracking_sensor.pos), .quat = sim.fromAbi4(tracking_sensor.quat) };
        out.body.quat = math.quaternionMul(value.pose.pose.quat, math.quaternionConjugate(mount.quat));
        out.attitude_axes = value.pose.axes.attitude_axes;
    }
    if (scene.routing.get(.imu)) |ref| if (self.samples[@backingInt(ref)].value) |value| {
        const s = compile.childAt(compile.Sensor, scene.robot_catalog.column("sensors"), scene.robot_catalog.column("link_head_references"), robot_entity.sensor_children, @intCast(@backingInt(ref)));
        const mount: runtime.Pose = .{ .pos = sim.fromAbi3(s.pos), .quat = sim.fromAbi4(s.quat) };
        out.imu = math.quaternionMul(value.imu.orientation, math.quaternionConjugate(mount.quat));
        out.gyro = math.quaternionRotate(mount.quat, value.imu.gyro);
        out.accel = math.quaternionRotate(mount.quat, value.imu.accel);
        if (out.attitude_axes != 7) {
            out.body.quat = out.imu;
            out.attitude_axes = 7;
        }
    };
    if (tracking) |value| {
        const s = compile.childAt(compile.Sensor, scene.robot_catalog.column("sensors"), scene.robot_catalog.column("link_head_references"), robot_entity.sensor_children, tracking_index.?);
        const mount: runtime.Pose = .{ .pos = sim.fromAbi3(s.pos), .quat = sim.fromAbi4(s.quat) };
        if (out.attitude_axes == 7 or math.length3f(mount.pos) == 0) {
            out.body.pos = value.pose.pose.pos - math.quaternionRotate(out.body.quat, mount.pos);
            out.position_axes = value.pose.axes.position_axes;
        }
    }
    if (scene.routing.get(.pressure)) |ref| if (self.samples[@backingInt(ref)].value) |value| {
        const s = compile.childAt(compile.Sensor, scene.robot_catalog.column("sensors"), scene.robot_catalog.column("link_head_references"), robot_entity.sensor_children, @intCast(@backingInt(ref)));
        const mount: runtime.Pose = .{ .pos = sim.fromAbi3(s.pos), .quat = sim.fromAbi4(s.quat) };
        out.depth = value.pressure;
        out.depth_ok = true;
        if (out.position_axes & 4 == 0 and (out.attitude_axes == 7 or math.length3f(mount.pos) == 0)) {
            out.body.pos[2] = @floatCast(out.depth - math.quaternionRotate(out.body.quat, mount.pos)[2]);
            out.position_axes |= 4;
        }
    };
    if (scene.routing.get(.camera)) |ref| {
        const index = @backingInt(ref);
        const record = compile.childAt(compile.Sensor, scene.robot_catalog.column("sensors"), scene.robot_catalog.column("link_head_references"), robot_entity.sensor_children, index);
        const camera = cameraFrom(record);
        out.image_width = camera.width;
        out.image_height = camera.height;
        if (self.samples[index].value) |value| {
            out.camera = value.camera.pose;
            out.objects = value.camera.objects;
        }
    }
    self.observation = out;
}

pub fn sample(session: *Session) void {
    const self = &session.sensors;
    const scene = &session.scene;
    const bodies = session.backend.states;
    const previous_linear = session.previous_linear;
    const previous_angular = session.previous_angular;
    const tick = session.tick;
    const dt = scene.settings.timestep();
    const robot = scene.robot();
    const robot_entity = robot.robot();
    for (0..scene.sensor_len) |index| {
        const record = compile.childAt(compile.Sensor, scene.robot_catalog.column("sensors"), scene.robot_catalog.column("link_head_references"), robot_entity.sensor_children, index);
        const reading = &self.samples[index];
        if (tick != 0 and tick % record.period_ticks != 0) continue;
        reading.* = .{ .tick = tick };
        if (record.enabled == 0) continue;

        const body_index = compile.sceneBodyIndex(scene.robot_catalog.column("link_head_references"), record.scene_bodies);
        const body = bodies[body_index];
        const mount = sim.poseCompose(sim.bodyPose(body), .{ .pos = sim.fromAbi3(record.pos), .quat = sim.fromAbi4(record.quat) });
        reading.value = switch (record.kind) {
            .pose => .{ .pose = .{
                .pose = mount,
                .axes = .{ .position_axes = @intCast(record.position_axes), .attitude_axes = @intCast(record.attitude_axes) },
            } },
            .imu => blk: {
                const arm = mount.pos - sim.fromAbi3(body.com);
                const alpha = (sim.fromAbi3(body.angular_vel) - sim.fromAbi3(previous_angular[body_index])) * @as(runtime.Vec3, @splat(1 / dt));
                const acceleration = (sim.fromAbi3(body.linear_vel) - sim.fromAbi3(previous_linear[body_index])) * @as(runtime.Vec3, @splat(1 / dt)) +
                    math.cross3f(alpha, arm) +
                    math.cross3f(sim.fromAbi3(body.angular_vel), math.cross3f(sim.fromAbi3(body.angular_vel), arm));
                break :blk .{ .imu = .{
                    .orientation = mount.quat,
                    .gyro = math.quaternionRotate(math.quaternionConjugate(mount.quat), sim.fromAbi3(body.angular_vel)),
                    .accel = math.quaternionRotate(math.quaternionConjugate(mount.quat), acceleration - scene.settings.gravity),
                } };
            },
            .pressure => .{ .pressure = mount.pos[2] },
            .camera => .{ .camera = .{
                .pose = mount,
                .objects = cameraSample(scene, record, cameraFrom(record), bodies, self.detections[index * bodies.len ..][0..bodies.len], mount),
            } },
        };
    }
    self.assemble(scene);
}