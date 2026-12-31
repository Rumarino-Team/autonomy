//! Simulated drivers: MuJoCo sensor samples for the simulation runtime.
const std = @import("std");
const math = @import("../math.zig");
const context = @import("../Context.zig");
const sensor_types = @import("sensors.zig");
const SimulationWorld = @import("SimulationWorld.zig");
const SimSession = SimulationWorld.SimulationRuntime;
const abi = @import("Abi.zig");
const runtime = abi.runtime;
const compile = abi.compile;
const Sensor = sensor_types.SimulatedSensorContext;

const default_pose = runtime.Pose{ .pos = @splat(0), .quat = .{ 0, 0, 0, 1 } };

pub const SensorKind = enum(u32) { pose, imu, pressure, camera };
pub const AxisMask = u3;
pub const Tracking = struct { position_axes: AxisMask, attitude_axes: AxisMask };
pub const Camera = struct {
    width: u32,
    height: u32,
    horizontal_fov: f64,
    near_range: f64,
    far_range: f64,
};
pub const SensorIndex = enum(usize) { _ };
pub const Routing = std.EnumArray(SensorKind, ?SensorIndex);
pub const Detection = struct {
    id: u32,
    cls: u32,
    pose: runtime.Pose,
    size: runtime.Vec3,
    x0: u32 = 0,
    y0: u32 = 0,
    x1: u32 = 0,
    y1: u32 = 0,
};
pub const Imu = struct { orientation: runtime.Quat, gyro: runtime.Vec3, accel: runtime.Vec3 };
pub const SensorSample = struct {
    tick: u64 = 0,
    value: ?union(SensorKind) {
        pose: struct { pose: runtime.Pose, axes: Tracking },
        imu: Imu,
        pressure: f32,
        camera: struct { pose: runtime.Pose, objects: []const Detection },
    } = null,
};
pub const Observation = struct {
    body: runtime.Pose = default_pose,
    position_axes: AxisMask = 0,
    attitude_axes: AxisMask = 0,
    image_width: u32 = 0,
    image_height: u32 = 0,
    camera: runtime.Pose = default_pose,
    imu: runtime.Quat = .{ 0, 0, 0, 1 },
    gyro: runtime.Vec3 = @splat(0),
    accel: runtime.Vec3 = @splat(0),
    depth: f32 = 0,
    depth_ok: bool = false,
    objects: []const Detection = &.{},
};

pub const sensors = struct {
    pub fn captureSimulation(sim: *sensor_types.SensorSimulatedData, world: *const SimSession) !void {
        if (!world.live) return error.SimulationNotInitialized;
        if (sim.samples.len != world.compiled.sensor_len) return error.SensorScratchMissing;

        const samples = sim.samples;
        const detections = sim.detections;
        sim.timestamp_ns = 0;
        sim.image_width = 0;
        sim.image_height = 0;
        sim.accel = @splat(0);
        sim.gyro = @splat(0);
        sim.imu_quat = .{ 0, 0, 0, 1 };
        sim.linear_velocity = @splat(0);
        sim.tick_duration = 0;
        sim.pressure_depth = 0;
        sim.pressure_depth_ok = false;
        sim.ground_truth = .{};
        sim.samples = samples;
        sim.detections = detections;

        const obs = try sampleWorld(sim, world);
        sim.timestamp_ns = SimulationWorld.timestamp(world);
        sim.image_width = obs.image_width;
        sim.image_height = obs.image_height;
        sim.accel = obs.accel;
        sim.gyro = obs.gyro;
        sim.imu_quat = obs.imu;
        sim.pressure_depth = obs.depth;
        sim.pressure_depth_ok = obs.depth_ok;
        sim.ground_truth.active = true;
        sim.ground_truth.camera_pose = obs.body;
        sim.ground_truth.position_ok = .{
            obs.position_axes & 1 != 0,
            obs.position_axes & 2 != 0,
            obs.position_axes & 4 != 0,
        };
        sim.ground_truth.attitude_ok = .{
            obs.attitude_axes & 1 != 0,
            obs.attitude_axes & 2 != 0,
            obs.attitude_axes & 4 != 0,
        };
        for (obs.objects[0..@min(obs.objects.len, context.max_objects)], 0..) |object, i| {
            if (object.cls > 255) return error.InvalidObjectClass;
            sim.ground_truth.objects[i] = .{
                .bbox = .{ .pose = object.pose, .size = object.size },
                .top_left = .{ .x = object.x0, .y = object.y0 },
                .bottom_right = .{ .x = object.x1, .y = object.y1 },
                .id = object.id,
                .cls = @intCast(object.cls),
            };
            sim.ground_truth.objects_len += 1;
        }
        sim.tick_duration = SimulationWorld.tickDuration(world);
        sim.linear_velocity = world.states[0].linear_vel;
    }

    fn initSimulation(sim: *sensor_types.SensorSimulatedData, world: *const SimSession) !void {
        if (!world.live) return error.SimulationNotInitialized;
        sim.samples = try world.allocator.alloc(SensorSample, world.compiled.sensor_len);
        errdefer world.allocator.free(sim.samples);
        sim.detections = try world.allocator.alloc(Detection, world.compiled.sensor_len * world.compiled.objects.len);
        @memset(sim.samples, .{});
    }

    fn deinitSimulation(sim: *sensor_types.SensorSimulatedData, allocator: std.mem.Allocator) void {
        if (sim.detections.len != 0) allocator.free(sim.detections);
        if (sim.samples.len != 0) allocator.free(sim.samples);
        sim.samples = &.{};
        sim.detections = &.{};
    }

    /// Samples every due robot sensor from `world`, then assembles the body-frame observation.
    fn sampleWorld(sim: *sensor_types.SensorSimulatedData, world: *const SimSession) !Observation {
        const bodies = world.states[0..];
        const previous_linear = world.previous_linear[0..];
        const previous_angular = world.previous_angular[0..];
        const tick = world.tick;
        const dt = timestep(world);
        const compiled = world.compiled;
        const robot_entity = compiled.objects[0].robot();
        const sensor_column = compiled.robot_catalog.column("sensors");
        const links = compiled.robot_catalog.column("link_head_references");
        var routing = Routing.initFill(null);
        for (0..compiled.sensor_len) |index| {
            const record = compile.childAt(compile.Sensor, sensor_column, links, robot_entity.sensor_children, index);
            const kind: SensorKind = @fromBackingInt(@intCast(@backingInt(record.kind)));
            routing.set(kind, @fromBackingInt(@intCast(index)));
            const reading = &sim.samples[index];
            if (tick != 0 and tick % record.period_ticks != 0) continue;
            reading.* = .{ .tick = tick };
            if (record.enabled == 0) continue;

            const body_index = compile.sceneBodyIndex(links, record.scene_bodies);
            const body = bodies[body_index];
            const mount = SimulationWorld.poseCompose(SimulationWorld.bodyPose(body), .{ .pos = SimulationWorld.vec3(record.pos), .quat = SimulationWorld.quat4(record.quat) });
            reading.value = switch (record.kind) {
                .pose => .{ .pose = .{
                    .pose = mount,
                    .axes = .{ .position_axes = @intCast(record.position_axes), .attitude_axes = @intCast(record.attitude_axes) },
                } },
                .imu => blk: {
                    const arm = mount.pos - body.com;
                    const inv_dt: runtime.Vec3 = @splat(@as(f32, @floatCast(1 / dt)));
                    const alpha = (body.angular_vel - previous_angular[body_index]) * inv_dt;
                    const acceleration = (body.linear_vel - previous_linear[body_index]) * inv_dt +
                        math.cross3f(alpha, arm) +
                        math.cross3f(body.angular_vel, math.cross3f(body.angular_vel, arm));
                    break :blk .{ .imu = .{
                        .orientation = mount.quat,
                        .gyro = math.quaternionRotate(math.quaternionConjugate(mount.quat), body.angular_vel),
                        .accel = math.quaternionRotate(math.quaternionConjugate(mount.quat), acceleration - compiled.gravity),
                    } };
                },
                .pressure => .{ .pressure = mount.pos[2] },
                .camera => .{ .camera = .{
                    .pose = mount,
                    .objects = cameraSample(world, record, cameraFrom(record), bodies, sim.detections, mount),
                } },
            };
        }

        var out: Observation = .{};
        const tracking_index = if (routing.get(.pose)) |ref| @backingInt(ref) else null;
        const tracking = if (tracking_index) |index| sim.samples[index].value else null;
        if (tracking) |value| {
            const tracking_sensor = compile.childAt(compile.Sensor, sensor_column, links, robot_entity.sensor_children, tracking_index.?);
            const mount: runtime.Pose = .{ .pos = SimulationWorld.vec3(tracking_sensor.pos), .quat = SimulationWorld.quat4(tracking_sensor.quat) };
            out.body.quat = math.quaternionMul(value.pose.pose.quat, math.quaternionConjugate(mount.quat));
            out.attitude_axes = value.pose.axes.attitude_axes;
        }
        if (routing.get(.imu)) |ref| if (sim.samples[@backingInt(ref)].value) |value| {
            const s = compile.childAt(compile.Sensor, sensor_column, links, robot_entity.sensor_children, @intCast(@backingInt(ref)));
            const mount: runtime.Pose = .{ .pos = SimulationWorld.vec3(s.pos), .quat = SimulationWorld.quat4(s.quat) };
            out.imu = math.quaternionMul(value.imu.orientation, math.quaternionConjugate(mount.quat));
            out.gyro = math.quaternionRotate(mount.quat, value.imu.gyro);
            out.accel = math.quaternionRotate(mount.quat, value.imu.accel);
            if (out.attitude_axes != 7) {
                out.body.quat = out.imu;
                out.attitude_axes = 7;
            }
        };
        if (tracking) |value| {
            const s = compile.childAt(compile.Sensor, sensor_column, links, robot_entity.sensor_children, tracking_index.?);
            const mount: runtime.Pose = .{ .pos = SimulationWorld.vec3(s.pos), .quat = SimulationWorld.quat4(s.quat) };
            if (out.attitude_axes == 7 or math.length3f(mount.pos) == 0) {
                out.body.pos = value.pose.pose.pos - math.quaternionRotate(out.body.quat, mount.pos);
                out.position_axes = value.pose.axes.position_axes;
            }
        }
        if (routing.get(.pressure)) |ref| if (sim.samples[@backingInt(ref)].value) |value| {
            const s = compile.childAt(compile.Sensor, sensor_column, links, robot_entity.sensor_children, @intCast(@backingInt(ref)));
            const mount: runtime.Pose = .{ .pos = SimulationWorld.vec3(s.pos), .quat = SimulationWorld.quat4(s.quat) };
            out.depth = value.pressure;
            out.depth_ok = true;
            if (out.position_axes & 4 == 0 and (out.attitude_axes == 7 or math.length3f(mount.pos) == 0)) {
                out.body.pos[2] = out.depth - math.quaternionRotate(out.body.quat, mount.pos)[2];
                out.position_axes |= 4;
            }
        };
        if (routing.get(.camera)) |ref| {
            const index = @backingInt(ref);
            const record = compile.childAt(compile.Sensor, sensor_column, links, robot_entity.sensor_children, index);
            const camera = cameraFrom(record);
            out.image_width = camera.width;
            out.image_height = camera.height;
            if (sim.samples[index].value) |value| {
                out.camera = value.camera.pose;
                out.objects = value.camera.objects;
            }
        }
        return out;
    }

    fn cameraFrom(record: *const compile.Sensor) Camera {
        return .{
            .width = record.width,
            .height = record.height,
            .horizontal_fov = record.horizontal_fov,
            .near_range = record.near_range,
            .far_range = record.far_range,
        };
    }

    fn project(camera: Camera, corners: [8]runtime.Vec3, out: *Detection) bool {
        @setFloatMode(.strict);
        var x0: f32 = std.math.inf(f32);
        var y0: f32 = std.math.inf(f32);
        var x1: f32 = -std.math.inf(f32);
        var y1: f32 = -std.math.inf(f32);
        const focal = @as(f32, @floatFromInt(camera.width)) * 0.5 / @tan(@as(f32, @floatCast(camera.horizontal_fov)) * std.math.pi / 360);
        const near_range: f32 = @floatCast(camera.near_range);
        const far_range: f32 = @floatCast(camera.far_range);
        const extendPixel = struct {
            fn apply(px0: *f32, py0: *f32, px1: *f32, py1: *f32, cam: Camera, f: f32, p: runtime.Vec3) void {
                const x = @as(f32, @floatFromInt(cam.width)) * 0.5 + f * p[0] / p[2];
                const y = @as(f32, @floatFromInt(cam.height)) * 0.5 + f * p[1] / p[2];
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
                var first: f32 = 0;
                var last: f32 = 1;
                if (@abs(delta[2]) < 1e-7) {
                    if (p[2] < near_range or p[2] > far_range) continue;
                } else {
                    var near = (near_range - p[2]) / delta[2];
                    var far = (far_range - p[2]) / delta[2];
                    if (near > far) std.mem.swap(f32, &near, &far);
                    first = @max(first, near);
                    last = @min(last, far);
                    if (first > last) continue;
                }
                extendPixel(&x0, &y0, &x1, &y1, camera, focal, p + delta * @as(runtime.Vec3, @splat(first)));
                extendPixel(&x0, &y0, &x1, &y1, camera, focal, p + delta * @as(runtime.Vec3, @splat(last)));
            }
        }
        if (!std.math.isFinite(x0) or x1 < 0 or y1 < 0 or x0 >= @as(f32, @floatFromInt(camera.width)) or y0 >= @as(f32, @floatFromInt(camera.height))) return false;
        const width: f32 = @floatFromInt(camera.width - 1);
        const height: f32 = @floatFromInt(camera.height - 1);
        out.x0 = @intFromFloat(@floor(std.math.clamp(x0, 0, width)));
        out.y0 = @intFromFloat(@floor(std.math.clamp(y0, 0, height)));
        out.x1 = @intFromFloat(@ceil(std.math.clamp(x1, 0, width)));
        out.y1 = @intFromFloat(@ceil(std.math.clamp(y1, 0, height)));
        return true;
    }

    fn cameraSample(
        scene: *const SimSession,
        sensor: *const compile.Sensor,
        camera: Camera,
        bodies: []const runtime.BodyState,
        objects: []Detection,
        mount: runtime.Pose,
    ) []const Detection {
        @setFloatMode(.strict);
        var count: usize = 0;
        const inverse = math.quaternionConjugate(mount.quat);
        const compiled = scene.compiled;
        const sensor_body = compile.sceneBodyIndex(compiled.robot_catalog.column("link_head_references"), sensor.scene_bodies);
        for (compiled.objects, bodies, 0..) |slot, body, index| {
            const e = slot.body();
            if (e.tracked == 0 or index == sensor_body) continue;
            const lo = compiled.local_bounds[index].lo;
            const hi = compiled.local_bounds[index].hi;
            var observation: Detection = .{
                .id = e.id,
                .cls = e.cls,
                .pose = blk2: {
                    const pose = SimulationWorld.bodyPose(body);
                    break :blk2 .{ .pos = posePoint(pose, (lo + hi) * @as(runtime.Vec3, @splat(0.5))), .quat = pose.quat };
                },
                .size = hi - lo,
            };
            var corners: [8]runtime.Vec3 = undefined;
            var k: u32 = 0;
            while (k < 8) : (k += 1) {
                corners[k] = math.quaternionRotate(inverse, posePoint(SimulationWorld.bodyPose(body), .{
                    if (k & 1 != 0) hi[0] else lo[0],
                    if (k & 2 != 0) hi[1] else lo[1],
                    if (k & 4 != 0) hi[2] else lo[2],
                }) - mount.pos);
            }
            if (project(camera, corners, &observation)) {
                if (count == objects.len) break;
                objects[count] = observation;
                count += 1;
            }
        }
        return objects[0..count];
    }

    fn timestep(world: *const SimSession) f64 {
        return @as(f64, @floatFromInt(world.compiled.dt_numerator)) / @as(f64, @floatFromInt(world.compiled.dt_denominator));
    }

    fn posePoint(pose: runtime.Pose, point: runtime.Vec3) runtime.Vec3 {
        return pose.pos + math.quaternionRotate(pose.quat, point);
    }


    pub fn init(sensor: *Sensor, world: *const SimSession) !void {
        sensor.* = .{};
        try initSimulation(&sensor.data, world);
        try captureSimulation(&sensor.data, world);
        try publishSimulationImu(sensor);
    }

    pub fn deinit(sensor: *Sensor, allocator: std.mem.Allocator) void {
        deinitSimulation(&sensor.data, allocator);
    }

    fn publishSimulationImu(sensor: *Sensor) !void {
        const simulation_data = sensor.data;
        try sensor.imu_buffer.append(.{
            .linear_acceleration = simulation_data.accel,
            .angular_velocity = simulation_data.gyro,
            .orientation = simulation_data.imu_quat,
            .magnetic_field = null,
            .temperature_c = 0,
            .timestamp_ns = simulation_data.timestamp_ns,
        });
        sensor.imu_ok = true;
    }

    pub fn ReceiveSensor(sensor: *Sensor, world: *const SimSession) !void {
        sensor.imu_buffer.reset();
        try captureSimulation(&sensor.data, world);
        try publishSimulationImu(sensor);
    }
};
