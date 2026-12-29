//! Simulated drivers: MuJoCo sensor samples, plus no-op networking and thruster serial.
const std = @import("std");
const math = @import("../math.zig");
const context = @import("../Context.zig");
const State = context.State;
const sensor_types = @import("sensors.zig");
const protocol = @import("microcontroller/protocol.zig");
const simulator_enabled = @import("build_options").simulator;
const SimulationWorld = @import("../simulator/SimulationWorld.zig");
const SimSession = SimulationWorld.SimulationWorldContext;
const abi = @import("../simulator/Abi.zig");
const runtime = abi.runtime;
const compile = abi.compile;

pub const networking = struct {
    pub const NetworkingContext = struct {
        io: std.Io = undefined,
        socket: ?std.Io.net.Socket = null,
        ip_address: std.Io.net.IpAddress = undefined,
        received_packets: u32 = 0,
        send_errors: u32 = 0,
    };

    pub fn init(state: *State, io: std.Io) !void {
        state.networking = .{ .io = io };
    }

    pub fn deinit(state: *State) void {
        state.networking.socket = null;
    }

    pub fn pollData(_: *State) !void {}

    pub fn sendData(_: *const State) !void {}

    pub fn Networking(_: *State) !void {}
};

pub const micro = struct {
    pub const MicroControllerContext = struct {
        io: std.Io = undefined,
        serial: ?void = null,
        tx_buffer: [protocol.ThrusterCommand.size]u8 = undefined,
        reply: [protocol.max_reply_size]u8 = undefined,
        reply_len: u8 = 0,
        ready: bool = false,
        last_error: ?protocol.ErrorCode = null,
        debug_last_error_detail: u8 = 0,
        debug_sent_commands: u32 = 0,
        debug_skipped_commands: u32 = 0,
        debug_bad_replies: u32 = 0,
    };

    pub fn init(state: *State, io: std.Io) !void {
        state.micro = .{ .io = io };
    }

    pub fn deinit(_: *State) void {}

    pub fn sendThrusters(_: *State) !void {}
    pub fn pollReply(_: *State) !void {}
    pub fn pollHandle(_: *const State) ?std.os.linux.fd_t {
        return null;
    }
    pub fn txBusy(_: *const State) bool {
        return false;
    }
    pub fn progressTx(_: *State) !void {}

    pub fn MicroController(_: *State) !void {
        // SimulationWorldTick reads state.control.thrusters directly.
    }
};

pub const sensors = struct {
    pub fn captureSimulation(sim: *sensor_types.SensorSimulatedData, world: *const SimSession) !void {
        if (comptime !simulator_enabled) return error.SimulatorNotBuilt;
        return captureSimulationEnabled(sim, world);
    }

    fn captureSimulationEnabled(sim: *sensor_types.SensorSimulatedData, world: *const SimSession) !void {
        if (comptime !simulator_enabled) return error.SimulatorNotBuilt;
        if (!world.live) return error.SimulationNotInitialized;
        if (sim.samples.len != world.sensor_len) return error.SensorScratchMissing;

        const samples = sim.samples;
        const detections = sim.detections;
        sim.timestamp_ns = 0;
        sim.image_width = 0;
        sim.image_height = 0;
        sim.accel = @splat(0);
        sim.gyro = @splat(0);
        sim.imu_quat = .{ 0, 0, 0, 1 };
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
        sim.pressure_depth = @floatCast(obs.depth);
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
    }

    fn initSimulation(sim: *sensor_types.SensorSimulatedData, world: *const SimSession) !void {
        if (comptime !simulator_enabled) return error.SimulatorNotBuilt;
        if (!world.live) return error.SimulationNotInitialized;
        sim.samples = try world.allocator.alloc(runtime.SensorSample, world.sensor_len);
        errdefer world.allocator.free(sim.samples);
        sim.detections = try world.allocator.alloc(runtime.Detection, world.sensor_len * world.objects.len);
        @memset(sim.samples, .{});
    }

    fn deinitSimulation(sim: *sensor_types.SensorSimulatedData, allocator: std.mem.Allocator) void {
        if (comptime !simulator_enabled) return;
        if (sim.detections.len != 0) allocator.free(sim.detections);
        if (sim.samples.len != 0) allocator.free(sim.samples);
        sim.samples = &.{};
        sim.detections = &.{};
    }

    /// Samples every due robot sensor from `world`, then assembles the body-frame observation.
    fn sampleWorld(sim: *sensor_types.SensorSimulatedData, world: *const SimSession) !runtime.Observation {
        if (comptime !simulator_enabled) return error.SimulatorNotBuilt;
        const bodies = world.states;
        const previous_linear = world.previous_linear;
        const previous_angular = world.previous_angular;
        const tick = world.tick;
        const dt = timestep(world);
        const robot_entity = world.objects[0].robot();
        const sensor_column = world.robot_catalog.column("sensors");
        const links = world.robot_catalog.column("link_head_references");
        var routing = runtime.Routing.initFill(null);
        for (0..world.sensor_len) |index| {
            const record = compile.childAt(compile.Sensor, sensor_column, links, robot_entity.sensor_children, index);
            const kind: runtime.SensorKind = @fromBackingInt(@intCast(@backingInt(record.kind)));
            routing.set(kind, @fromBackingInt(@intCast(index)));
            const reading = &sim.samples[index];
            if (tick != 0 and tick % record.period_ticks != 0) continue;
            reading.* = .{ .tick = tick };
            if (record.enabled == 0) continue;

            const body_index = compile.sceneBodyIndex(links, record.scene_bodies);
            const body = bodies[body_index];
            const mount = SimulationWorld.poseCompose(SimulationWorld.bodyPose(body), .{ .pos = fromAbi3(record.pos), .quat = fromAbi4(record.quat) });
            reading.value = switch (record.kind) {
                .pose => .{ .pose = .{
                    .pose = mount,
                    .axes = .{ .position_axes = @intCast(record.position_axes), .attitude_axes = @intCast(record.attitude_axes) },
                } },
                .imu => blk: {
                    const arm = mount.pos - fromAbi3(body.com);
                    const alpha = (fromAbi3(body.angular_vel) - fromAbi3(previous_angular[body_index])) * @as(runtime.Vec3, @splat(1 / dt));
                    const acceleration = (fromAbi3(body.linear_vel) - fromAbi3(previous_linear[body_index])) * @as(runtime.Vec3, @splat(1 / dt)) +
                        math.cross3f(alpha, arm) +
                        math.cross3f(fromAbi3(body.angular_vel), math.cross3f(fromAbi3(body.angular_vel), arm));
                    break :blk .{ .imu = .{
                        .orientation = mount.quat,
                        .gyro = math.quaternionRotate(math.quaternionConjugate(mount.quat), fromAbi3(body.angular_vel)),
                        .accel = math.quaternionRotate(math.quaternionConjugate(mount.quat), acceleration - world.gravity),
                    } };
                },
                .pressure => .{ .pressure = mount.pos[2] },
                .camera => .{ .camera = .{
                    .pose = mount,
                    .objects = cameraSample(world, record, cameraFrom(record), bodies, sim.detections, mount),
                } },
            };
        }

        var out: runtime.Observation = .{};
        const tracking_index = if (routing.get(.pose)) |ref| @backingInt(ref) else null;
        const tracking = if (tracking_index) |index| sim.samples[index].value else null;
        if (tracking) |value| {
            const tracking_sensor = compile.childAt(compile.Sensor, sensor_column, links, robot_entity.sensor_children, tracking_index.?);
            const mount: runtime.Pose = .{ .pos = fromAbi3(tracking_sensor.pos), .quat = fromAbi4(tracking_sensor.quat) };
            out.body.quat = math.quaternionMul(value.pose.pose.quat, math.quaternionConjugate(mount.quat));
            out.attitude_axes = value.pose.axes.attitude_axes;
        }
        if (routing.get(.imu)) |ref| if (sim.samples[@backingInt(ref)].value) |value| {
            const s = compile.childAt(compile.Sensor, sensor_column, links, robot_entity.sensor_children, @intCast(@backingInt(ref)));
            const mount: runtime.Pose = .{ .pos = fromAbi3(s.pos), .quat = fromAbi4(s.quat) };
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
            const mount: runtime.Pose = .{ .pos = fromAbi3(s.pos), .quat = fromAbi4(s.quat) };
            if (out.attitude_axes == 7 or math.length3f(mount.pos) == 0) {
                out.body.pos = value.pose.pose.pos - math.quaternionRotate(out.body.quat, mount.pos);
                out.position_axes = value.pose.axes.position_axes;
            }
        }
        if (routing.get(.pressure)) |ref| if (sim.samples[@backingInt(ref)].value) |value| {
            const s = compile.childAt(compile.Sensor, sensor_column, links, robot_entity.sensor_children, @intCast(@backingInt(ref)));
            const mount: runtime.Pose = .{ .pos = fromAbi3(s.pos), .quat = fromAbi4(s.quat) };
            out.depth = value.pressure;
            out.depth_ok = true;
            if (out.position_axes & 4 == 0 and (out.attitude_axes == 7 or math.length3f(mount.pos) == 0)) {
                out.body.pos[2] = @floatCast(out.depth - math.quaternionRotate(out.body.quat, mount.pos)[2]);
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
        scene: *const SimSession,
        sensor: *const compile.Sensor,
        camera: runtime.Camera,
        bodies: []const runtime.BodyState,
        objects: []runtime.Detection,
        mount: runtime.Pose,
    ) []const runtime.Detection {
        if (comptime !simulator_enabled) return &.{};
        @setFloatMode(.strict);
        var count: usize = 0;
        const inverse = math.quaternionConjugate(mount.quat);
        const sensor_body = compile.sceneBodyIndex(scene.robot_catalog.column("link_head_references"), sensor.scene_bodies);
        for (scene.objects, bodies, 0..) |slot, body, index| {
            const e = slot.body();
            if (e.tracked == 0 or index == sensor_body) continue;
            const lo = scene.local_bounds[index].lo;
            const hi = scene.local_bounds[index].hi;
            var observation: runtime.Detection = .{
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
        if (comptime !simulator_enabled) return 0;
        return @as(f64, @floatFromInt(world.dt_numerator)) / @as(f64, @floatFromInt(world.dt_denominator));
    }

    fn fromAbi3(v: compile.Vec3f) runtime.Vec3 {
        return .{ @floatCast(v[0]), @floatCast(v[1]), @floatCast(v[2]) };
    }

    fn fromAbi4(v: compile.Quatf) runtime.Quat {
        return .{ @floatCast(v[0]), @floatCast(v[1]), @floatCast(v[2]), @floatCast(v[3]) };
    }

    fn posePoint(pose: runtime.Pose, point: runtime.Vec3) runtime.Vec3 {
        return pose.pos + math.quaternionRotate(pose.quat, point);
    }


    pub fn init(state: *State) !void {
        state.sensor = .{ .platform_data = .{ .Simulation = .{} } };
        const sim = &state.sensor.platform_data.Simulation;
        try initSimulation(sim, &state.simulator);
        try captureSimulation(sim, &state.simulator);
        try publishSimulationImu(&state.sensor);
    }

    pub fn deinit(state: *State) void {
        deinitSimulation(&state.sensor.platform_data.Simulation, state.simulator.allocator);
    }

    fn publishSimulationImu(sensor: *sensor_types.SensorContext) !void {
        const simulation_data = sensor.platform_data.Simulation;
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

    pub fn acquireCamera(_: *State) !bool {
        return false;
    }

    pub fn acquireImu(_: *State) !bool {
        return false;
    }

    pub fn consumeImu(state: *State) void {
        sensor_types.consumeImu(state);
    }

    pub fn cameraFd(_: *const State) !std.posix.fd_t {
        return error.CameraNotConfigured;
    }

    pub fn cameraPollFd(_: *const State, _: bool) ?std.posix.fd_t {
        return null;
    }

    pub fn imuFd(_: *const State) ?std.posix.fd_t {
        return null;
    }

    pub fn ReceiveSensor(state: *State) !void {
        state.sensor.imu_buffer.reset();
        try captureSimulation(&state.sensor.platform_data.Simulation, &state.simulator);
        try publishSimulationImu(&state.sensor);
    }
};
