//! In-process simulation world: scene ownership, physics, and mission frames.
//! The data lives in `Context.SimulationWorldContext`; this file holds all of its behavior:
//! catalog loading, scene build, the MuJoCo backend, forces, and simulated sensors.
const std = @import("std");
const mj = @import("mujoco_c");
const abi = @import("Abi.zig");
const math = @import("../math.zig");
const context = @import("../Context.zig");
const Camera = @import("../sensors/sensors.zig");
const runtime = abi.runtime;
const compile = abi.compile;
const Io = std.Io;

const State = context.State;
const World = context.SimulationWorldContext;

const catalog_version: u8 = 1;
const CatalogReadError = Io.Reader.Error || error{UnsupportedVersion};

const frame_ticks = 8;

pub fn SimulationWorldInit(state: *State, allocator: std.mem.Allocator, io: std.Io) !void {
    const world = &state.simulator;
    const robot_name = state.config.sim_robot;
    const scene_name = state.config.sim_scene;
    world.* = .{
        .io = io,
        .robot_catalog = .{},
        .scene_catalog = .{},
        .allocator = allocator,
        .objects = &.{},
        .thruster_len = 0,
        .sensor_len = 0,
        .routing = .initFill(null),
        .wrenches = undefined,
        .fluid = undefined,
        .previous_linear = undefined,
        .previous_angular = undefined,
        .scratch = undefined,
        .realtime = state.config.sim_realtime,
        .tam_len = 0,
        .started = undefined,
    };

    // Catalogs: embedded robot and scene presets.
    const robot_bytes = alignedEmbed(@embedFile("robots.bin"));
    var robot_reader = Io.Reader.fixed(robot_bytes);
    world.robot_catalog = .{ .backing = robot_bytes };
    try readCatalog(&robot_reader, compile.RobotCatalog, &world.robot_catalog);
    world.scene_catalog = blk: {
        const bytes = alignedEmbed(@embedFile("scenes.bin"));
        var reader = Io.Reader.fixed(bytes);
        var catalog: compile.SceneCatalog = .{ .backing = bytes };
        try readCatalog(&reader, compile.SceneCatalog, &catalog);
        break :blk catalog;
    };

    const robot_slot = find_robot: {
        const strings = world.robot_catalog.column("strings");
        for (world.robot_catalog.column("names")) |name| {
            const preset_name = strings[name.name_offset..][0..name.name_len];
            if (std.mem.eql(u8, robot_name, preset_name)) break :find_robot name.entity_start;
        }
        return error.UnknownSimRobot;
    };
    const robot_body = compile.bodySlot(&world.robot_catalog, robot_slot);
    const tam_len: usize = @intCast(robot_body.robot().thruster_children.count);
    if (tam_len == 0 or tam_len > runtime.thruster_count) return error.InvalidThrusterCount;
    world.tam_len = tam_len;

    var start: ?runtime.Pose = null;
    var additional: []const compile.BodySlot = &.{};
    if (!std.mem.eql(u8, scene_name, "robot_only")) {
        const preset = find_preset: {
            const strings = world.scene_catalog.column("strings");
            for (world.scene_catalog.column("names")) |name| {
                const preset_name = strings[name.name_offset..][0..name.name_len];
                if (std.mem.eql(u8, scene_name, preset_name)) break :find_preset name;
            }
            return error.UnknownSimScene;
        };
        if (std.mem.eql(u8, scene_name, "robosub_course"))
            start = .{ .pos = .{ 0, 2, 2 }, .quat = .{ 0, 0, 1, 0 } };
        const extras = try allocator.alloc(compile.BodySlot, preset.entity_count);
        for (extras, 0..) |*body, i| {
            body.* = compile.bodySlot(&world.scene_catalog, preset.entity_start + @as(u32, @intCast(i)));
        }
        additional = extras;
    }

    // Scene: robot first, then the preset bodies; validate slots and route sensors.
    {
        if (additional.len >= 4096) return error.SceneCapacity;
        const entity = robot_body.robot();
        const thruster_count: usize = @intCast(entity.thruster_children.count);
        const hull_count: usize = @intCast(entity.hull_children.count);
        const sensor_count: usize = @intCast(entity.sensor_children.count);
        if (thruster_count > runtime.thruster_count or hull_count > runtime.max_hulls or sensor_count > 64)
            return error.SceneCapacity;

        const objects = try allocator.alloc(compile.BodySlot, additional.len + 1);
        errdefer allocator.free(objects);
        objects[0] = robot_body;
        @memcpy(objects[1..], additional);
        if (thruster_count > std.math.maxInt(u8)) return error.SceneCapacity;
        for (objects, 0..) |body, i| {
            const entity_len = if (body.robot_entities) |rows| rows.len else body.scene_entities.?.len;
            if (body.slot >= entity_len) return error.InvalidSlot;
            for (objects[i + 1 ..]) |other| {
                const same_table: bool = blk: {
                    if (body.robot_entities) |body_rows| {
                        if (other.robot_entities) |other_rows| {
                            break :blk body_rows.ptr == other_rows.ptr;
                        }
                        break :blk false;
                    }
                    if (body.scene_entities) |body_rows| {
                        if (other.scene_entities) |other_rows| {
                            break :blk body_rows.ptr == other_rows.ptr;
                        }
                    }
                    break :blk false;
                };
                if (same_table and body.slot == other.slot) return error.InvalidSlot;
            }
        }
        world.objects = objects;
        world.robot_spawn_pose = start;
        world.thruster_len = @intCast(thruster_count);
        world.sensor_len = @intCast(sensor_count);
        world.routing = .initFill(null);
        for (0..world.sensor_len) |index| {
            const sensor = compile.childAt(compile.Sensor, world.robot_catalog.column("sensors"), world.robot_catalog.column("link_head_references"), entity.sensor_children, index);
            const kind: runtime.SensorKind = @enumFromInt(@intFromEnum(sensor.kind));
            world.routing.set(kind, @fromBackingInt(@intCast(index)));
        }
    }
    if (tam_len != world.thruster_len) return error.InvalidThrusterCount;
    world.preset_robot = try allocator.dupe(u8, robot_name);
    world.preset_scene = try allocator.dupe(u8, scene_name);

    // MuJoCo backend owns the engine handles and borrows its scene.
    errdefer {
        if (world.data) |data| mj.mj_deleteData(data);
        if (world.model) |model| mj.mj_deleteModel(model);
        world.contacts.deinit(allocator);
        world.data = null;
        world.model = null;
    }
    try buildMujocoModel(world);
    {
        const m = world.model.?;
        const d = world.data.?;
        mj.mj_resetData(m, d);
        for (world.objects, 0..) |slot, i| {
            const e = slot.body();
            const pose = initialPose(world, i);
            const id: usize = @intCast(world.body_ids[i]);
            const motion: runtime.Motion = @enumFromInt(@intFromEnum(e.motion));
            if (motion == .dynamic) {
                const joint: usize = @intCast(m.body_jntadr[id]);
                const qa: usize = @intCast(m.jnt_qposadr[joint]);
                const va: usize = @intCast(m.jnt_dofadr[joint]);
                transform(d.qpos + qa, d.qpos + qa + 3, pose);
                const com: runtime.Pose = .{ .pos = fromAbi3(e.com_pos), .quat = fromAbi4(e.com_quat) };
                const offset = math.quaternionRotate(pose.quat, com.pos);
                const linear_vel = fromAbi3(e.initial_velocity);
                const angular_vel = fromAbi3(e.initial_angular_velocity);
                xyz(d.qvel + va, linear_vel - math.cross3f(angular_vel, offset));
                xyz(d.qvel + va + 3, math.quaternionRotate(math.quaternionConjugate(pose.quat), angular_vel));
            } else if (motion == .kinematic) {
                const k: usize = @intCast(m.body_mocapid[id]);
                transform(d.mocap_pos + 3 * k, d.mocap_quat + 4 * k, pose);
            }
        }
        try readBodies(world);
    }

    // Simulated sensors: one sample per robot sensor, one detection slot per (sensor, body).
    world.samples = try allocator.alloc(runtime.SensorSample, world.sensor_len);
    @memset(world.samples, .{});
    world.detections = try allocator.alloc(runtime.Detection, world.sensor_len * world.objects.len);

    const count = world.objects.len;
    world.wrenches = try allocator.alloc(runtime.Wrench, count);
    world.fluid = try allocator.alloc(runtime.Wrench, count);
    world.previous_linear = try allocator.alloc(compile.Vec3f, count);
    world.previous_angular = try allocator.alloc(compile.Vec3f, count);
    // Hydrodynamics uses two temporary f64 extents per body.
    world.scratch = try allocator.alignedAlloc(u8, .of(f64), 2 * count * @sizeOf(f64));

    // First tick: zero rotors, commands and wrenches, then take the first sensor readings.
    world.tick = 0;
    world.rotors = @splat(runtime.RotorState{ .omega = 0, .integral = 0, .torque = 0, .thrust = 0 });
    world.commands = @splat(0);
    const zero_wrench = runtime.Wrench{ .id = 0, .force = @splat(0), .torque = @splat(0) };
    @memset(world.fluid, zero_wrench);
    @memset(world.wrenches, zero_wrench);
    try validateReadback(world);
    for (world.states, world.previous_linear, world.previous_angular) |body, *linear, *angular| {
        linear.* = body.linear_vel;
        angular.* = body.angular_vel;
    }
    sampleSensors(world);
    world.started = .now(world.io, .awake);
    world.live = true;
}

/// Releases MuJoCo handles only; Zig allocations live until the mission arena resets.
pub fn SimulationWorldDeinit(state: *State) void {
    const world = &state.simulator;
    if (!world.live) {
        world.* = undefined;
        return;
    }
    const allocator = world.allocator;
    allocator.free(world.detections);
    allocator.free(world.samples);
    if (world.data) |data| mj.mj_deleteData(data);
    if (world.model) |model| mj.mj_deleteModel(model);
    world.contacts.deinit(allocator);
    allocator.free(world.states);
    allocator.free(world.body_ids);
    world.live = false;
    world.* = undefined;
}

pub fn SimulationWorldTick(state: *State) !void {
    // Functions from old implementation TODO: We need to port it to the new code
    // There is no Frame abstractions in this code.

    // pub fn nextFrame(self: *Session, out: *Auv.Frame) !void {
    // try self.advanceSimulation();
    // var sample: Camera.Sample = .{};
    // try self.fillCameraSample(&sample);
    // const ComputerVision = @import("../ComputerVision.zig");
    // var cv = try ComputerVision.State.init(self.scene.allocator);
    // defer cv.deinit();
    // try cv.update(&sample, out);
    // for (state.simulator.) |force| forces.evaluate(force, self) catch |err| {
    //     std.log.warn("simulator step failed: {s}", .{@errorName(err)});
    //         self.failed = true;
    //         return error.SimulationFailed;
    //     };

    if (state.config.current_platform != .Simulation) return;
    const world = &state.simulator;
    if (!world.live) return error.SimulationNotInitialized;

    // Thruster commands come from the controller, normalized to [-1, 1].
    for (state.control.thrusters[0..world.tam_len]) |v| if (!std.math.isFinite(v) or v < -1 or v > 1) return error.InvalidThrust;
    for (state.control.thrusters[0..world.tam_len], 0..) |v, i| world.commands[i] = v;

    errdefer world.failed = true;
    const dt = timestep(world);
    const robot = world.objects[0];
    const robot_entity = robot.robot();
    const links = world.robot_catalog.column("link_head_references");
    for (0..frame_ticks) |_| {
        if (world.failed) return error.SimulationFailed;
        if (world.tick == std.math.maxInt(u64)) return error.TickOverflow;
        const zero_wrench = runtime.Wrench{ .id = 0, .force = @splat(0), .torque = @splat(0) };
        for (world.wrenches, world.objects) |*wrench, slot| {
            wrench.* = zero_wrench;
            wrench.id = slot.body().id;
        }
        for (world.states, world.previous_linear, world.previous_angular) |body, *linear, *angular| {
            linear.* = body.linear_vel;
            angular.* = body.angular_vel;
        }
        const bodies = world.states;

        for (world.forces) |force| switch (force) {
            .gravity => {
                for (world.wrenches, world.objects) |*wrench, slot| {
                    const e = slot.body();
                    if (e.motion == .dynamic)
                        wrench.force = toAbi3(fromAbi3(wrench.force) + world.gravity * @as(runtime.Vec3, @splat(e.dry_mass - e.mass)));
                }
            },
            .hydrodynamics => {
                const w = world.wrenches;
                if (world.tick % world.hydro_period == 0) {
                    @memset(world.fluid, zero_wrench);
                    var scratch = std.heap.FixedBufferAllocator.init(world.scratch);
                    const minz = scratch.allocator().alloc(f64, w.len) catch |err| return stepFailed(world, err);
                    const maxz = scratch.allocator().alloc(f64, w.len) catch |err| return stepFailed(world, err);
                    @memset(minz, std.math.inf(f64));
                    @memset(maxz, -std.math.inf(f64));
                    const Wet = struct { lo: f64 = std.math.inf(f64), hi: f64 = -std.math.inf(f64) };
                    var wet: [runtime.max_hulls]Wet = @splat(.{});
                    const hull_count: usize = @intCast(robot_entity.hull_children.count);
                    for (0..hull_count) |hi| {
                        const h = compile.childAt(compile.Hull, world.robot_catalog.column("hulls"), links, robot_entity.hull_children, hi);
                        const index = compile.sceneBodyIndex(links, h.scene_bodies);
                        const hull_pose = poseCompose(bodyPose(bodies[index]), .{ .pos = fromAbi3(h.pos), .quat = fromAbi4(h.quat) });
                        const positions = compile.rna.vec3s(robot.positions, h.vertex_start, h.vertex_count);
                        for (positions) |position| {
                            const z = posePoint(hull_pose, fromAbi3(position))[2];
                            wet[hi].lo = @min(wet[hi].lo, z);
                            wet[hi].hi = @max(wet[hi].hi, z);
                        }
                        minz[index] = @min(minz[index], wet[hi].lo);
                        maxz[index] = @max(maxz[index], wet[hi].hi);
                    }
                    for (w, 0..) |_, index| if (minz[index] > 0 and std.math.isFinite(minz[index])) {
                        const e = world.objects[index].body();
                        const body = bodies[index];
                        const pose = bodyPose(body);
                        addForce(
                            &world.fluid[index],
                            world.gravity * @as(runtime.Vec3, @splat(-world.water_density * e.volume)),
                            posePoint(pose, fromAbi3(e.buoyancy)),
                            fromAbi3(body.com),
                        );
                    };
                    for (0..hull_count) |hi| {
                        const h = compile.childAt(compile.Hull, world.robot_catalog.column("hulls"), links, robot_entity.hull_children, hi);
                        const extent = wet[hi];
                        const index = compile.sceneBodyIndex(links, h.scene_bodies);
                        const body = bodies[index];
                        if (maxz[index] <= 0) continue;
                        const hull_pose = poseCompose(bodyPose(body), .{ .pos = fromAbi3(h.pos), .quat = fromAbi4(h.quat) });
                        const out = &world.fluid[index];
                        if (minz[index] <= 0 and extent.hi > 0) {
                            const fraction = if (extent.lo > 0) 1 else extent.hi / (extent.hi - extent.lo);
                            addForce(
                                out,
                                world.gravity * @as(runtime.Vec3, @splat(-fraction * h.volume * world.water_density)),
                                posePoint(hull_pose, fromAbi3(h.centroid)),
                                fromAbi3(body.com),
                            );
                        }
                        var pressure_linear: runtime.Vec3 = @splat(0);
                        var pressure_angular: runtime.Vec3 = @splat(0);
                        var skin_linear: runtime.Vec3 = @splat(0);
                        var skin_angular: runtime.Vec3 = @splat(0);
                        const positions = compile.rna.vec3s(robot.positions, h.vertex_start, h.vertex_count);
                        var vertex: usize = 0;
                        while (vertex < positions.len) : (vertex += 3) {
                            const a = posePoint(hull_pose, fromAbi3(positions[vertex]));
                            const b = posePoint(hull_pose, fromAbi3(positions[vertex + 1]));
                            const d = posePoint(hull_pose, fromAbi3(positions[vertex + 2]));
                            var normal = math.cross3f(b - a, d - a);
                            const twice = math.length3f(normal);
                            if (twice < 1e-6) continue;
                            normal = normal * @as(runtime.Vec3, @splat(1 / twice));
                            const center = (a + b + d) * @as(runtime.Vec3, @splat(1.0 / 3.0));
                            if (minz[index] <= 0 and center[2] <= 0) continue;
                            const arm = center - fromAbi3(body.com);
                            const relative = world.current - (fromAbi3(body.linear_vel) + math.cross3f(fromAbi3(body.angular_vel), arm));
                            const vn = math.dot3f(relative, normal);
                            if (vn < -1e-12) {
                                const f = relative * @as(runtime.Vec3, @splat(math.length3f(relative) * -vn * 0.5 * twice));
                                pressure_linear += f;
                                pressure_angular += math.cross3f(arm, f);
                            }
                            const tangent = relative - normal * @as(runtime.Vec3, @splat(vn));
                            if (math.dot3f(tangent, tangent) > 1e-9) {
                                const f = tangent * @as(runtime.Vec3, @splat(0.5 * twice));
                                skin_linear += f;
                                skin_angular += math.cross3f(arm, f);
                            }
                        }
                        const rho = world.water_density;
                        const frame = math.quaternionMul(bodyPose(body).quat, fromAbi4(h.coefficient_frame));
                        out.force = toAbi3(fromAbi3(out.force) + coefficients(pressure_linear, frame, fromAbi3(h.drag), 0.5 * rho) + coefficients(skin_linear, frame, fromAbi3(h.skin), rho));
                        out.torque = toAbi3(fromAbi3(out.torque) + coefficients(pressure_angular, frame, fromAbi3(h.drag), 0.5 * rho) + coefficients(skin_angular, frame, fromAbi3(h.skin), rho));
                    }
                }
                for (w, 0..) |*wrench, index| {
                    wrench.force = toAbi3(fromAbi3(wrench.force) + fromAbi3(world.fluid[index].force));
                    wrench.torque = toAbi3(fromAbi3(wrench.torque) + fromAbi3(world.fluid[index].torque));
                }
            },
            .thrusters => {
                for (0..world.thruster_len) |ti| {
                    const t = compile.childAt(compile.Thruster, world.robot_catalog.column("thrusters"), links, robot_entity.thruster_children, ti);
                    const rotor = &world.rotors[ti];
                    const command = world.commands[ti];
                    const index = compile.sceneBodyIndex(links, t.scene_bodies);
                    const body = bodies[index];
                    const max = t.max_rpm / 60 * 2 * std.math.pi;
                    const target = t.command_sign * std.math.clamp(command, -1, 1) * max;
                    const error_omega = target - rotor.omega;
                    const damping = if (rotor.omega > 0) @abs(rotor.torque) else -@abs(rotor.torque);
                    rotor.omega = std.math.clamp((t.inertia * rotor.omega + dt * (t.kp * target + t.ki * rotor.integral - damping)) / (t.inertia + dt * t.kp), -2 * max, 2 * max);
                    rotor.integral = std.math.clamp(rotor.integral + error_omega * dt, -5, 5);
                    const pose = bodyPose(body);
                    const p = posePoint(pose, fromAbi3(t.position));
                    const axis = math.quaternionRotate(pose.quat, fromAbi3(t.direction));
                    rotor.thrust = 0;
                    if (p[2] <= 0) {
                        rotor.torque = 0;
                        continue;
                    }
                    const inflow = math.dot3f(
                        axis,
                        fromAbi3(body.linear_vel) + math.cross3f(fromAbi3(body.angular_vel), p - fromAbi3(body.com)) - world.current,
                    );
                    const n = rotor.omega / (2 * std.math.pi);
                    const d = t.diameter;
                    const rho = world.water_density;
                    rotor.thrust = rho * d * d * d * @abs(n) * (d * t.thrust * n - t.thrust * inflow);
                    rotor.torque = -rho * d * d * d * d * @abs(n) * (d * t.torque * n - t.torque * inflow);
                    const wrench = &world.wrenches[index];
                    addForce(wrench, axis * @as(runtime.Vec3, @splat(rotor.thrust)), p, fromAbi3(body.com));
                    wrench.torque = toAbi3(fromAbi3(wrench.torque) + axis * @as(runtime.Vec3, @splat(rotor.torque)));
                }
            },
        };

        // MuJoCo step: apply the summed wrenches as external body forces.
        for (world.wrenches, world.objects) |wrench, slot| {
            if (wrench.id != slot.body().id or
                !finite3(fromAbi3(wrench.force)) or !finite3(fromAbi3(wrench.torque)))
                return stepFailed(world, error.InvalidWrench);
        }
        const m = world.model.?;
        const d = world.data.?;
        @memset(d.xfrc_applied[0..@intCast(6 * m.nbody)], 0);
        for (world.wrenches, world.body_ids) |wrench, id| {
            const out = d.xfrc_applied + 6 * @as(usize, @intCast(id));
            xyzAbi(out, wrench.force);
            xyzAbi(out + 3, wrench.torque);
        }
        mj.mj_step(m, d);
        readBodies(world) catch |err| return stepFailed(world, err);
        world.tick += 1;

        validateReadback(world) catch |err| return stepFailed(world, err);
        const bounds = world.bounds;
        for (world.states) |body| {
            if (math.length3f(fromAbi3(body.pose_pos)) > bounds.position or
                math.length3f(fromAbi3(body.linear_vel)) > bounds.speed or
                math.length3f(fromAbi3(body.angular_vel)) > bounds.angular_speed)
            {
                return stepFailed(world, error.SimulationBoundsExceeded);
            }
        }
        sampleSensors(world);
    }
    if (world.realtime) {
        const elapsed = world.started.untilNow(world.io).raw.toNanoseconds();
        const delay = @as(i96, @intCast(timestamp(world))) - elapsed;
        if (delay > 0) try std.Io.sleep(world.io, .fromNanoseconds(delay), .awake);
    }
}

pub fn fillCameraSample(world: *const World, sample: *Camera.Sample) !void {
    const obs = world.observation;
    sample.* = .{};
    sample.timestamp = timestamp(world);
    sample.image_width = obs.image_width;
    sample.image_height = obs.image_height;
    sample.accel = obs.accel;
    sample.gyro = obs.gyro;
    sample.imu_quat = obs.imu;
    sample.pressure_depth = @floatCast(obs.depth);
    sample.pressure_depth_ok = obs.depth_ok;
    sample.ground_truth.active = true;
    sample.ground_truth.camera_pose = obs.body;
    sample.ground_truth.position_ok = .{
        obs.position_axes & 1 != 0,
        obs.position_axes & 2 != 0,
        obs.position_axes & 4 != 0,
    };
    sample.ground_truth.attitude_ok = .{
        obs.attitude_axes & 1 != 0,
        obs.attitude_axes & 2 != 0,
        obs.attitude_axes & 4 != 0,
    };
    for (obs.objects[0..@min(obs.objects.len, context.max_objects)], 0..) |object, i| {
        if (object.cls > 255) return error.InvalidObjectClass;
        sample.ground_truth.objects[i] = .{
            .bbox = .{ .pose = object.pose, .size = object.size },
            .top_left = .{ .x = object.x0, .y = object.y0 },
            .bottom_right = .{ .x = object.x1, .y = object.y1 },
            .id = object.id,
            .cls = @intCast(object.cls),
        };
        sample.ground_truth.objects_len += 1;
    }
}

pub fn bodyStates(world: *const World) []const runtime.BodyState {
    return world.states;
}

/// Simulated seconds advanced by one `SimulationWorldTick`.
pub fn tickDuration(world: *const World) f64 {
    return frame_ticks * timestep(world);
}

fn stepFailed(world: *World, err: anyerror) error{SimulationFailed} {
    std.log.warn("simulator step failed: {s}", .{@errorName(err)});
    world.failed = true;
    return error.SimulationFailed;
}

fn timestep(world: *const World) f64 {
    return @as(f64, @floatFromInt(world.dt_numerator)) / @as(f64, @floatFromInt(world.dt_denominator));
}

fn timestamp(world: *const World) u64 {
    return @intCast(@as(u128, world.tick) * world.dt_numerator * 1_000_000_000 / world.dt_denominator);
}

fn initialPose(world: *const World, index: usize) runtime.Pose {
    if (index == 0) if (world.robot_spawn_pose) |pose| return pose;
    const row = world.objects[index].body();
    return .{ .pos = fromAbi3(row.initial_pos), .quat = fromAbi4(row.initial_quat) };
}

fn validateReadback(world: *const World) !void {
    for (world.states, world.objects) |body, object| {
        if (body.id != object.body().id or !finite3(fromAbi3(body.linear_vel)) or !finite3(fromAbi3(body.angular_vel)) or
            !finite3(fromAbi3(body.com))) return error.InvalidBodyState;
        try validPose(bodyPose(body));
    }
    for (world.contacts.items) |contact| {
        if (!finite3(fromAbi3(contact.position)) or !finite3(fromAbi3(contact.normal)) or
            !std.math.isFinite(contact.normal_force)) return error.InvalidContact;
    }
}

// ---------------------------------------------------------------------------
// Catalog

/// `@embedFile` is byte-aligned. Catalog blobs are kept in an aligned image for row access.
fn alignedEmbed(comptime file: anytype) []const u8 {
    const Storage = struct {
        var ready = false;
        var bytes: [file.len]u8 align(@alignOf(u64)) = undefined;
    };
    if (!Storage.ready) {
        @memcpy(Storage.bytes[0..], file);
        Storage.ready = true;
    }
    return &Storage.bytes;
}

fn catalogColumnElement(comptime FieldType: type) type {
    return switch (@typeInfo(FieldType)) {
        .pointer => |p| switch (p.size) {
            .slice => p.child,
            else => FieldType,
        },
        else => FieldType,
    };
}

/// Columnar catalog on `backing`. Version byte plus type-hash u32, then each column: count, align, bytes.
fn readCatalog(r: *Io.Reader, comptime Table: type, out: anytype) CatalogReadError!void {
    const found = try r.takeByte();
    if (found != catalog_version) return error.UnsupportedVersion;
    _ = try r.takeInt(u32, .little);

    inline for (@typeInfo(Table).@"struct".field_names) |name| {
        if (comptime !std.mem.eql(u8, name, "backing")) {
            const T = catalogColumnElement(@FieldType(Table, name));
            const count = try r.takeInt(u32, .little);
            if (count == 0) {
                @field(out, name) = &.{};
            } else {
                const alignment = @alignOf(T);
                const mis = r.seek % alignment;
                if (mis != 0) _ = try r.take(alignment - mis);
                const raw = try r.take(@as(usize, count) * @sizeOf(T));
                @field(out, name) = @alignCast(std.mem.bytesAsSlice(T, raw));
            }
        }
    }
}

// ---------------------------------------------------------------------------
// MuJoCo backend

/// Builds the MuJoCo model from the scene and allocates `body_ids`, `states`, `model` and `data`.
fn buildMujocoModel(world: *World) !void {
    const allocator = world.allocator;
    world.body_ids = try allocator.alloc(c_int, world.objects.len);
    world.states = try allocator.alloc(runtime.BodyState, world.objects.len);
    const spec = mj.mj_makeSpec();
    if (spec == null) return error.OutOfMemory;
    defer mj.mj_deleteSpec(spec);
    spec.*.compiler.degree = if (@TypeOf(spec.*.compiler.degree) == bool) false else 0;
    spec.*.option.timestep = timestep(world);
    xyz(&spec.*.option.gravity, world.gravity);
    spec.*.option.integrator = mj.mjINT_IMPLICITFAST;
    spec.*.option.enableflags &= ~@as(c_int, mj.mjENBL_SLEEP);
    const root = mj.mjs_findBody(spec, "world");
    if (root == null) return error.MuJoCoRootMissing;
    var name_buffer: [80]u8 = undefined;
    for (world.objects, 0..) |slot, i| {
        const e = slot.body();
        const initial = initialPose(world, i);
        const body = mj.mjs_addBody(root, null);
        if (body == null) return error.OutOfMemory;
        _ = mj.mjs_setName(body.*.element, (try namePrint(&name_buffer, "b{d}", .{e.id})).ptr);
        transform(&body.*.pos, &body.*.quat, initial);
        const motion: runtime.Motion = @enumFromInt(@intFromEnum(e.motion));
        body.*.mocap = if (@TypeOf(body.*.mocap) == bool) motion == .kinematic else @intFromBool(motion == .kinematic);
        if (motion == .dynamic) {
            if (mj.mjs_addFreeJoint(body) == null) return error.OutOfMemory;
            body.*.explicitinertial = if (@TypeOf(body.*.explicitinertial) == bool) true else 1;
            const com: runtime.Pose = .{ .pos = fromAbi3(e.com_pos), .quat = fromAbi4(e.com_quat) };
            transform(&body.*.ipos, &body.*.iquat, com);
            body.*.mass = e.mass;
            const placeholder = @max(e.inertia[0], e.inertia[1], e.inertia[2]);
            xyz(&body.*.inertia, .{ placeholder, placeholder, placeholder });
        }
        const collider_head = e.collider_children;
        const collider_count: usize = @intCast(collider_head.count);
        for (0..collider_count) |k| {
            const c = compile.childAt(compile.Collider, slot.colliders, slot.link_head_references, collider_head, k);
            if (c.restitution != 0) return error.UnsupportedRestitution;
            const geom = mj.mjs_addGeom(body, null);
            if (geom == null) return error.OutOfMemory;
            _ = mj.mjs_setName(geom.*.element, (try namePrint(&name_buffer, "g{d}_{d}", .{ i, k })).ptr);
            transform(&geom.*.pos, &geom.*.quat, .{ .pos = fromAbi3(c.pos), .quat = fromAbi4(c.quat) });
            geom.*.density = 0;
            geom.*.contype = @intFromBool(c.collisions != 0);
            geom.*.conaffinity = @intFromBool(c.collisions != 0);
            xyz(&geom.*.friction, .{ c.friction, 0, 0 });
            const shape: runtime.Shape = switch (c.shape) {
                .box => .box,
                .sphere => .sphere,
                .cylinder => .cylinder,
                .mesh => .{ .mesh = .{
                    .positions = compile.rna.vec3s(slot.positions, c.vertex_start, c.vertex_count),
                    .triangles = compile.rna.triangles(slot.triangle_indices, c.triangle_start, c.triangle_count),
                } },
            };
            if (shape == .mesh) {
                const mesh = mj.mjs_addMesh(spec, null);
                if (mesh == null) return error.OutOfMemory;
                const name = try namePrint(&name_buffer, "m{d}_{d}", .{ i, k });
                _ = mj.mjs_setName(mesh.*.element, name.ptr);
                mj.mjs_setString(geom.*.meshname, name.ptr);
                const positions = try allocator.alloc(f32, shape.mesh.positions.len * 3);
                defer allocator.free(positions);
                const triangles = try allocator.alloc(c_int, shape.mesh.triangles.len * 3);
                defer allocator.free(triangles);
                for (shape.mesh.positions, 0..) |position, v|
                    @memcpy(positions[3 * v ..][0..3], &position);
                for (shape.mesh.triangles, 0..) |face, face_index| {
                    triangles[3 * face_index ..][0..3].* = .{
                        @intCast(face.a), @intCast(face.b), @intCast(face.c),
                    };
                }
                mj.mjs_setFloat(mesh.*.uservert, positions.ptr, @intCast(positions.len));
                mj.mjs_setInt(mesh.*.userface, triangles.ptr, @intCast(triangles.len));
                // Flat scene meshes (markers, signs) have no volume; MuJoCo rejects them otherwise.
                if (e.motion != .dynamic) mesh.*.inertia = mj.mjMESH_INERTIA_SHELL;
                geom.*.type = mj.mjGEOM_MESH;
            } else {
                geom.*.type = if (shape == .box) mj.mjGEOM_BOX else if (shape == .sphere) mj.mjGEOM_SPHERE else mj.mjGEOM_CYLINDER;
                if (shape == .box) xyzAbi(&geom.*.size, c.size) else if (shape == .sphere) geom.*.size[0] = c.size[0] else xyz(&geom.*.size, .{ c.size[0], c.size[2], 0 });
            }
        }
    }
    world.model = mj.mj_compile(spec, null);
    if (world.model == null) {
        std.log.warn("MuJoCo compile: {s}", .{std.mem.span(mj.mjs_getError(spec))});
        return error.MuJoCoCompileFailed;
    }
    const m = world.model.?;
    for (world.objects, 0..) |slot, i| {
        const e = slot.body();
        const id = mj.mj_name2id(m, mj.mjOBJ_BODY, (try namePrint(&name_buffer, "b{d}", .{e.id})).ptr);
        if (id < 0) return error.MuJoCoBodyMissing;
        world.body_ids[i] = id;
        if (e.motion == .dynamic) xyz(m.body_inertia + 3 * @as(usize, @intCast(id)), fromAbi3(e.inertia));
        const collider_count: usize = @intCast(e.collider_children.count);
        for (0..collider_count) |k| {
            const geom_id = mj.mj_name2id(m, mj.mjOBJ_GEOM, (try namePrint(&name_buffer, "g{d}_{d}", .{ i, k })).ptr);
            if (geom_id < 0) return error.MuJoCoGeomMissing;
        }
    }
    m.opt.integrator = switch (world.integrator) {
        .euler => mj.mjINT_EULER,
        .implicit => mj.mjINT_IMPLICIT,
        .rk4 => mj.mjINT_RK4,
        .default, .implicit_fast => mj.mjINT_IMPLICITFAST,
    };
    const constants = mj.mj_makeData(m);
    if (constants == null) return error.OutOfMemory;
    mj.mj_setConst(m, constants);
    mj.mj_deleteData(constants);
    world.data = mj.mj_makeData(m);
    if (world.data == null) return error.OutOfMemory;
}

/// Runs `mj_forward` and copies body poses, velocities and contacts into `states` / `contacts`.
fn readBodies(world: *World) !void {
    const m = world.model.?;
    const d = world.data.?;
    mj.mj_forward(m, d);
    world.contacts.clearRetainingCapacity();
    for (world.states, 0..) |*body_state, i| {
        const id: usize = @intCast(world.body_ids[i]);
        const p = d.xpos + 3 * id;
        const q = d.xquat + 4 * id;
        const com = d.xipos + 3 * id;
        var velocity: [6]f64 = undefined;
        mj.mj_objectVelocity(m, d, mj.mjOBJ_BODY, @intCast(id), &velocity, 0);
        body_state.* = .{
            .id = world.objects[i].body().id,
            .pose_pos = toAbi3(.{ p[0], p[1], p[2] }),
            .pose_quat = toAbi4(.{ q[1], q[2], q[3], q[0] }),
            .com = toAbi3(.{ com[0], com[1], com[2] }),
            .linear_vel = toAbi3(.{ velocity[3], velocity[4], velocity[5] }),
            .angular_vel = toAbi3(.{ velocity[0], velocity[1], velocity[2] }),
        };
    }
    for (0..@intCast(d.ncon)) |i| {
        const contact = &d.contact[i];
        const a = m.geom_bodyid[@intCast(contact.geom[0])];
        const b = m.geom_bodyid[@intCast(contact.geom[1])];
        if (a == b) continue;
        var force: [6]f64 = @splat(0);
        mj.mj_contactForce(m, d, @intCast(i), &force);
        try world.contacts.append(world.allocator, .{
            .a = externalId(world, a),
            .b = externalId(world, b),
            .position = toAbi3(.{ contact.pos[0], contact.pos[1], contact.pos[2] }),
            .normal = toAbi3(.{ contact.frame[0], contact.frame[1], contact.frame[2] }),
            .pad = 0,
            .normal_force = force[0],
        });
    }
}

fn externalId(world: *const World, engine_id: c_int) u32 {
    for (world.body_ids, world.objects) |id, slot| {
        if (id == engine_id) return slot.body().id;
    }
    return std.math.maxInt(u32);
}

fn namePrint(buffer: []u8, comptime format: []const u8, args: anytype) ![:0]u8 {
    return std.mem.printSentinel(buffer, format, args, 0);
}
fn xyz(out: [*c]f64, vector: runtime.Vec3) void {
    inline for (0..3) |i| out[i] = vector[i];
}
fn xyzAbi(out: [*c]f64, vector: compile.Vec3f) void {
    for (0..3) |i| out[i] = @floatCast(vector[i]);
}
fn transform(pos: [*c]f64, quat: [*c]f64, pose: runtime.Pose) void {
    xyz(pos, pose.pos);
    quat[0] = pose.quat[3];
    quat[1] = pose.quat[0];
    quat[2] = pose.quat[1];
    quat[3] = pose.quat[2];
}

// ---------------------------------------------------------------------------
// Forces

fn coefficients(force: runtime.Vec3, basis: runtime.Quat, cd: runtime.Vec3, scale: f64) runtime.Vec3 {
    const d = math.quaternionRotate(math.quaternionConjugate(basis), force);
    const len = math.length3f(d);
    const factor = if (len < 1.4901161193847656e-8) 0 else scale * (@abs(d[0]) * cd[0] + @abs(d[1]) * cd[1] + @abs(d[2]) * cd[2]) / len;
    return force * @as(runtime.Vec3, @splat(factor));
}

// ---------------------------------------------------------------------------
// Simulated sensors

/// Samples every due robot sensor, then assembles the body-frame `observation`.
fn sampleSensors(world: *World) void {
    const bodies = world.states;
    const previous_linear = world.previous_linear;
    const previous_angular = world.previous_angular;
    const tick = world.tick;
    const dt = timestep(world);
    const robot_entity = world.objects[0].robot();
    const sensors = world.robot_catalog.column("sensors");
    const links = world.robot_catalog.column("link_head_references");
    for (0..world.sensor_len) |index| {
        const record = compile.childAt(compile.Sensor, sensors, links, robot_entity.sensor_children, index);
        const reading = &world.samples[index];
        if (tick != 0 and tick % record.period_ticks != 0) continue;
        reading.* = .{ .tick = tick };
        if (record.enabled == 0) continue;

        const body_index = compile.sceneBodyIndex(links, record.scene_bodies);
        const body = bodies[body_index];
        const mount = poseCompose(bodyPose(body), .{ .pos = fromAbi3(record.pos), .quat = fromAbi4(record.quat) });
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
                .objects = cameraSample(world, record, cameraFrom(record), bodies, world.detections[index * bodies.len ..][0..bodies.len], mount),
            } },
        };
    }

    // Assemble: robot body pose from tracking/IMU/pressure mounts, plus camera detections.
    var out: runtime.Observation = .{};
    const tracking_index = if (world.routing.get(.pose)) |ref| @backingInt(ref) else null;
    const tracking = if (tracking_index) |index| world.samples[index].value else null;
    if (tracking) |value| {
        const tracking_sensor = compile.childAt(compile.Sensor, sensors, links, robot_entity.sensor_children, tracking_index.?);
        const mount: runtime.Pose = .{ .pos = fromAbi3(tracking_sensor.pos), .quat = fromAbi4(tracking_sensor.quat) };
        out.body.quat = math.quaternionMul(value.pose.pose.quat, math.quaternionConjugate(mount.quat));
        out.attitude_axes = value.pose.axes.attitude_axes;
    }
    if (world.routing.get(.imu)) |ref| if (world.samples[@backingInt(ref)].value) |value| {
        const s = compile.childAt(compile.Sensor, sensors, links, robot_entity.sensor_children, @intCast(@backingInt(ref)));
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
        const s = compile.childAt(compile.Sensor, sensors, links, robot_entity.sensor_children, tracking_index.?);
        const mount: runtime.Pose = .{ .pos = fromAbi3(s.pos), .quat = fromAbi4(s.quat) };
        if (out.attitude_axes == 7 or math.length3f(mount.pos) == 0) {
            out.body.pos = value.pose.pose.pos - math.quaternionRotate(out.body.quat, mount.pos);
            out.position_axes = value.pose.axes.position_axes;
        }
    }
    if (world.routing.get(.pressure)) |ref| if (world.samples[@backingInt(ref)].value) |value| {
        const s = compile.childAt(compile.Sensor, sensors, links, robot_entity.sensor_children, @intCast(@backingInt(ref)));
        const mount: runtime.Pose = .{ .pos = fromAbi3(s.pos), .quat = fromAbi4(s.quat) };
        out.depth = value.pressure;
        out.depth_ok = true;
        if (out.position_axes & 4 == 0 and (out.attitude_axes == 7 or math.length3f(mount.pos) == 0)) {
            out.body.pos[2] = @floatCast(out.depth - math.quaternionRotate(out.body.quat, mount.pos)[2]);
            out.position_axes |= 4;
        }
    };
    if (world.routing.get(.camera)) |ref| {
        const index = @backingInt(ref);
        const record = compile.childAt(compile.Sensor, sensors, links, robot_entity.sensor_children, index);
        const camera = cameraFrom(record);
        out.image_width = camera.width;
        out.image_height = camera.height;
        if (world.samples[index].value) |value| {
            out.camera = value.camera.pose;
            out.objects = value.camera.objects;
        }
    }
    world.observation = out;
}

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
        const pose: runtime.Pose = .{ .pos = fromAbi3(c.pos), .quat = fromAbi4(c.quat) };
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
                for (mesh.positions) |position| extend(lo, hi, posePoint(pose, fromAbi3(position)));
            },
            else => {
                var size = fromAbi3(c.size);
                if (shape == .sphere) size = .{ size[0], size[0], size[0] };
                if (shape == .cylinder) size[1] = size[0];
                var k: u32 = 0;
                while (k < 8) : (k += 1) {
                    extend(lo, hi, posePoint(pose, .{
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
    scene: *const World,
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
                const pose = bodyPose(body);
                break :blk2 .{ .pos = posePoint(pose, (lo + hi) * @as(runtime.Vec3, @splat(0.5))), .quat = pose.quat };
            },
            .size = hi - lo,
        };
        var corners: [8]runtime.Vec3 = undefined;
        var k: u32 = 0;
        while (k < 8) : (k += 1) {
            corners[k] = math.quaternionRotate(inverse, posePoint(bodyPose(body), .{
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

// ---------------------------------------------------------------------------
// f32 wire <-> f64 runtime conversion and simulator-specific wrench/pose checks.

pub fn fromAbi3(v: compile.Vec3f) runtime.Vec3 {
    return .{ @floatCast(v[0]), @floatCast(v[1]), @floatCast(v[2]) };
}

pub fn fromAbi4(v: compile.Quatf) runtime.Quat {
    return .{ @floatCast(v[0]), @floatCast(v[1]), @floatCast(v[2]), @floatCast(v[3]) };
}

fn toAbi3(v: runtime.Vec3) compile.Vec3f {
    return .{ @floatCast(v[0]), @floatCast(v[1]), @floatCast(v[2]) };
}

fn toAbi4(v: runtime.Quat) compile.Quatf {
    return .{ @floatCast(v[0]), @floatCast(v[1]), @floatCast(v[2]), @floatCast(v[3]) };
}

fn finite3(v: runtime.Vec3) bool {
    inline for (0..3) |axis| if (!std.math.isFinite(v[axis])) return false;
    return true;
}

fn finite4(v: runtime.Quat) bool {
    inline for (0..4) |axis| if (!std.math.isFinite(v[axis])) return false;
    return true;
}

fn posePoint(pose: runtime.Pose, point: runtime.Vec3) runtime.Vec3 {
    return pose.pos + math.quaternionRotate(pose.quat, point);
}

pub fn poseCompose(parent: runtime.Pose, child: runtime.Pose) runtime.Pose {
    return .{ .pos = posePoint(parent, child.pos), .quat = math.quaternionMul(parent.quat, child.quat) };
}

fn validPose(a: runtime.Pose) error{InvalidPose}!void {
    const n = @reduce(.Add, a.quat * a.quat);
    if (!finite3(a.pos) or !finite4(a.quat) or @abs(n - 1) >= 1e-4) return error.InvalidPose;
}

pub fn bodyPose(s: runtime.BodyState) runtime.Pose {
    return .{ .pos = fromAbi3(s.pose_pos), .quat = fromAbi4(s.pose_quat) };
}

fn addForce(w: *runtime.Wrench, f: runtime.Vec3, p: runtime.Vec3, com: runtime.Vec3) void {
    const arm = p - com;
    w.force = toAbi3(fromAbi3(w.force) + f);
    w.torque = toAbi3(fromAbi3(w.torque) + math.cross3f(arm, f));
}
