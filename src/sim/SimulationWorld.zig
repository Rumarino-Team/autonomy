//! In-process simulation world: scene ownership, physics, and mission frames.
//! `SimulationWorldCompiled` is the shared read-only scene. `SimulationRuntime`
//! is one runtime for one simulation, reading that compiled data. This file holds
//! catalog loading, scene build, the MuJoCo backend, and forces.
const std = @import("std");
const mj = @import("mujoco_c");
const abi = @import("Abi.zig");
const hydro = @import("Hydrodynamics.zig");
const math = @import("../math.zig");
const context = @import("../Context.zig");
const sim_context = @import("Context.zig");
const runtime = abi.runtime;
const compile = abi.compile;
const Io = std.Io;

const Configuration = sim_context.Configuration;
const World = SimulationRuntime;
const Compiled = SimulationWorldCompiled;
const Vector3 = context.Vector3;
const Model = mj.mjModel;
const ModelData = mj.mjData;

pub const Force = enum { gravity, hydrodynamics, thrusters };

const catalog_version: u8 = 1;

const frame_ticks = 8;

const catalog_alignment = blk: {
    var alignment: usize = 1;
    for ([_]type{
        u32,
        f32,
        compile.RobotEntity,
        compile.SceneEntity,
        compile.Collider,
        compile.Thruster,
        compile.Hull,
        compile.Sensor,
        compile.Name,
    }) |T| alignment = @max(alignment, @alignOf(T));
    break :blk alignment;
};

const robots_bin: [@embedFile("robots.bin").len]u8 align(catalog_alignment) = @embedFile("robots.bin").*;
const scenes_bin: [@embedFile("scenes.bin").len]u8 align(catalog_alignment) = @embedFile("scenes.bin").*;

const robot_catalog = parseCatalog(&robots_bin, compile.RobotCatalog);
const scene_catalog = parseCatalog(&scenes_bin, compile.SceneCatalog);
const robot_slot = findCatalogName(robot_catalog, Configuration.sim_robot) orelse @compileError("unknown sim robot");
const scene_preset: ?compile.Name = if (std.mem.eql(u8, Configuration.sim_scene, "robot_only"))
    null
else
    findCatalogPreset(scene_catalog, Configuration.sim_scene) orelse @compileError("unknown sim scene");

pub const object_count: usize = 1 + if (scene_preset) |preset| preset.entity_count else 0;
const robot_hulls = robot_catalog.entities[robot_slot].hull_children;
const hull_count: usize = robot_hulls.count;
const hull_block_counts: [hull_count]usize = blk: {
    var counts: [hull_count]usize = @splat(0);
    const links = robot_catalog.link_head_references;
    for (0..hull_count) |i| {
        const hull = compile.childAt(compile.Hull, robot_catalog.hulls, links, robot_hulls, i);
        counts[i] = hydro.blockCount(hull.vertex_count / 3);
    }
    break :blk counts;
};
const hull_block_total: usize = blk: {
    var total: usize = 0;
    for (hull_block_counts) |count| total += count;
    break :blk total;
};

/// Shared compiled scene: catalogs, MuJoCo model, hulls, and settings.
/// Created once and read by every simulation instance.
pub const SimulationWorldCompiled = struct {
    allocator: std.mem.Allocator,
    robot_catalog: compile.RobotCatalog = robot_catalog,
    scene_catalog: compile.SceneCatalog = scene_catalog,

    dt_numerator: u32 = 1,
    dt_denominator: u32 = 360,
    integrator: runtime.Integrator = .default,
    hydro_period: u32 = 7,
    gravity: runtime.Vec3 = .{ 0, 0, 9.81 },
    current: runtime.Vec3 = @splat(0),
    water_density: f32 = 1025,
    bounds: runtime.Bounds = .{},
    forces: []const runtime.Force = &.{ .gravity, .hydrodynamics, .thrusters },

    objects: [object_count]compile.BodySlot = undefined,
    local_bounds: [object_count]LocalBounds = undefined,
    robot_spawn_pose: ?runtime.Pose = null,
    thruster_len: u8,
    sensor_len: u8,
    tam_len: usize,
    hulls: [runtime.max_hulls]hydro.Hull = @splat(.{}),
    hull_blocks: [hull_block_total]hydro.Block = undefined,
    model: ?*Model = null,
    body_ids: [object_count]c_int = undefined,
    preset_robot: []const u8 = Configuration.sim_robot,
    preset_scene: []const u8 = Configuration.sim_scene,
    live: bool = false,
};

/// One runtime for one simulation: MuJoCo data and the mutable physics state.
/// Reads the shared compile-time scene in `SimulationWorldCompiled`.
pub const SimulationRuntime = struct {
    compiled: *const SimulationWorldCompiled,
    io: std.Io,
    allocator: std.mem.Allocator,

    data: ?*ModelData = null,
    states: [object_count]runtime.BodyState = undefined,
    contacts: std.ArrayList(runtime.Contact) = .empty,

    wrenches: [object_count]runtime.Wrench = undefined,
    fluid: [object_count]runtime.Wrench = undefined,
    previous_linear: [object_count]runtime.Vec3 = undefined,
    previous_angular: [object_count]runtime.Vec3 = undefined,
    scratch: [2 * object_count * @sizeOf(f32)]u8 align(@alignOf(f32)) = undefined,
    rotors: [Configuration.robot.thruster_count]runtime.RotorState = @splat(runtime.RotorState{ .omega = 0, .integral = 0, .torque = 0, .thrust = 0 }),
    commands: [Configuration.robot.thruster_count]f64 = @splat(0),
    tick: u64 = 0,
    realtime: bool,
    failed: bool = false,
    live: bool = false,
    started: std.Io.Clock.Timestamp,
};

pub const LocalBounds = struct { lo: Vector3, hi: Vector3 };

/// Load catalogs, build the scene, compile MuJoCo, and cache hulls. Call once per process.
pub fn SimulationWorldCompile(compiled: *Compiled, allocator: std.mem.Allocator) !void {
    compiled.* = .{
        .allocator = allocator,
        .thruster_len = 0,
        .sensor_len = 0,
        .tam_len = 0,
    };
    errdefer SimulationWorldCompiledDeinit(compiled);

    const robot_body = compile.bodySlot(&compiled.robot_catalog, robot_slot);
    const tam_len: usize = @intCast(robot_body.robot().thruster_children.count);
    if (tam_len == 0 or tam_len > Configuration.robot.thruster_count) return error.InvalidThrusterCount;
    compiled.tam_len = tam_len;

    var start: ?runtime.Pose = null;
    if (scene_preset) |preset| {
        if (std.mem.eql(u8, Configuration.sim_scene, "robosub_course"))
            start = .{ .pos = .{ 0, 2, 2 }, .quat = .{ 0, 0, 1, 0 } };
        for (compiled.objects[1..], 0..) |*body, i| {
            body.* = compile.bodySlot(&compiled.scene_catalog, preset.entity_start + @as(u32, @intCast(i)));
        }
    }

    {
        const entity = robot_body.robot();
        const thruster_count: usize = @intCast(entity.thruster_children.count);
        const compiled_hull_count: usize = @intCast(entity.hull_children.count);
        const sensor_count: usize = @intCast(entity.sensor_children.count);
        if (thruster_count > Configuration.robot.thruster_count or compiled_hull_count > runtime.max_hulls or sensor_count > 64)
            return error.SceneCapacity;

        compiled.objects[0] = robot_body;
        if (thruster_count > std.math.maxInt(u8)) return error.SceneCapacity;
        for (compiled.objects, 0..) |body, i| {
            const entity_len = if (body.robot_entities) |rows| rows.len else body.scene_entities.?.len;
            if (body.slot >= entity_len) return error.InvalidSlot;
            for (compiled.objects[i + 1 ..]) |other| {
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
        compiled.robot_spawn_pose = start;
        compiled.thruster_len = @intCast(thruster_count);
        compiled.sensor_len = @intCast(sensor_count);
    }
    if (tam_len != compiled.thruster_len) return error.InvalidThrusterCount;

    try buildMujocoModel(compiled);

    const robot = compiled.objects[0];
    const hulls = robot.robot().hull_children;
    var block_offset: usize = 0;
    for (0..hulls.count) |i| {
        const h = compile.childAt(compile.Hull, compiled.robot_catalog.column("hulls"), compiled.robot_catalog.column("link_head_references"), hulls, i);
        const vertices = compile.rna.vec3s(robot.positions, h.vertex_start, h.vertex_count);
        if (vertices.len % 3 != 0) return error.InvalidHull;
        const block_count = hull_block_counts[i];
        const blocks = compiled.hull_blocks[block_offset..][0..block_count];
        compiled.hulls[i] = hydro.Hull.initBlocks(blocks, vertices);
        block_offset += block_count;
    }

    for (compiled.objects, &compiled.local_bounds) |slot, *bounds| {
        bounds.* = .{ .lo = @splat(0), .hi = @splat(0) };
        if (slot.body().tracked != 0) objectBounds(slot, &bounds.lo, &bounds.hi);
    }

    compiled.live = true;
}

/// Release the shared MuJoCo model. Catalog tables and hull blocks stay in static storage.
pub fn SimulationWorldCompiledDeinit(compiled: *Compiled) void {
    if (compiled.model) |model| mj.mj_deleteModel(model);
    compiled.live = false;
    compiled.* = undefined;
}

/// Create one runtime instance that reads `compiled`.
pub fn SimulationRuntimeInit(world: *World, compiled: *const Compiled, allocator: std.mem.Allocator, io: std.Io) !void {
    if (!compiled.live) return error.SimulationNotInitialized;
    world.* = .{
        .compiled = compiled,
        .io = io,
        .allocator = allocator,
        .realtime = Configuration.sim_realtime,
        .started = undefined,
    };
    errdefer SimulationRuntimeDeinit(world);

    const m = compiled.model.?;
    world.data = mj.mj_makeData(m);
    if (world.data == null) return error.OutOfMemory;

    {
        const d = world.data.?;
        mj.mj_resetData(m, d);
        for (compiled.objects, 0..) |slot, i| {
            const e = slot.body();
            const pose = initialPose(compiled, i);
            const id: usize = @intCast(compiled.body_ids[i]);
            const motion: runtime.Motion = @enumFromInt(@intFromEnum(e.motion));
            if (motion == .dynamic) {
                const joint: usize = @intCast(m.body_jntadr[id]);
                const qa: usize = @intCast(m.jnt_qposadr[joint]);
                const va: usize = @intCast(m.jnt_dofadr[joint]);
                transform(d.qpos + qa, d.qpos + qa + 3, pose);
                const com: runtime.Pose = .{ .pos = vec3(e.com_pos), .quat = quat4(e.com_quat) };
                const offset = math.quaternionRotate(pose.quat, com.pos);
                const linear_vel = vec3(e.initial_velocity);
                const angular_vel = vec3(e.initial_angular_velocity);
                xyz(d.qvel + va, linear_vel - math.cross3f(angular_vel, offset));
                xyz(d.qvel + va + 3, math.quaternionRotate(math.quaternionConjugate(pose.quat), angular_vel));
            } else if (motion == .kinematic) {
                const k: usize = @intCast(m.body_mocapid[id]);
                transform(d.mocap_pos + 3 * k, d.mocap_quat + 4 * k, pose);
            }
        }
        mj.mj_forward(m, d);
        try readBodies(world);
    }

    world.tick = 0;
    world.rotors = @splat(runtime.RotorState{ .omega = 0, .integral = 0, .torque = 0, .thrust = 0 });
    world.commands = @splat(0);
    const zero_wrench = runtime.Wrench{ .id = 0, .force = @splat(0), .torque = @splat(0) };
    @memset(&world.fluid, zero_wrench);
    @memset(&world.wrenches, zero_wrench);
    try validateReadback(world);
    for (world.states, &world.previous_linear, &world.previous_angular) |body, *linear, *angular| {
        linear.* = body.linear_vel;
        angular.* = body.angular_vel;
    }
    world.started = .now(world.io, .awake);
    world.live = true;
}

/// Release this instance's MuJoCo data and physics buffers. The compiled scene stays live.
pub fn SimulationRuntimeDeinit(world: *World) void {
    if (world.live or world.data != null) {
        if (world.data) |data| mj.mj_deleteData(data);
        world.contacts.deinit(world.allocator);
    }
    world.live = false;
    world.* = undefined;
}

pub fn SimulationRuntimeTick(world: *World, thrusters: []const f64) !void {
    return advanceFrame(world, thrusters, true);
}

fn advanceFrame(world: *World, thrusters: []const f64, comptime allow_split: bool) !void {
    if (!world.live) return error.SimulationNotInitialized;
    const compiled = world.compiled;

    // Thruster commands come from the controller, normalized to [-1, 1].
    for (thrusters[0..compiled.tam_len]) |v| if (!std.math.isFinite(v) or v < -1 or v > 1) return error.InvalidThrust;
    for (thrusters[0..compiled.tam_len], 0..) |v, i| world.commands[i] = v;

    errdefer world.failed = true;
    const dt = timestep(world);
    const robot = compiled.objects[0];
    const robot_entity = robot.robot();
    const links = compiled.robot_catalog.column("link_head_references");
    const m = compiled.model.?;
    // mj_step2 would substitute Euler for RK4. Keep the full step in that case.
    const split = allow_split and m.opt.integrator != mj.mjINT_RK4;
    var prepared = false;
    for (0..frame_ticks) |substep| {
        if (world.failed) return error.SimulationFailed;
        if (world.tick == std.math.maxInt(u64)) return error.TickOverflow;
        const zero_wrench = runtime.Wrench{ .id = 0, .force = @splat(0), .torque = @splat(0) };
        for (&world.wrenches, compiled.objects) |*wrench, slot| {
            wrench.* = zero_wrench;
            wrench.id = slot.body().id;
        }
        for (world.states, &world.previous_linear, &world.previous_angular) |body, *linear, *angular| {
            linear.* = body.linear_vel;
            angular.* = body.angular_vel;
        }
        const bodies = world.states[0..];

        for (compiled.forces) |force| switch (force) {
            .gravity => {
                for (&world.wrenches, compiled.objects) |*wrench, slot| {
                    const e = slot.body();
                    if (e.motion == .dynamic)
                        wrench.force += compiled.gravity * splat(e.dry_mass - e.mass);
                }
            },
            .hydrodynamics => {
                const w = world.wrenches[0..];
                if (world.tick % compiled.hydro_period == 0) {
                    @memset(&world.fluid, zero_wrench);
                    var scratch = std.heap.FixedBufferAllocator.init(&world.scratch);
                    const minz = scratch.allocator().alloc(f32, w.len) catch |err| return stepFailed(world, err);
                    const maxz = scratch.allocator().alloc(f32, w.len) catch |err| return stepFailed(world, err);
                    @memset(minz, std.math.inf(f32));
                    @memset(maxz, -std.math.inf(f32));
                    var wet: [runtime.max_hulls]hydro.Extent = undefined;
                    var hull_poses: [runtime.max_hulls]runtime.Pose = undefined;
                    const robot_hull_count: usize = @intCast(robot_entity.hull_children.count);
                    for (0..robot_hull_count) |hi| {
                        const h = compile.childAt(compile.Hull, compiled.robot_catalog.column("hulls"), links, robot_entity.hull_children, hi);
                        const index = compile.sceneBodyIndex(links, h.scene_bodies);
                        const hull_pose = poseCompose(bodyPose(bodies[index]), .{ .pos = vec3(h.pos), .quat = quat4(h.quat) });
                        const positions = compile.rna.vec3s(robot.positions, h.vertex_start, h.vertex_count);
                        hull_poses[hi] = hull_pose;
                        wet[hi] = compiled.hulls[hi].immersion(hull_pose, positions);
                        minz[index] = @min(minz[index], wet[hi].lo);
                        maxz[index] = @max(maxz[index], wet[hi].hi);
                    }
                    for (w, 0..) |_, index| if (minz[index] > 0 and std.math.isFinite(minz[index])) {
                        const e = compiled.objects[index].body();
                        const body = bodies[index];
                        const pose = bodyPose(body);
                        addForce(
                            &world.fluid[index],
                            compiled.gravity * splat(-compiled.water_density * e.volume),
                            posePoint(pose, vec3(e.buoyancy)),
                            body.com,
                        );
                    };
                    for (0..robot_hull_count) |hi| {
                        const h = compile.childAt(compile.Hull, compiled.robot_catalog.column("hulls"), links, robot_entity.hull_children, hi);
                        const extent = wet[hi];
                        const index = compile.sceneBodyIndex(links, h.scene_bodies);
                        const body = bodies[index];
                        if (maxz[index] <= 0) continue;
                        const hull_pose = hull_poses[hi];
                        const out = &world.fluid[index];
                        if (minz[index] <= 0 and extent.hi > 0) {
                            const fraction = if (extent.lo > 0) 1 else extent.hi / (extent.hi - extent.lo);
                            addForce(
                                out,
                                compiled.gravity * splat(-fraction * h.volume * compiled.water_density),
                                posePoint(hull_pose, vec3(h.centroid)),
                                body.com,
                            );
                        }
                        const drag = compiled.hulls[hi].drag(hull_pose, body, compiled.current, minz[index] <= 0);
                        const rho = compiled.water_density;
                        const frame = math.quaternionMul(bodyPose(body).quat, quat4(h.coefficient_frame));
                        out.force += coefficients(drag.pressure_linear, frame, vec3(h.drag), 0.5 * rho) + coefficients(drag.skin_linear, frame, vec3(h.skin), rho);
                        out.torque += coefficients(drag.pressure_angular, frame, vec3(h.drag), 0.5 * rho) + coefficients(drag.skin_angular, frame, vec3(h.skin), rho);
                    }
                }
                for (w, 0..) |*wrench, index| {
                    wrench.force += world.fluid[index].force;
                    wrench.torque += world.fluid[index].torque;
                }
            },
            .thrusters => {
                for (0..compiled.thruster_len) |ti| {
                    const t = compile.childAt(compile.Thruster, compiled.robot_catalog.column("thrusters"), links, robot_entity.thruster_children, ti);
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
                    const p = posePoint(pose, vec3(t.position));
                    const axis = math.quaternionRotate(pose.quat, vec3(t.direction));
                    rotor.thrust = 0;
                    if (p[2] <= 0) {
                        rotor.torque = 0;
                        continue;
                    }
                    const inflow = math.dot3f(
                        axis,
                        body.linear_vel + math.cross3f(body.angular_vel, p - body.com) - compiled.current,
                    );
                    const n = rotor.omega / (2 * std.math.pi);
                    const d = t.diameter;
                    const rho: f64 = compiled.water_density;
                    const inflow64: f64 = @floatCast(inflow);
                    rotor.thrust = rho * d * d * d * @abs(n) * (d * t.thrust * n - t.thrust * inflow64);
                    rotor.torque = -rho * d * d * d * d * @abs(n) * (d * t.torque * n - t.torque * inflow64);
                    const wrench = &world.wrenches[index];
                    addForce(wrench, axis * splat(rotor.thrust), p, body.com);
                    wrench.torque += axis * splat(rotor.torque);
                }
            },
        };

        // MuJoCo step: apply the summed wrenches as external body forces.
        for (world.wrenches, compiled.objects) |wrench, slot| {
            if (wrench.id != slot.body().id or
                !finite3(wrench.force) or !finite3(wrench.torque))
                return stepFailed(world, error.InvalidWrench);
        }
        const d = world.data.?;
        @memset(d.xfrc_applied[0..@intCast(6 * m.nbody)], 0);
        for (world.wrenches, compiled.body_ids) |wrench, id| {
            const out = d.xfrc_applied + 6 * @as(usize, @intCast(id));
            xyz(out, wrench.force);
            xyz(out + 3, wrench.torque);
        }
        if (prepared) mj.mj_step2(m, d) else mj.mj_step(m, d);
        // The next step's position and velocity stages provide exactly the
        // post-integration state needed here. Only applied forces change before
        // step2. Finish the full forward pass at frame boundaries and whenever
        // contacts need solved forces for readback.
        prepared = split and substep + 1 < frame_ticks;
        if (prepared) {
            mj.mj_step1(m, d);
            if (d.ncon != 0) {
                mj.mj_forwardSkip(m, d, mj.mjSTAGE_VEL, 0);
                prepared = false;
            }
        } else {
            mj.mj_forward(m, d);
        }
        readBodies(world) catch |err| return stepFailed(world, err);
        world.tick += 1;

        validateReadback(world) catch |err| return stepFailed(world, err);
        const bounds = compiled.bounds;
        for (world.states) |body| {
            if (math.length3f(body.pose_pos) > bounds.position or
                math.length3f(body.linear_vel) > bounds.speed or
                math.length3f(body.angular_vel) > bounds.angular_speed)
            {
                return stepFailed(world, error.SimulationBoundsExceeded);
            }
        }
    }
    if (world.realtime) {
        const elapsed = world.started.untilNow(world.io).raw.toNanoseconds();
        const delay = @as(i96, @intCast(timestamp(world))) - elapsed;
        if (delay > 0) try std.Io.sleep(world.io, .fromNanoseconds(delay), .awake);
    }
}

pub fn bodyStates(world: *const World) []const runtime.BodyState {
    return &world.states;
}

/// Simulated seconds advanced by one `SimulationRuntimeTick`.
pub fn tickDuration(world: *const World) f64 {
    return frame_ticks * timestep(world);
}

fn stepFailed(world: *World, err: anyerror) error{SimulationFailed} {
    std.log.warn("simulator step failed: {s}", .{@errorName(err)});
    world.failed = true;
    return error.SimulationFailed;
}

fn timestep(world: *const World) f64 {
    return timestepCompiled(world.compiled);
}

fn timestepCompiled(compiled: *const Compiled) f64 {
    return @as(f64, @floatFromInt(compiled.dt_numerator)) / @as(f64, @floatFromInt(compiled.dt_denominator));
}

/// Simulated time of the current tick, in nanoseconds.
pub fn timestamp(world: *const World) u64 {
    return @intCast(@as(u128, world.tick) * world.compiled.dt_numerator * 1_000_000_000 / world.compiled.dt_denominator);
}

fn initialPose(compiled: *const Compiled, index: usize) runtime.Pose {
    if (index == 0) if (compiled.robot_spawn_pose) |pose| return pose;
    const row = compiled.objects[index].body();
    return .{ .pos = vec3(row.initial_pos), .quat = quat4(row.initial_quat) };
}

fn validateReadback(world: *const World) !void {
    for (world.states, world.compiled.objects) |body, object| {
        if (body.id != object.body().id or !finite3(body.linear_vel) or !finite3(body.angular_vel) or
            !finite3(body.com)) return error.InvalidBodyState;
        try validPose(bodyPose(body));
    }
    for (world.contacts.items) |contact| {
        if (!finite3(contact.position) or !finite3(contact.normal) or
            !std.math.isFinite(contact.normal_force)) return error.InvalidContact;
    }
}

// ---------------------------------------------------------------------------
// Catalog

fn catalogColumnElement(comptime FieldType: type) type {
    return switch (@typeInfo(FieldType)) {
        .pointer => |p| switch (p.size) {
            .slice => p.child,
            else => FieldType,
        },
        else => FieldType,
    };
}

const CatalogCursor = struct {
    bytes: []const u8,
    seek: usize = 0,

    fn take(self: *CatalogCursor, n: usize) []const u8 {
        const out = self.bytes[self.seek..][0..n];
        self.seek += n;
        return out;
    }

    fn takeByte(self: *CatalogCursor) u8 {
        return self.take(1)[0];
    }

    fn takeInt(self: *CatalogCursor, comptime T: type) T {
        return std.mem.readInt(T, self.take(@sizeOf(T))[0..@sizeOf(T)], .little);
    }
};

/// Columnar catalog on `backing`. Version byte plus type-hash u32, then each column: count, align, bytes.
fn parseCatalog(comptime bytes: []const u8, comptime Table: type) Table {
    var cursor = CatalogCursor{ .bytes = bytes };
    if (cursor.takeByte() != catalog_version) @compileError("unsupported catalog version");
    _ = cursor.takeInt(u32);

    var out: Table = .{ .backing = bytes };
    inline for (@typeInfo(Table).@"struct".field_names) |name| {
        if (comptime !std.mem.eql(u8, name, "backing")) {
            const T = catalogColumnElement(@FieldType(Table, name));
            const count = cursor.takeInt(u32);
            if (count == 0) {
                @field(out, name) = &.{};
            } else {
                const alignment = @alignOf(T);
                const mis = cursor.seek % alignment;
                if (mis != 0) _ = cursor.take(alignment - mis);
                const raw = cursor.take(@as(usize, count) * @sizeOf(T));
                @field(out, name) = @alignCast(std.mem.bytesAsSlice(T, raw));
            }
        }
    }
    return out;
}

fn findCatalogName(catalog: anytype, name: []const u8) ?u32 {
    const strings = catalog.strings;
    for (catalog.names) |entry| {
        const preset_name = strings[entry.name_offset..][0..entry.name_len];
        if (std.mem.eql(u8, name, preset_name)) return entry.entity_start;
    }
    return null;
}

fn findCatalogPreset(catalog: compile.SceneCatalog, name: []const u8) ?compile.Name {
    const strings = catalog.strings;
    for (catalog.names) |entry| {
        const preset_name = strings[entry.name_offset..][0..entry.name_len];
        if (std.mem.eql(u8, name, preset_name)) return entry;
    }
    return null;
}

// ---------------------------------------------------------------------------
// MuJoCo backend

/// Builds the shared MuJoCo model from the scene and allocates `body_ids` and `model`.
fn buildMujocoModel(compiled: *Compiled) !void {
    const allocator = compiled.allocator;
    const spec = mj.mj_makeSpec();
    if (spec == null) return error.OutOfMemory;
    defer mj.mj_deleteSpec(spec);
    spec.*.compiler.degree = if (@TypeOf(spec.*.compiler.degree) == bool) false else 0;
    spec.*.option.timestep = timestepCompiled(compiled);
    xyz(&spec.*.option.gravity, compiled.gravity);
    spec.*.option.integrator = mj.mjINT_IMPLICITFAST;
    spec.*.option.enableflags &= ~@as(c_int, mj.mjENBL_SLEEP);
    const root = mj.mjs_findBody(spec, "world");
    if (root == null) return error.MuJoCoRootMissing;
    var name_buffer: [80]u8 = undefined;
    for (compiled.objects, 0..) |slot, i| {
        const e = slot.body();
        const initial = initialPose(compiled, i);
        const body = mj.mjs_addBody(root, null);
        if (body == null) return error.OutOfMemory;
        _ = mj.mjs_setName(body.*.element, (try namePrint(&name_buffer, "b{d}", .{e.id})).ptr);
        transform(&body.*.pos, &body.*.quat, initial);
        const motion: runtime.Motion = @enumFromInt(@intFromEnum(e.motion));
        body.*.mocap = if (@TypeOf(body.*.mocap) == bool) motion == .kinematic else @intFromBool(motion == .kinematic);
        if (motion == .dynamic) {
            if (mj.mjs_addFreeJoint(body) == null) return error.OutOfMemory;
            body.*.explicitinertial = if (@TypeOf(body.*.explicitinertial) == bool) true else 1;
            const com: runtime.Pose = .{ .pos = vec3(e.com_pos), .quat = quat4(e.com_quat) };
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
            transform(&geom.*.pos, &geom.*.quat, .{ .pos = vec3(c.pos), .quat = quat4(c.quat) });
            geom.*.density = 0;
            geom.*.contype = @intFromBool(c.collisions != 0);
            geom.*.conaffinity = @intFromBool(c.collisions != 0);
            xyz(&geom.*.friction, .{ @floatCast(c.friction), 0, 0 });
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
                if (shape == .box) xyz(&geom.*.size, vec3(c.size)) else if (shape == .sphere) geom.*.size[0] = @floatCast(c.size[0]) else xyz(&geom.*.size, vec3(.{ c.size[0], c.size[2], 0 }));
            }
        }
    }
    compiled.model = mj.mj_compile(spec, null);
    if (compiled.model == null) {
        std.log.warn("MuJoCo compile: {s}", .{std.mem.span(mj.mjs_getError(spec))});
        return error.MuJoCoCompileFailed;
    }
    const m = compiled.model.?;
    for (compiled.objects, 0..) |slot, i| {
        const e = slot.body();
        const id = mj.mj_name2id(m, mj.mjOBJ_BODY, (try namePrint(&name_buffer, "b{d}", .{e.id})).ptr);
        if (id < 0) return error.MuJoCoBodyMissing;
        compiled.body_ids[i] = id;
        if (e.motion == .dynamic) xyz(m.body_inertia + 3 * @as(usize, @intCast(id)), vec3(e.inertia));
        const collider_count: usize = @intCast(e.collider_children.count);
        for (0..collider_count) |k| {
            const geom_id = mj.mj_name2id(m, mj.mjOBJ_GEOM, (try namePrint(&name_buffer, "g{d}_{d}", .{ i, k })).ptr);
            if (geom_id < 0) return error.MuJoCoGeomMissing;
        }
    }
    m.opt.integrator = switch (compiled.integrator) {
        .euler => mj.mjINT_EULER,
        .implicit => mj.mjINT_IMPLICIT,
        .rk4 => mj.mjINT_RK4,
        .default, .implicit_fast => mj.mjINT_IMPLICITFAST,
    };
    const constants = mj.mj_makeData(m);
    if (constants == null) return error.OutOfMemory;
    mj.mj_setConst(m, constants);
    mj.mj_deleteData(constants);
}

/// Copy refreshed body poses, velocities and solved contacts.
fn readBodies(world: *World) !void {
    const compiled = world.compiled;
    const m = compiled.model.?;
    const d = world.data.?;
    world.contacts.clearRetainingCapacity();
    for (&world.states, 0..) |*body_state, i| {
        const id: usize = @intCast(compiled.body_ids[i]);
        const p = d.xpos + 3 * id;
        const q = d.xquat + 4 * id;
        const com = d.xipos + 3 * id;
        var velocity: [6]f64 = undefined;
        mj.mj_objectVelocity(m, d, mj.mjOBJ_BODY, @intCast(id), &velocity, 0);
        body_state.* = .{
            .id = compiled.objects[i].body().id,
            .pose_pos = engine3(p),
            .pose_quat = .{ @floatCast(q[1]), @floatCast(q[2]), @floatCast(q[3]), @floatCast(q[0]) },
            .com = engine3(com),
            .linear_vel = .{ @floatCast(velocity[3]), @floatCast(velocity[4]), @floatCast(velocity[5]) },
            .angular_vel = .{ @floatCast(velocity[0]), @floatCast(velocity[1]), @floatCast(velocity[2]) },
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
            .position = engine3(&contact.pos[0]),
            .normal = engine3(&contact.frame[0]),
            .pad = 0,
            .normal_force = @floatCast(force[0]),
        });
    }
}

fn externalId(world: *const World, engine_id: c_int) u32 {
    for (world.compiled.body_ids, world.compiled.objects) |id, slot| {
        if (id == engine_id) return slot.body().id;
    }
    return std.math.maxInt(u32);
}

fn namePrint(buffer: []u8, comptime format: []const u8, args: anytype) ![:0]u8 {
    return std.mem.printSentinel(buffer, format, args, 0);
}
fn xyz(out: [*c]f64, vector: runtime.Vec3) void {
    inline for (0..3) |i| out[i] = @floatCast(vector[i]);
}
fn engine3(p: [*c]const f64) runtime.Vec3 {
    return .{ @floatCast(p[0]), @floatCast(p[1]), @floatCast(p[2]) };
}
inline fn splat(x: anytype) runtime.Vec3 {
    return @splat(@as(f32, @floatCast(x)));
}
fn transform(pos: [*c]f64, quat: [*c]f64, pose: runtime.Pose) void {
    xyz(pos, pose.pos);
    quat[0] = @floatCast(pose.quat[3]);
    quat[1] = @floatCast(pose.quat[0]);
    quat[2] = @floatCast(pose.quat[1]);
    quat[3] = @floatCast(pose.quat[2]);
}

// ---------------------------------------------------------------------------
// Forces

fn coefficients(force: runtime.Vec3, basis: runtime.Quat, cd: runtime.Vec3, scale: f32) runtime.Vec3 {
    const d = math.quaternionRotate(math.quaternionConjugate(basis), force);
    const len = math.length3f(d);
    const factor = if (len < 1.4901161193847656e-8) 0 else scale * (@abs(d[0]) * cd[0] + @abs(d[1]) * cd[1] + @abs(d[2]) * cd[2]) / len;
    return force * @as(runtime.Vec3, @splat(factor));
}

// ---------------------------------------------------------------------------
// Object geometry

fn extend(lo: *runtime.Vec3, hi: *runtime.Vec3, p: runtime.Vec3) void {
    inline for (0..3) |k| {
        lo[k] = @min(lo[k], p[k]);
        hi[k] = @max(hi[k], p[k]);
    }
}

fn objectBounds(slot: compile.BodySlot, lo: *runtime.Vec3, hi: *runtime.Vec3) void {
    @setFloatMode(.strict);
    lo.* = @splat(std.math.inf(f32));
    hi.* = @splat(-std.math.inf(f32));
    const collider_head = slot.body().collider_children;
    const count: usize = @intCast(collider_head.count);
    for (0..count) |ki| {
        const c = compile.childAt(compile.Collider, slot.colliders, slot.link_head_references, collider_head, ki);
        const pose: runtime.Pose = .{ .pos = vec3(c.pos), .quat = quat4(c.quat) };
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
                for (mesh.positions) |position| extend(lo, hi, posePoint(pose, vec3(position)));
            },
            else => {
                var size = vec3(c.size);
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

// ---------------------------------------------------------------------------
// Catalog [3]f32 / [4]f32 packed into the same f32 runtime vectors.

pub fn vec3(v: compile.Vec3f) runtime.Vec3 {
    return .{ v[0], v[1], v[2] };
}

pub fn quat4(v: compile.Quatf) runtime.Quat {
    return .{ v[0], v[1], v[2], v[3] };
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
    return .{ .pos = s.pose_pos, .quat = s.pose_quat };
}

fn addForce(w: *runtime.Wrench, f: runtime.Vec3, p: runtime.Vec3, com: runtime.Vec3) void {
    const arm = p - com;
    w.force += f;
    w.torque += math.cross3f(arm, f);
}
