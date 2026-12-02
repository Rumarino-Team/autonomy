//! In-process simulation session: scene ownership, physics, and mission frames.
const std = @import("std");
const Auv = @import("../Auv.zig");
const math = @import("../math.zig");
const Scene = @import("Scene.zig");
const migrator = @import("BinaryMigrator.zig");
const sim = @import("support.zig");
const MissionConfig = @import("../MissionConfig.zig");
const MujocoBackend = @import("mujoco.zig").MujocoBackend;
const forces = @import("forces.zig");
const Sensors = @import("sensors.zig");
const abi = @import("Abi.zig");
const runtime = abi.runtime;
const compile = abi.compile;

comptime {
    const file = @embedFile("schema_history.bin");
    var aligned: [file.len]u8 align(@alignOf(u64)) = undefined;
    @memcpy(aligned[0..], file);
    migrator.assertHistoryMatches(compile.RobotCatalog, &aligned);
    migrator.assertHistoryMatches(compile.SceneCatalog, &aligned);
}

pub const Session = @This();

const frame_ticks = 8;

io: std.Io,
robot_catalog: compile.RobotCatalog,
scene_catalog: compile.SceneCatalog,
scene: Scene,
backend: MujocoBackend,
sensors: Sensors,
wrenches: []runtime.Wrench,
fluid: []runtime.Wrench,
previous_linear: []compile.Vec3f,
    previous_angular: []compile.Vec3f,
scratch: []align(@alignOf(f64)) u8,
thruster_len: u8,
rotors: [runtime.thruster_count]runtime.RotorState = @splat(runtime.RotorState{ .omega = 0, .integral = 0, .torque = 0, .thrust = 0 }),
preset_robot: []const u8 = "",
preset_scene: []const u8 = "",
commands: runtime.ThrusterCommands = @splat(0),
tick: u64 = 0,
realtime: bool,
tam_len: usize,
failed: bool = false,
live: bool = false,
started: std.Io.Clock.Timestamp,

pub fn init(self: *Session, allocator: std.mem.Allocator, io: std.Io, config: *const MissionConfig.MissionConfig, tam_len: usize, realtime: bool) !void {
    const robot_name = config.sim_robot.slice() catch return error.InvalidPath;
    const scene_name = config.sim_scene.slice() catch return error.InvalidPath;
    if (tam_len == 0 or tam_len > MissionConfig.thruster_count) return error.InvalidThrusterCount;
    self.* = .{
        .io = io,
        .robot_catalog = .{},
        .scene_catalog = .{},
        .scene = undefined,
        .backend = undefined,
        .sensors = undefined,
        .wrenches = undefined,
        .fluid = undefined,
        .previous_linear = undefined,
        .previous_angular = undefined,
        .scratch = undefined,
        .thruster_len = 0,
        .realtime = realtime,
        .tam_len = tam_len,
        .started = undefined,
    };
    self.robot_catalog = try migrator.readCatalog(compile.RobotCatalog, migrator.alignedEmbed(@embedFile("robots.bin")));
    self.scene_catalog = switch (config.sim_scene_catalog) {
        .embedded_bin => try migrator.readCatalog(compile.SceneCatalog, migrator.alignedEmbed(@embedFile("scenes.bin"))),
        .file => blk: {
            const path = config.sim_scene_catalog_path.slice() catch return error.InvalidPath;
            if (path.len == 0) return error.MissingSceneCatalogPath;
            const bytes = try std.Io.Dir.cwd().readFileAllocOptions(io, path, allocator, .limited(std.math.maxInt(usize)), .of(u64), null);
            break :blk try migrator.readCatalog(compile.SceneCatalog, bytes);
        },
    };

    const robot_slot = find_robot: {
        const strings = self.robot_catalog.column("strings");
        for (self.robot_catalog.column("names")) |name| {
            const preset_name = strings[name.name_offset..][0..name.name_len];
            if (std.mem.eql(u8, robot_name, preset_name)) break :find_robot name.entity_start;
        }
        return error.UnknownSimRobot;
    };
    const robot = compile.bodySlot(&self.robot_catalog, robot_slot);
    if (robot.robot().thruster_children.count != tam_len) return error.InvalidThrusterCount;
    const selected_scene = if (std.mem.eql(u8, scene_name, "robot_only"))
        try Scene.init(allocator, &self.robot_catalog, robot, null, &.{}, .{})
    else blk: {
        const preset = find_preset: {
            const strings = self.scene_catalog.column("strings");
            for (self.scene_catalog.column("names")) |name| {
                const preset_name = strings[name.name_offset..][0..name.name_len];
                if (std.mem.eql(u8, scene_name, preset_name)) break :find_preset name;
            }
            return error.UnknownSimScene;
        };
        const start: ?runtime.Pose = if (std.mem.eql(u8, scene_name, "robosub_course"))
            .{ .pos = .{ 0, 2, 2 }, .quat = .{ 0, 0, 1, 0 } }
        else
            null;
        const extras = try allocator.alloc(compile.BodySlot, preset.entity_count);
        for (extras, 0..) |*body, i| {
            body.* = compile.bodySlot(&self.scene_catalog, preset.entity_start + @as(u32, @intCast(i)));
        }
        break :blk try Scene.init(allocator, &self.robot_catalog, robot, start, extras, .{});
    };
    self.scene = selected_scene;
    if (tam_len != self.scene.thruster_len) return error.InvalidThrusterCount;
    self.preset_robot = try allocator.dupe(u8, robot_name);
    self.preset_scene = try allocator.dupe(u8, scene_name);
    const scene = &self.scene;
    const physics_allocator = scene.allocator;
    self.backend = try MujocoBackend.init(physics_allocator, scene);
    errdefer self.backend.deinit();
    self.sensors = try Sensors.init(physics_allocator, scene);
    errdefer {
        self.sensors.deinit(physics_allocator);
        self.backend.deinit();
    }
    self.thruster_len = scene.thruster_len;
    const count = scene.objects.len;
    self.wrenches = try physics_allocator.alloc(runtime.Wrench, count);
    self.fluid = try physics_allocator.alloc(runtime.Wrench, count);
    self.previous_linear = try physics_allocator.alloc(compile.Vec3f, count);
    self.previous_angular = try physics_allocator.alloc(compile.Vec3f, count);
    // Hydrodynamics uses two temporary f64 extents per body.
    self.scratch = try physics_allocator.alignedAlloc(u8, .of(f64), 2 * count * @sizeOf(f64));
    try self.initializeTick();
    self.started = .now(self.io, .awake);
    self.live = true;
}

/// Releases MuJoCo handles only; Zig allocations live until the mission arena resets.
pub fn deinit(self: *Session) void {
    if (!self.live) {
        self.* = undefined;
        return;
    }
    const allocator = self.scene.allocator;
    self.sensors.deinit(allocator);
    self.backend.deinit();
    self.live = false;
    self.* = undefined;
}

pub fn setThrusters(self: *Session, values: *const runtime.ThrusterCommandInput) !void {
    for (values[0..self.tam_len]) |v| if (!std.math.isFinite(v) or v < -1 or v > 1) return error.InvalidThrust;
    for (values[0..self.tam_len], 0..) |v, i| self.commands[i] = v;
}

pub fn timestamp(self: *const Session) u64 {
    return @intCast(@as(u128, self.tick) * self.scene.settings.dt_numerator * 1_000_000_000 / self.scene.settings.dt_denominator);
}

pub fn reset(self: *Session, states: ?[]const runtime.BodyState) !void {
    try self.backend.reset(states);
    try self.initializeTick();
}

fn framePose(p: runtime.Pose) math.Pose {
    return .{ .pos = p.pos, .quat = p.quat };
}

fn initializeTick(self: *Session) !void {
    self.tick = 0;
    self.rotors = @splat(runtime.RotorState{ .omega = 0, .integral = 0, .torque = 0, .thrust = 0 });
    self.commands = @splat(0);
    const zero_wrench = runtime.Wrench{ .id = 0, .force = @splat(0), .torque = @splat(0) };
    @memset(self.fluid, zero_wrench);
    @memset(self.wrenches, zero_wrench);
    try self.validateReadback();
    self.saveVelocities();
    self.refreshSensors();
}

fn validateReadback(self: *const Session) !void {
    for (self.backend.states, self.scene.objects) |body, object| {
        if (body.id != object.body().id or !sim.finite3(sim.fromAbi3(body.linear_vel)) or !sim.finite3(sim.fromAbi3(body.angular_vel)) or
            !sim.finite3(sim.fromAbi3(body.com))) return error.InvalidBodyState;
        try sim.validPose(sim.bodyPose(body));
    }
    for (self.backend.contacts.items) |contact| {
        if (!sim.finite3(sim.fromAbi3(contact.position)) or !sim.finite3(sim.fromAbi3(contact.normal)) or
            !std.math.isFinite(contact.normal_force)) return error.InvalidContact;
    }
}

fn saveVelocities(self: *Session) void {
    for (self.backend.states, self.previous_linear, self.previous_angular) |body, *linear, *angular| {
        linear.* = body.linear_vel;
        angular.* = body.angular_vel;
    }
}

pub fn refreshSensors(self: *Session) void {
    Sensors.sample(self);
}

/// The detection slice is valid until the next step, reset, or deinit.
pub fn observation(self: *const Session) runtime.Observation {
    return self.sensors.observation;
}

pub fn bodyStates(self: *const Session) []const runtime.BodyState {
    return self.backend.states;
}

pub fn nextFrame(self: *Session, out: *Auv.Frame) !void {
    errdefer self.failed = true;
    for (0..frame_ticks) |_| {
        if (self.failed) return error.SimulationFailed;
        if (self.tick == std.math.maxInt(u64)) return error.TickOverflow;
        const zero_wrench = runtime.Wrench{ .id = 0, .force = @splat(0), .torque = @splat(0) };
        for (self.wrenches, self.scene.objects) |*wrench, slot| {
            wrench.* = zero_wrench;
            wrench.id = slot.body().id;
        }
        self.saveVelocities();
        for (self.scene.forces) |force| forces.evaluate(force, self) catch |err| {
            std.log.warn("simulator step failed: {s}", .{@errorName(err)});
            self.failed = true;
            return error.SimulationFailed;
        };
        self.backend.step(self.wrenches) catch |err| {
            std.log.warn("simulator step failed: {s}", .{@errorName(err)});
            self.failed = true;
            return error.SimulationFailed;
        };
        self.tick += 1;
        self.validateReadback() catch |err| {
            std.log.warn("simulator step failed: {s}", .{@errorName(err)});
            self.failed = true;
            return error.SimulationFailed;
        };
        const bounds = self.scene.settings.bounds;
        for (self.backend.states) |body| {
            if (math.length3f(sim.fromAbi3(body.pose_pos)) > bounds.position or
                math.length3f(sim.fromAbi3(body.linear_vel)) > bounds.speed or
                math.length3f(sim.fromAbi3(body.angular_vel)) > bounds.angular_speed)
            {
                std.log.warn("simulator step failed: {s}", .{@errorName(error.SimulationBoundsExceeded)});
                self.failed = true;
                return error.SimulationFailed;
            }
        }
        self.refreshSensors();
    }
    if (self.realtime) {
        const elapsed = self.started.untilNow(self.io).raw.toNanoseconds();
        const delay = @as(i96, @intCast(self.timestamp())) - elapsed;
        if (delay > 0) try std.Io.sleep(self.io, .fromNanoseconds(delay), .awake);
    }
    const obs = self.observation();
    out.* = std.mem.zeroes(Auv.Frame);
    out.timestamp = self.timestamp();
    out.camera_pose = framePose(obs.body);
    out.position_ok = .{ .x = obs.position_axes & 1 != 0, .y = obs.position_axes & 2 != 0, .z = obs.position_axes & 4 != 0 };
    out.attitude_ok = .{ .x = obs.attitude_axes & 1 != 0, .y = obs.attitude_axes & 2 != 0, .z = obs.attitude_axes & 4 != 0 };
    out.imu_quat = obs.imu;
    out.accel = obs.accel;
    out.gyro = obs.gyro;
    out.pressure_depth = @floatCast(obs.depth);
    out.pressure_depth_ok = obs.depth_ok;
    out.image_width = obs.image_width;
    out.image_height = obs.image_height;
    for (obs.objects[0..@min(obs.objects.len, Auv.Frame.max_objects)], 0..) |object, i| {
        if (object.cls > 255) return error.InvalidObjectClass;
        out.objects[i] = .{ .bbox = .{ .pose = framePose(object.pose), .size = object.size }, .id = object.id, .cls = @intCast(object.cls) };
        out.objects2d[i] = .{ .top_left = .{ .x = object.x0, .y = object.y0 }, .bottom_right = .{ .x = object.x1, .y = object.y1 }, .id = object.id, .cls = @intCast(object.cls) };
        out.objects_len += 1;
        out.objects2d_len += 1;
    }
}

pub fn snapshot(self: *const Session, allocator: std.mem.Allocator) ![]align(@alignOf(u64)) u8 {
    if (self.backend.contacts.items.len > runtime.max_snapshot_contacts) return error.TooManyContacts;
    if (self.preset_robot.len > std.math.maxInt(u8) or self.preset_scene.len > std.math.maxInt(u8)) return error.NameTooLong;

    const strings_buf = try allocator.alloc(u8, self.preset_robot.len + self.preset_scene.len);
    defer allocator.free(strings_buf);
    @memcpy(strings_buf[0..self.preset_robot.len], self.preset_robot);
    @memcpy(strings_buf[self.preset_robot.len..], self.preset_scene);

    const meta = runtime.SessionMeta{
        .tick = self.tick,
        .thruster_len = self.thruster_len,
        .robot_name_len = @intCast(self.preset_robot.len),
        .scene_name_len = @intCast(self.preset_scene.len),
        .pad0 = .{ 0, 0, 0, 0, 0 },
        .commands = self.commands,
    };
    return migrator.writeAlloc(allocator, runtime.SessionSnapshot, .{
        .strings = strings_buf,
        .meta = @as([]const runtime.SessionMeta, &.{meta}),
        .robot_catalog = self.robot_catalog.backing,
        .scene_catalog = self.scene_catalog.backing,
        .body_states = self.backend.states,
        .wrenches = self.wrenches,
        .fluid = self.fluid,
        .previous_linear = self.previous_linear,
        .previous_angular = self.previous_angular,
        .rotors = self.rotors[0..],
        .contacts = self.backend.contacts.items,
    });
}

pub fn restoreSnapshot(self: *Session, bytes: []const u8) !void {
    var reader = std.Io.Reader.fixed(bytes);
    var snap: runtime.SessionSnapshot = .{ .backing = bytes };
    try migrator.readTables(&reader, runtime.SessionSnapshot, &snap);
    if (snap.meta.len != 1) return error.InvalidSession;
    const meta = snap.meta[0];
    if (snap.strings.len != meta.robot_name_len + meta.scene_name_len) return error.InvalidSession;
    if (!std.mem.eql(u8, snap.strings[0..meta.robot_name_len], self.preset_robot) or
        !std.mem.eql(u8, snap.strings[meta.robot_name_len..][0..meta.scene_name_len], self.preset_scene))
        return error.SnapshotMismatch;

    if (snap.body_states.len != self.backend.states.len or
        snap.wrenches.len != self.wrenches.len or
        snap.fluid.len != self.fluid.len or
        snap.previous_linear.len != self.previous_linear.len or
        snap.previous_angular.len != self.previous_angular.len)
        return error.SnapshotMismatch;

    try self.backend.reset(snap.body_states);
    @memcpy(self.wrenches, snap.wrenches);
    @memcpy(self.fluid, snap.fluid);
    @memcpy(self.previous_linear, snap.previous_linear);
    @memcpy(self.previous_angular, snap.previous_angular);
    const rotor_count = @min(snap.rotors.len, self.rotors.len);
    @memcpy(self.rotors[0..rotor_count], snap.rotors[0..rotor_count]);
    self.tick = meta.tick;
    self.commands = meta.commands;
    self.thruster_len = meta.thruster_len;
    self.backend.contacts.clearRetainingCapacity();
    try self.backend.contacts.appendSlice(self.scene.allocator, snap.contacts);
    self.refreshSensors();
}
