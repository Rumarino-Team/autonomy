const Scene = @This();
const std = @import("std");
const abi = @import("Abi.zig");
const runtime = abi.runtime;
const compile = abi.compile;
const sim = @import("support.zig");

allocator: std.mem.Allocator,
settings: runtime.Settings,
robot_catalog: *const compile.RobotCatalog,
objects: []const compile.BodySlot,
robot_spawn_pose: ?runtime.Pose = null,
thruster_len: u8,
sensor_len: u8,
routing: runtime.Routing,
forces: []const runtime.Force = &.{ .gravity, .hydrodynamics, .thrusters },

pub fn robot(self: *const Scene) compile.BodySlot {
    return self.objects[0];
}

pub fn init(
    allocator: std.mem.Allocator,
    robot_catalog: *const compile.RobotCatalog,
    robot_slot: compile.BodySlot,
    start: ?runtime.Pose,
    additional: []const compile.BodySlot,
    settings: runtime.Settings,
) !Scene {
    if (additional.len >= 4096) return error.SceneCapacity;
    const entity = robot_slot.robot();
    const thruster_count: usize = @intCast(entity.thruster_children.count);
    const hull_count: usize = @intCast(entity.hull_children.count);
    const sensor_count: usize = @intCast(entity.sensor_children.count);
    if (thruster_count > runtime.thruster_count or hull_count > runtime.max_hulls or sensor_count > 64)
        return error.SceneCapacity;

    const objects = try allocator.alloc(compile.BodySlot, additional.len + 1);
    errdefer allocator.free(objects);
    objects[0] = robot_slot;
    @memcpy(objects[1..], additional);
    if (thruster_count > std.math.maxInt(u8)) return error.SceneCapacity;
    var scene: Scene = .{
        .allocator = allocator,
        .settings = settings,
        .robot_catalog = robot_catalog,
        .objects = objects,
        .robot_spawn_pose = start,
        .thruster_len = @intCast(thruster_count),
        .sensor_len = @intCast(sensor_count),
        .routing = .initFill(null),
    };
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
    buildSensorRouting(&scene);
    return scene;
}

pub fn deinit(self: *Scene) void {
    self.allocator.free(self.objects);
    self.* = undefined;
}

pub fn initialPose(self: *const Scene, index: usize) runtime.Pose {
    if (index == 0) if (self.robot_spawn_pose) |pose| return pose;
    const row = self.objects[index].body();
    return .{ .pos = sim.fromAbi3(row.initial_pos), .quat = sim.fromAbi4(row.initial_quat) };
}

pub fn centerOfMass(self: *const Scene, index: usize) runtime.Pose {
    const row = self.objects[index].body();
    return .{ .pos = sim.fromAbi3(row.com_pos), .quat = sim.fromAbi4(row.com_quat) };
}

fn buildSensorRouting(self: *Scene) void {
    const robot_slot = self.robot();
    const robot_entity = robot_slot.robot();
    for (0..self.sensor_len) |index| {
        const sensor = compile.childAt(compile.Sensor, self.robot_catalog.column("sensors"), self.robot_catalog.column("link_head_references"), robot_entity.sensor_children, index);
        const kind: runtime.SensorKind = @enumFromInt(@intFromEnum(sensor.kind));
        self.routing.set(kind, @fromBackingInt(@intCast(index)));
    }
}