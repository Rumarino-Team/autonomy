//! Simulator ABI: `compile` = on-disk catalog columns; `runtime` = in-session physics and sensor types.
const std = @import("std");
const runtime_math = @import("../math.zig");

/// Embedded catalog column types (`robots.bin` / `scenes.bin`). No dependency on runtime `math`.
pub const compile = struct {
    pub const Vec3f = [3]f32;
    pub const Quatf = [4]f32;
    pub const nil: u32 = std.math.maxInt(u32);
    /// Subslice of `link_head_references` for one adjacency list.
    pub const LinkHead = extern struct {
        start: u32 = 0,
        count: u32 = 0,
    };

    pub fn headSlice(link_head_references: []const u32, head: LinkHead) []const u32 {
        if (head.count == 0) return &.{};
        if (@as(u64, head.start) + head.count > link_head_references.len) return &.{};
        return link_head_references[head.start..][0..head.count];
    }

    pub fn childAt(comptime Row: type, rows: []const Row, link_head_references: []const u32, head: LinkHead, nth: usize) *const Row {
        const indices = headSlice(link_head_references, head);
        if (nth >= indices.len) unreachable;
        return &rows[indices[nth]];
    }

    pub fn sceneBodyIndex(link_head_references: []const u32, head: LinkHead) u32 {
        const parents = headSlice(link_head_references, head);
        if (parents.len == 0) return 0;
        return parents[0];
    }

    pub const MotionKind = enum(u32) {
        static = 0,
        dynamic = 1,
        kinematic = 2,
    };

    /// Scene preset body row. Display names live in the catalog `names` column only.
    pub const SceneEntity = extern struct {
        id: u32,
        cls: u32,
        motion: MotionKind,
        tracked: u8,
        pad0: [3]u8 = .{ 0, 0, 0 },
        mass: f64,
        inertia: [3]f32,
        pad1: u32 = 0,
        com_pos: [3]f32,
        com_quat: [4]f32,
        initial_pos: [3]f32,
        initial_quat: [4]f32,
        initial_velocity: [3]f32,
        initial_angular_velocity: [3]f32,
        dry_mass: f64,
        volume: f64,
        buoyancy: [3]f32,
        collider_children: LinkHead = .{},
    };

    /// Robot catalog body row: shared `scene` fields plus robot-only child tables.
    pub const RobotEntity = extern struct {
        scene: SceneEntity,
        thruster_children: LinkHead = .{},
        hull_children: LinkHead = .{},
        sensor_children: LinkHead = .{},
    };

    pub const ShapeKind = enum(u32) {
        box = 0,
        sphere = 1,
        cylinder = 2,
        mesh = 3,
    };

    pub const Collider = extern struct {
        entity_parents: LinkHead = .{},
        shape: ShapeKind,
        collisions: u8,
        pad0: [3]u8,
        pos: [3]f32,
        quat: [4]f32,
        size: [3]f32,
        drag: [3]f32,
        skin: [3]f32,
        pad1: u32,
        friction: f64,
        restitution: f64,
        vertex_start: u32,
        vertex_count: u32,
        triangle_start: u32,
        triangle_count: u32,
    };

    pub const Thruster = extern struct {
        entity_parents: LinkHead = .{},
        scene_bodies: LinkHead = .{},
        position: Vec3f,
        direction: Vec3f,
        max_rpm: f64,
        diameter: f64,
        thrust: f64,
        torque: f64,
        inertia: f64,
        kp: f64,
        ki: f64,
        command_sign: f64,
    };

    pub const SensorKind = enum(u32) {
        pose = 0,
        imu = 1,
        pressure = 2,
        camera = 3,
    };

    pub const Hull = extern struct {
        entity_parents: LinkHead = .{},
        scene_bodies: LinkHead = .{},
        pos: [3]f32,
        quat: [4]f32,
        drag: [3]f32,
        skin: [3]f32,
        centroid: [3]f32,
        coefficient_frame: [4]f32,
        volume: f64,
        vertex_start: u32,
        vertex_count: u32,
    };

    pub const Sensor = extern struct {
        entity_parents: LinkHead = .{},
        scene_bodies: LinkHead = .{},
        id: u32,
        enabled: u8,
        pad0: [3]u8,
        period_ticks: u32,
        pos: [3]f32,
        quat: [4]f32,
        kind: SensorKind,
        position_axes: u8,
        attitude_axes: u8,
        pad1: u16,
        width: u32,
        height: u32,
        horizontal_fov: f64,
        near_range: f64,
        far_range: f64,
    };

    pub const Name = extern struct {
        name_offset: u32,
        name_len: u32,
        entity_start: u32,
        entity_count: u32,
    };

    pub const RobotCatalog = struct {
        backing: []const u8 = &.{},
        strings: []const u8 = &.{},
        link_head_references: []const u32 = &.{},
        entities: []const RobotEntity = &.{},
        colliders: []const Collider = &.{},
        thrusters: []const Thruster = &.{},
        hulls: []const Hull = &.{},
        sensors: []const Sensor = &.{},
        positions: []const f32 = &.{},
        triangle_indices: []const u32 = &.{},
        names: []const Name = &.{},

        pub fn column(self: *const RobotCatalog, comptime name: []const u8) @FieldType(RobotCatalog, name) {
            return @field(self, name);
        }
    };

    pub const SceneCatalog = struct {
        backing: []const u8 = &.{},
        strings: []const u8 = &.{},
        link_head_references: []const u32 = &.{},
        entities: []const SceneEntity = &.{},
        colliders: []const Collider = &.{},
        positions: []const f32 = &.{},
        triangle_indices: []const u32 = &.{},
        names: []const Name = &.{},

        pub fn column(self: *const SceneCatalog, comptime name: []const u8) @FieldType(SceneCatalog, name) {
            return @field(self, name);
        }
    };

    pub const Triangle = struct { a: u32, b: u32, c: u32 };

    /// Catalog row/column helpers for mesh subslices.
    pub const rna = struct {
        /// `start` / `count` are vertex indices (3 f32 each) into the flat `positions` column.
        pub fn vec3s(positions: []const f32, start: u32, count: u32) []const [3]f32 {
            if (count == 0) return &.{};
            const base = @as(usize, start) * 3;
            const end = base + @as(usize, count) * 3;
            if (end > positions.len) return &.{};
            const slice = positions[base..end];
            return @alignCast(std.mem.bytesAsSlice([3]f32, std.mem.sliceAsBytes(slice)));
        }

        pub fn triangles(indices: []const u32, start: u32, count: u32) []const Triangle {
            if (count == 0) return &.{};
            const base = @as(usize, start) * 3;
            const end = base + @as(usize, count) * 3;
            if (end > indices.len) return &.{};
            const triples = indices[base..end];
            return @alignCast(std.mem.bytesAsSlice(Triangle, std.mem.sliceAsBytes(triples)));
        }
    };

    /// Geometry columns for one simulated body (robot catalog or scene catalog row).
    pub const BodySlot = struct {
        strings: []const u8,
        link_head_references: []const u32,
        robot_entities: ?[]const RobotEntity = null,
        scene_entities: ?[]const SceneEntity = null,
        colliders: []const Collider,
        positions: []const f32,
        triangle_indices: []const u32,
        slot: u32,

        pub fn body(self: BodySlot) *const SceneEntity {
            if (self.scene_entities) |rows| return &rows[self.slot];
            return &self.robot_entities.?[self.slot].scene;
        }

        pub fn robot(self: BodySlot) *const RobotEntity {
            return &self.robot_entities.?[self.slot];
        }
    };

    pub fn bodySlot(catalog: anytype, slot: u32) BodySlot {
        const T = @TypeOf(catalog.*);
        const shared = .{
            .strings = catalog.column("strings"),
            .link_head_references = catalog.column("link_head_references"),
            .colliders = catalog.column("colliders"),
            .positions = catalog.column("positions"),
            .triangle_indices = catalog.column("triangle_indices"),
            .slot = slot,
        };
        return switch (T) {
            RobotCatalog => .{
                .strings = shared.strings,
                .link_head_references = shared.link_head_references,
                .robot_entities = catalog.column("entities"),
                .scene_entities = null,
                .colliders = shared.colliders,
                .positions = shared.positions,
                .triangle_indices = shared.triangle_indices,
                .slot = shared.slot,
            },
            SceneCatalog => .{
                .strings = shared.strings,
                .link_head_references = shared.link_head_references,
                .robot_entities = null,
                .scene_entities = catalog.column("entities"),
                .colliders = shared.colliders,
                .positions = shared.positions,
                .triangle_indices = shared.triangle_indices,
                .slot = shared.slot,
            },
            else => @compileError("bodySlot expects RobotCatalog or SceneCatalog"),
        };
    }
};

/// Runtime simulator value types used by the session and physics backend.
pub const runtime = struct {
    const default_pose = Pose{ .pos = @splat(0), .quat = .{ 0, 0, 0, 1 } };

    pub const BodyState = struct {
        id: u32,
        pose_pos: Vec3,
        pose_quat: Quat,
        com: Vec3,
        linear_vel: Vec3,
        angular_vel: Vec3,
    };

    pub const Wrench = struct {
        id: u32,
        force: Vec3,
        torque: Vec3,
    };

    pub const RotorState = extern struct {
        omega: f64,
        integral: f64,
        torque: f64,
        thrust: f64,
    };

    pub const Contact = struct {
        a: u32,
        b: u32,
        position: Vec3,
        normal: Vec3,
        pad: u32,
        normal_force: f32,
    };

    pub const Vec3 = runtime_math.Vector3f;
    pub const Quat = runtime_math.Quaternionf;
    pub const Pose = runtime_math.Pose;

    pub const max_hulls = 5;

    pub const Mesh = struct {
        positions: []const compile.Vec3f,
        triangles: []const compile.Triangle,
    };
    pub const Shape = union(enum) { box, sphere, cylinder, mesh: Mesh };
    pub const ColliderInput = struct {
        shape: Shape = .box,
        collisions: bool = true,
        pose: Pose = default_pose,
        size: Vec3 = @splat(1),
        drag: Vec3 = @splat(0),
        skin: Vec3 = @splat(0),
        friction: f64 = 0.5,
        restitution: f64 = 0,
    };

    pub const Motion = enum { static, dynamic, kinematic };

    pub const Integrator = enum { default, euler, implicit, implicit_fast, rk4 };
    pub const Bounds = struct {
        position: f32 = 10000,
        speed: f32 = 1000,
        angular_speed: f32 = 1000,
    };
    pub const Settings = struct {
        dt_numerator: u32 = 1,
        dt_denominator: u32 = 360,
        integrator: Integrator = .default,
        hydro_period: u32 = 7,
        gravity: Vec3 = .{ 0, 0, 9.81 },
        current: Vec3 = @splat(0),
        water_density: f32 = 1025,
        bounds: Bounds = .{},

        pub fn timestep(self: Settings) f64 {
            return @as(f64, @floatFromInt(self.dt_numerator)) / @as(f64, @floatFromInt(self.dt_denominator));
        }
    };
    pub const Force = enum { gravity, hydrodynamics, thrusters };
};