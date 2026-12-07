const std = @import("std");
const math = @import("math.zig");
const bc = @import("BodyControl.zig");
const Auv = @import("Auv.zig");
const runtime = @import("runtime.zig");
const C = @import("Context.zig");

pub const RobotId = enum { hydrus, proteus };

const hydrus_tam = [_]math.Vector6f{
    .{ -2.4142, 1.0, 0.0, 0.0, 0.0, 1.0 },
    .{ 2.4142, 1.0, 0.0, 0.0, 0.0, -1.0 },
    .{ -2.4142, -1.0, 0.0, 0.0, 0.0, -1.0 },
    .{ 2.4142, -1.0, 0.0, 0.0, 0.0, 1.0 },
    .{ 0.0, 0.0, -1.0, -1.0, 1.0, 0.0 },
    .{ 0.0, 0.0, -1.0, -1.0, -1.0, 0.0 },
    .{ 0.0, 0.0, -1.0, 1.0, 1.0, 0.0 },
    .{ 0.0, 0.0, -1.0, 1.0, -1.0, 0.0 },
};

const proteus_tam = [_]math.Vector6f{
    .{ 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 },
    .{ 0.0, 1.0, 0.0, 0.0, 0.0, -1.0 },
    .{ 0.0, 0.0, -1.0, 1.0, 1.0, 0.0 },
    .{ 0.0, 0.0, -1.0, 1.0, -1.0, 0.0 },
    .{ 0.0, 0.0, -1.0, -1.0, 1.0, 0.0 },
    .{ 0.0, 0.0, -1.0, -1.0, -1.0, 0.0 },
};

const hydrus_odometry = C.OdometryPid{
    .rotation_gate = 0.292699081688714,
    .kp = .{ 1.0, 0.7, 1.1, 3.0, 6.0, 8.0 },
    .ki = .{ 0.0, 0.0, 0.4, 1.0, 1.0, 0.0 },
    .kd = .{ 0.3, 0.3, 0.35, 3.3, 6.2, 8.0 },
};

const proteus_odometry = C.OdometryPid{
    .rotation_gate = 0.392699081688714,
    .kp = .{ 1.0, 1.0, 2.2, 2.4, 2.4, 2.0 },
    .ki = .{ 0.0, 0.0, 0.05, 0.05, 0.05, 0.0 },
    .kd = .{ 0.1, 0.1, 0.4, 0.2, 0.2, 2.0 },
};

const hydrus_interaction = [6][3]f64{
    .{ 0, 0, 0 },
    .{ 0, 0, 4 },
    .{ 0, -1, 0 },
    .{ -1, 0, 0 },
    .{ 0, 0, 0 },
    .{ 0, 0, 0 },
};

const proteus_interaction = [6][3]f64{
    .{ 0, 0, 0 },
    .{ 0, 0, 1 },
    .{ 0, 0, 0 },
    .{ 0, 0, 0 },
    .{ 0, 0, 0 },
    .{ -1, 0, 0 },
};

pub fn apply(state: *runtime.State, robot: RobotId) void {
    switch (robot) {
        .hydrus => hydrus(state),
        .proteus => proteus(state),
    }
}

fn baseline(state: *runtime.State) void {
    const control = &state.context.control;
    control.camera_forward = .{ 0, 1, 0 };
    control.target_orientation = .{ 0, 0, 0, 1 };
    control.goal_dist_threshold = 1;
    control.thrustor_saturate = 5;
    control.ibvs_center_deadband = 0.05;
    control.desired_2d_object_height = 0.9;
    control.ibvs_interaction_cols = 3;
}

fn writeTam(state: *runtime.State, rows: []const math.Vector6f) void {
    var tam: [C.thruster_count]math.Vector6f = @splat(@splat(0));
    for (rows, 0..) |row, index| tam[index] = row;
    state.context.control.tam = tam;
    state.context.control.tam_len = @intCast(rows.len);
}

fn hydrus(state: *runtime.State) void {
    baseline(state);
    const control = &state.context.control;
    control.rotation_limit = .{ 0, 0, 100 };
    control.odometry = hydrus_odometry;
    control.ibvs_interaction = hydrus_interaction;
    writeTam(state, &hydrus_tam);
    state.context.mission.mission_id = .prequalify_robosub;
}

fn proteus(state: *runtime.State) void {
    baseline(state);
    const control = &state.context.control;
    control.rotation_limit = .{ 0.3, 0, 100 };
    control.odometry = proteus_odometry;
    control.desired_2d_object_height = 0.35;
    control.ibvs_interaction = proteus_interaction;
    writeTam(state, &proteus_tam);
    state.context.mission.mission_id = .mission_control;
}

fn rowIsZero(row: math.Vector6f) bool {
    inline for (0..6) |column| if (row[column] != 0) return false;
    return true;
}

fn assertRobot(
    comptime name: []const u8,
    comptime tam: []const math.Vector6f,
    comptime odometry: C.OdometryPid,
    comptime interaction: [6][3]f64,
    comptime rotation_limit: math.Vector3f,
    comptime camera_forward: math.Vector3f,
) void {
    @setEvalBranchQuota(100_000);
    if (tam.len == 0 or tam.len > 8) @compileError(name ++ ": tam length out of range");
    var last_nonzero: usize = 0;
    for (tam, 0..) |row, index| {
        inline for (0..6) |column| {
            if (!std.math.isFinite(row[column])) @compileError(name ++ ": TAM gain is not finite");
        }
        if (!rowIsZero(row)) last_nonzero = index + 1;
    }
    if (last_nonzero != tam.len) @compileError(name ++ ": TAM length does not match the last nonzero row");

    inline for (.{ odometry.kp, odometry.ki, odometry.kd }) |gains| {
        inline for (0..6) |column| {
            if (!std.math.isFinite(gains[column])) @compileError(name ++ ": odometry gain is not finite");
        }
    }
    if (!std.math.isFinite(odometry.rotation_gate)) @compileError(name ++ ": rotation_gate is not finite");
    for (interaction) |row| {
        for (row) |gain| {
            if (!std.math.isFinite(gain)) @compileError(name ++ ": interaction gain is not finite");
        }
    }
    if (!(math.length3f(camera_forward) > 1e-4)) @compileError(name ++ ": camera_forward has zero length");

    const forces = bc.ThrustDirections.fromTamLinearForces(tam) catch {
        @compileError(name ++ ": TAM forces are not finite");
    };
    const moments = bc.ThrustDirections.fromTamMoments(tam) catch {
        @compileError(name ++ ": TAM moments are not finite");
    };
    if (moments.rank != 3) @compileError(name ++ ": TAM does not torque about roll, pitch, and yaw");
    if (forces.rank == 0) @compileError(name ++ ": TAM produces no body force");

    const axes = [3]math.Vector3f{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } };
    const axis_names = [_][]const u8{ "X", "Y", "Z" };
    inline for (axes, axis_names, 0..) |axis, axis_name, i| {
        const direct = forces.alongThrust(axis);
        if (@abs(direct[i]) > 1e-3) continue;
        var recovered = false;
        for (forces.basis[0..forces.rank]) |thrust| {
            const covered = bc.coverForce(forces, moments, axis + thrust, rotation_limit, camera_forward);
            if (@abs(covered.force[i]) > 1e-3) recovered = true;
        }
        if (!recovered) @compileError(name ++ ": body " ++ axis_name ++ " force is not in the TAM and coverForce cannot recover it");
    }
}

comptime {
    if (proteus_tam.len != 6) @compileError("Proteus requires six TAM rows");
    assertRobot("hydrus", &hydrus_tam, hydrus_odometry, hydrus_interaction, .{ 0, 0, 100 }, .{ 0, 1, 0 });
    assertRobot("proteus", &proteus_tam, proteus_odometry, proteus_interaction, .{ 0.3, 0, 100 }, .{ 0, 1, 0 });
}

const object_clearance: f64 = 2;

/// World +Y. The live approach uses this when the vehicle position is unavailable.
const approach_direction: math.Vector2f = .{ 0, 1 };

const circle_corners: [4]math.Vector2f = .{
    .{ 0.5, 0.5 },
    .{ 0.5, -0.5 },
    .{ -0.5, -0.5 },
    .{ -0.5, 0.5 },
};

fn track(state: *runtime.State, position: bool, orientation: bool) void {
    state.context.control.available_pose_axes = .{
        position,    position,    position,
        orientation, orientation, orientation,
    };
}

fn resetQueue(state: *runtime.State) void {
    const mission = &state.context.mission;
    mission.goals_len = 0;
    @memset(&mission.goals, std.mem.zeroes(C.Goal));
}

fn pushGoal(state: *runtime.State, position: math.Vector3f, look_at: math.Vector3f) !void {
    const mission = &state.context.mission;
    if (mission.goals_len >= mission.goals.len) return error.OutOfMemory;
    mission.goals[mission.goals_len] = .{ .position = position, .look_at = look_at };
    mission.goals_len += 1;
}

fn popGoal(state: *runtime.State) void {
    const mission = &state.context.mission;
    if (mission.goals_len == 0) return;
    const len: usize = mission.goals_len;
    std.mem.copyForwards(C.Goal, mission.goals[0 .. len - 1], mission.goals[1..len]);
    mission.goals[len - 1] = std.mem.zeroes(C.Goal);
    mission.goals_len -= 1;
}

/// Half the oriented box, measured along a horizontal unit direction.
fn horizontalHalfExtent(object: *const Auv.Object, direction: math.Vector2f) f64 {
    const rot = math.normalize4f(object.bbox.pose.quat);
    const world_dir: math.Vector3f = .{ direction[0], direction[1], 0 };
    const size = object.bbox.size;
    const axes = [3]math.Vector3f{
        math.quaternionRotate(rot, .{ 1, 0, 0 }),
        math.quaternionRotate(rot, .{ 0, 1, 0 }),
        math.quaternionRotate(rot, .{ 0, 0, 1 }),
    };
    var extent: f64 = 0;
    inline for (axes, 0..) |axis, i| extent += @abs(math.dot3f(world_dir, axis)) * size[i];
    return 0.5 * extent;
}

/// `sign` is -1 on the approach side and +1 on the far side.
fn standoffAlong(object: *const Auv.Object, direction: math.Vector2f, sign: f64) math.Vector3f {
    const reach = horizontalHalfExtent(object, direction) + object_clearance;
    const offset = direction * @as(math.Vector2f, @splat(sign * reach));
    const center = object.bbox.pose.pos;
    return .{ center[0] + offset[0], center[1] + offset[1], center[2] };
}

fn circleCorner(object: *const Auv.Object, index: usize, depth: f64) math.Vector3f {
    const local_2d = circle_corners[index] * math.xy(object.bbox.size);
    const rotated = math.xy(math.quaternionRotate(math.normalize4f(object.bbox.pose.quat), .{ local_2d[0], local_2d[1], 0 }));
    const outward = if (math.length2f(rotated) <= 1e-4) math.Vector2f{ 1, 0 } else math.normalize2f(rotated);
    const pos = math.xy(object.bbox.pose.pos) + rotated + outward * @as(math.Vector2f, @splat(object_clearance));
    return .{ pos[0], pos[1], depth };
}

fn reached(state: *const runtime.State, target: math.Vector3f) bool {
    const ok = state.frame.position_ok;
    if (!ok.x or !ok.y or !ok.z) return false;
    return math.length3f(target - state.frame.camera_pose.pos) <= state.context.control.goal_dist_threshold;
}

fn lookAt(state: *runtime.State, target: math.Vector3f) void {
    const offset = target - state.frame.camera_pose.pos;
    if (math.length3f(offset) <= 1e-6) return;
    state.context.control.target_orientation = bc.lookWithinLimits(
        state.context.control.camera_forward,
        math.normalize3f(offset),
        bc.identity,
        state.context.control.rotation_limit,
    ) catch return;
}

/// Drive the queued goals in order. Returns when the queue is empty.
fn hold(state: *runtime.State) !void {
    track(state, true, true);
    state.context.control.translation = null;
    while (state.context.mission.goals_len != 0) {
        const goal = state.context.mission.goals[0];
        state.context.control.target_position = goal.position;
        lookAt(state, goal.look_at);
        try runtime.tick(state);
        if (reached(state, goal.position)) popGoal(state);
    }
}

/// Search the objects already stored on the perception context. Returns the first of `cls`.
pub fn find(state: *runtime.State, cls: u8) !*const Auv.Object {
    track(state, true, true);
    state.context.control.translation = null;
    var seen: usize = 0;
    while (true) {
        const perception = &state.context.perception;
        const len: usize = perception.seen_objects_len;
        for (perception.persistent_objects_array[seen..len]) |*object| {
            if (object.cls == cls) return object;
            seen += 1;
        }
        try runtime.tick(state);
    }
}

pub fn point(state: *runtime.State, position: math.Vector3f, look_direction: math.Vector3f) !void {
    resetQueue(state);
    try pushGoal(state, position, position + look_direction);
    try hold(state);
}

pub fn moveTo(state: *runtime.State, object: *const Auv.Object) !void {
    resetQueue(state);
    const far = standoffAlong(object, approach_direction, 1);
    try pushGoal(state, standoffAlong(object, approach_direction, -1), far);
    try hold(state);
}

pub fn pass(state: *runtime.State, object: *const Auv.Object) !void {
    resetQueue(state);
    const far = standoffAlong(object, approach_direction, 1);
    try pushGoal(state, standoffAlong(object, approach_direction, -1), far);
    try pushGoal(state, far, far);
    try hold(state);
}

pub fn circle(state: *runtime.State, object: *const Auv.Object) !void {
    resetQueue(state);
    const look_at = object.bbox.pose.pos;
    const depth = look_at[2];
    for (0..circle_corners.len) |index| {
        try pushGoal(state, circleCorner(object, index, depth), look_at);
    }
    try hold(state);
}

pub fn teleopMission(state: *runtime.State) !void {
    while (true) {
        track(state, false, true);
        try runtime.tick(state);
    }
}

pub fn thrusterControl(state: *runtime.State) !void {
    state.context.mission.setStep("direct_thruster_control");
    while (true) try runtime.tick(state);
}

pub fn missionControl(state: *runtime.State) !void {
    while (true) {
        state.context.mission.setStep("waiting_for_mission_command");
        try runtime.tick(state);
        if (!state.context.mission.request.pending) continue;
        const command = state.context.mission.request;
        state.context.mission.request.pending = false;
        switch (command.kind) {
            .point => {
                state.context.mission.setStep("move_to_point");
                try point(state, command.position, command.look_direction);
            },
            .object => {
                state.context.mission.setStep("find_object");
                const object = try find(state, command.object_class);
                switch (command.maneuver) {
                    .move => {
                        state.context.mission.setStep("move_to_object");
                        try moveTo(state, object);
                    },
                    .pass => {
                        state.context.mission.setStep("pass_object");
                        try pass(state, object);
                    },
                    .circle => {
                        state.context.mission.setStep("circle_object");
                        try circle(state, object);
                    },
                }
            },
        }
    }
}

pub fn cocoMission(state: *runtime.State) !void {
    state.context.mission.setStep("find_person");
    const person = try find(state, @intCast(Auv.c.AUV_COCO_PERSON));
    state.context.mission.setStep("pass_person");
    try pass(state, person);

    state.context.mission.setStep("find_bottle");
    const bottle = try find(state, @intCast(Auv.c.AUV_COCO_BOTTLE));
    state.context.mission.setStep("circle_bottle");
    try circle(state, bottle);
}

pub fn robosubMission(state: *runtime.State) !void {
    state.context.mission.setStep("find_gate");
    std.log.info("{s}", .{state.context.mission.step()});
    const opening = try find(state, @intCast(Auv.c.AUV_ROBOSUB_GATE_OPENING));
    state.context.mission.setStep("pass_gate");
    std.log.info("{s}", .{state.context.mission.step()});
    try pass(state, opening);

    state.context.mission.setStep("find_marker");
    std.log.info("{s}", .{state.context.mission.step()});
    const marker = try find(state, @intCast(Auv.c.AUV_ROBOSUB_MARKER));
    state.context.mission.setStep("circle_marker");
    std.log.info("{s}", .{state.context.mission.step()});
    try circle(state, marker);

    state.context.mission.setStep("pass_gate");
    std.log.info("{s}", .{state.context.mission.step()});
    try pass(state, opening);
    std.log.info("robosub complete", .{});
}

fn objectAt(cls: u8, id: u32) Auv.Object {
    return .{
        .bbox = .{
            .pose = .{
                .pos = .{ 0, 0, 0 },
                .quat = .{ 0, 0, 0, 1 },
            },
            .size = .{ 1, 1, 1 },
        },
        .id = id,
        .cls = cls,
    };
}

test "find returns an object already in the perception array" {
    var state = runtime.init(std.testing.io);
    state.context.perception.seen_objects_len = 2;
    state.context.perception.persistent_objects_array[0] = objectAt(1, 4);
    state.context.perception.persistent_objects_array[1] = objectAt(3, 9);

    const found = try find(&state, 3);
    try std.testing.expectEqual(@as(u8, 3), found.cls);
    try std.testing.expectEqual(@as(u32, 9), found.id);
    try std.testing.expectEqual(&state.context.perception.persistent_objects_array[1], found);
}

test "goal queue keeps remaining goals in front and zeroes the rest" {
    var state = runtime.init(std.testing.io);
    try pushGoal(&state, .{ 1, 0, 0 }, .{ 0, 0, 0 });
    try pushGoal(&state, .{ 2, 0, 0 }, .{ 0, 0, 0 });
    try pushGoal(&state, .{ 3, 0, 0 }, .{ 0, 0, 0 });
    popGoal(&state);

    const mission = &state.context.mission;
    try std.testing.expectEqual(@as(u8, 2), mission.goals_len);
    try std.testing.expectEqual(@as(f64, 2), mission.goals[0].position[0]);
    try std.testing.expectEqual(@as(f64, 3), mission.goals[1].position[0]);
    try std.testing.expectEqual(std.mem.zeroes(C.Goal), mission.goals[2]);

    resetQueue(&state);
    try std.testing.expectEqual(@as(u8, 0), mission.goals_len);
    try std.testing.expectEqual(std.mem.zeroes(C.Goal), mission.goals[0]);
}

test "setStep truncates and zero-fills the published text" {
    var state = runtime.init(std.testing.io);
    const mission = &state.context.mission;
    mission.setStep("waiting_for_mission_command");
    mission.setStep("pass");
    try std.testing.expectEqualStrings("pass", mission.step());
    try std.testing.expectEqual(@as(u8, 0), mission.step_text[4]);
    const long: [C.step_text_len + 10]u8 = @splat('x');
    mission.setStep(&long);
    try std.testing.expectEqual(@as(usize, C.step_text_len), mission.step().len);
}
