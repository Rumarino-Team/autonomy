const std = @import("std");
const math = @import("math.zig");
const bc = @import("BodyControl.zig");
const Auv = @import("Auv.zig");
const runtime = @import("runtime.zig");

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
    state.context.mission.queue = .initBuffer(&state.context.mission.goal_queue_buf);
}

fn pushGoal(state: *runtime.State, position: math.Vector3f, look_at: math.Vector3f) !void {
    try state.context.mission.queue.pushBackBounded(.{
        .position = position,
        .look_at = look_at,
    });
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
    while (state.context.mission.queue.len != 0) {
        const goal = state.context.mission.queue.front().?;
        state.context.control.target_position = goal.position;
        lookAt(state, goal.look_at);
        try runtime.tick(state);
        if (reached(state, goal.position)) _ = state.context.mission.queue.popFront();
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
    state.context.mission.step = "direct_thruster_control";
    while (true) try runtime.tick(state);
}

pub fn missionControl(state: *runtime.State) !void {
    while (true) {
        state.context.mission.step = "waiting_for_mission_command";
        try runtime.tick(state);
        if (!state.context.mission.request.pending) continue;
        const command = state.context.mission.request;
        state.context.mission.request.pending = false;
        switch (command.kind) {
            .point => {
                state.context.mission.step = "move_to_point";
                try point(state, command.position, command.look_direction);
            },
            .object => {
                state.context.mission.step = "find_object";
                const object = try find(state, command.object_class);
                switch (command.maneuver) {
                    .move => {
                        state.context.mission.step = "move_to_object";
                        try moveTo(state, object);
                    },
                    .pass => {
                        state.context.mission.step = "pass_object";
                        try pass(state, object);
                    },
                    .circle => {
                        state.context.mission.step = "circle_object";
                        try circle(state, object);
                    },
                }
            },
        }
    }
}

pub fn cocoMission(state: *runtime.State) !void {
    state.context.mission.step = "find_person";
    const person = try find(state, @intCast(Auv.c.AUV_COCO_PERSON));
    state.context.mission.step = "pass_person";
    try pass(state, person);

    state.context.mission.step = "find_bottle";
    const bottle = try find(state, @intCast(Auv.c.AUV_COCO_BOTTLE));
    state.context.mission.step = "circle_bottle";
    try circle(state, bottle);
}

pub fn robosubMission(state: *runtime.State) !void {
    state.context.mission.step = "find_gate";
    std.log.info("{s}", .{state.context.mission.step});
    const opening = try find(state, @intCast(Auv.c.AUV_ROBOSUB_GATE_OPENING));
    state.context.mission.step = "pass_gate";
    std.log.info("{s}", .{state.context.mission.step});
    try pass(state, opening);

    state.context.mission.step = "find_marker";
    std.log.info("{s}", .{state.context.mission.step});
    const marker = try find(state, @intCast(Auv.c.AUV_ROBOSUB_MARKER));
    state.context.mission.step = "circle_marker";
    std.log.info("{s}", .{state.context.mission.step});
    try circle(state, marker);

    state.context.mission.step = "pass_gate";
    std.log.info("{s}", .{state.context.mission.step});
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
