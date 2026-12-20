const std = @import("std");
const math = @import("../math.zig");
const runtime = @import("../runtime.zig");
const C = @import("../Context.zig");
const State = C.State;

/// Object class ids match [include/object_classes.h](include/object_classes.h).
const coco_person: u8 = 0;
const coco_bottle: u8 = 39;
const robosub_marker: u8 = 1;
const robosub_gate_opening: u8 = 2;

const object_clearance: f64 = 2;

/// World +Y. The live approach uses this when the vehicle position is unavailable.
const approach_direction: math.Vector2f = .{ 0, 1 };

const circle_corners: [4]math.Vector2f = .{
    .{ 0.5, 0.5 },
    .{ 0.5, -0.5 },
    .{ -0.5, -0.5 },
    .{ -0.5, 0.5 },
};

fn track(state: *State, position: bool, orientation: bool) void {
    state.control.available_vioslam_degress = .{
        position,    position,    position,
        orientation, orientation, orientation,
    };
}

fn resetQueue(state: *State) void {
    const mission = &state.mission;
    mission.goals_len = 0;
    @memset(&mission.goals, std.mem.zeroes(C.Goal));
}

/// Queues `position` and the orientation that points the camera from there at `look_point`.
fn pushGoal(state: *State, position: math.Vector3f, look_point: math.Vector3f) !void {
    const mission = &state.mission;
    if (mission.goals_len >= mission.goals.len) return error.OutOfMemory;
    mission.goals[mission.goals_len] = .{
        .position = position,
        .look_at = lookAt(state, position, look_point),
        .Ibvs_vector = state.control.target_ibvs_camera_vector,
    };
    mission.goals_len += 1;
}

fn popGoal(state: *State) void {
    const mission = &state.mission;
    if (mission.goals_len == 0) return;
    const len: usize = mission.goals_len;
    std.mem.copyForwards(C.Goal, mission.goals[0 .. len - 1], mission.goals[1..len]);
    mission.goals[len - 1] = std.mem.zeroes(C.Goal);
    mission.goals_len -= 1;
}

/// Half the oriented box, measured along a horizontal unit direction.
fn horizontalHalfExtent(object: *const C.Object, direction: math.Vector2f) f64 {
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
fn standoffAlong(object: *const C.Object, direction: math.Vector2f, sign: f64) math.Vector3f {
    const reach = horizontalHalfExtent(object, direction) + object_clearance;
    const offset = direction * @as(math.Vector2f, @splat(sign * reach));
    const center = object.bbox.pose.pos;
    return .{ center[0] + offset[0], center[1] + offset[1], center[2] };
}

fn circleCorner(object: *const C.Object, index: usize, depth: f64) math.Vector3f {
    const local_2d = circle_corners[index] * math.xy(object.bbox.size);
    const rotated = math.xy(math.quaternionRotate(math.normalize4f(object.bbox.pose.quat), .{ local_2d[0], local_2d[1], 0 }));
    const outward = if (math.length2f(rotated) <= 1e-4) math.Vector2f{ 1, 0 } else math.normalize2f(rotated);
    const pos = math.xy(object.bbox.pose.pos) + rotated + outward * @as(math.Vector2f, @splat(object_clearance));
    return .{ pos[0], pos[1], depth };
}

/// Orientation that points `camera_forward` from `from` toward `target` within `rotation_limit`.
/// Keeps the current target orientation when the two points coincide.
fn lookAt(state: *const State, from: math.Vector3f, target: math.Vector3f) math.Quaternionf {
    const offset = target - from;
    if (math.length3f(offset) <= 1e-6) return state.control.target_orientation;
    return math.lookWithinLimits(
        state.control.camera_forward,
        math.normalize3f(offset),
        math.identity,
        state.control.rotation_limit,
    ) catch state.control.target_orientation;
}

/// Drive the queued goals in order. Returns when the queue is empty.
fn hold(state: *State) !void {
    track(state, true, true);
    state.control.direct_controlled_translation = null;
    const io = state.simulator.io;
    while (state.mission.goals_len != 0) {
        try runtime.checkMissionDeadline(state, io);
        const goal = state.mission.goals[0];
        state.control.target_position = goal.position;
        state.control.target_orientation = goal.look_at;
        try runtime.waitForTick(state);
        try runtime.tick(state);
        if (@reduce(.And, state.perception.position_ok) and
            math.length3f(goal.position - state.perception.estimated_position) <= state.control.goal_dist_threshold)
            popGoal(state);
    }
}

/// Search the objects already stored on the perception context. Returns the first of `cls`.
pub fn find(state: *State, cls: u8) !*const C.Object {
    track(state, true, true);
    state.control.direct_controlled_translation = null;
    var seen: usize = 0;
    const io = state.simulator.io;
    while (true) {
        try runtime.checkMissionDeadline(state, io);
        const perception = &state.perception;
        const len: usize = perception.seen_objects_len;
        for (perception.persistent_yolo_objects_array[seen..len]) |*object| {
            if (object.cls == cls) return object;
            seen += 1;
        }
        try runtime.waitForTick(state);
        try runtime.tick(state);
    }
}

pub fn point(state: *State, position: math.Vector3f, look_direction: math.Vector3f) !void {
    resetQueue(state);
    try pushGoal(state, position, position + look_direction);
    try hold(state);
}

pub fn moveTo(state: *State, object: *const C.Object) !void {
    resetQueue(state);
    const far = standoffAlong(object, approach_direction, 1);
    try pushGoal(state, standoffAlong(object, approach_direction, -1), far);
    try hold(state);
}

pub fn pass(state: *State, object: *const C.Object) !void {
    resetQueue(state);
    const far = standoffAlong(object, approach_direction, 1);
    try pushGoal(state, standoffAlong(object, approach_direction, -1), far);
    try pushGoal(state, far, far);
    try hold(state);
}

pub fn circle(state: *State, object: *const C.Object) !void {
    resetQueue(state);
    const look_at = object.bbox.pose.pos;
    const depth = look_at[2];
    for (0..circle_corners.len) |index| {
        try pushGoal(state, circleCorner(object, index, depth), look_at);
    }
    try hold(state);
}

pub fn teleopMission(state: *State) !void {
    const io = state.simulator.io;
    while (true) {
        try runtime.checkMissionDeadline(state, io);
        track(state, false, true);
        // There is no computation in here because the idea is to have the 
        // receiveCommands function to get the instructions through an external 
        //  computer.
        try runtime.waitForTick(state);
        try runtime.tick(state);
    }
}

pub fn ThrusterControl(state: *State) !void {
    state.mission.setStep("direct_thruster_control");
    const io = state.simulator.io;
    while (true) {
        try runtime.checkMissionDeadline(state, io);
        try runtime.waitForTick(state);
        try runtime.tick(state);
    }
}

pub fn missionControl(state: *State) !void {
    const io = state.simulator.io;
    while (true) {
        try runtime.checkMissionDeadline(state, io);
        state.mission.setStep("waiting_for_mission_command");
        try runtime.waitForTick(state);
        try runtime.tick(state);
        if (!state.mission.request.pending) continue;
        const command = state.mission.request;
        state.mission.request.pending = false;
        switch (command.kind) {
            .point => {
                state.mission.setStep("move_to_point");
                try point(state, command.position, command.look_direction);
            },
            .object => {
                state.mission.setStep("find_object");
                const object = try find(state, command.object_class);
                switch (command.maneuver) {
                    .move => {
                        state.mission.setStep("move_to_object");
                        try moveTo(state, object);
                    },
                    .pass => {
                        state.mission.setStep("pass_object");
                        try pass(state, object);
                    },
                    .circle => {
                        state.mission.setStep("circle_object");
                        try circle(state, object);
                    },
                }
            },
        }
    }
}
// These are the High Level Coroutines. The idea is to compose them
//  as you like.
pub fn cocoMission(state: *State) !void {
    state.mission.setStep("find_person");
    const person = try find(state, coco_person);
    state.mission.setStep("pass_person");
    try pass(state, person);

    state.mission.setStep("find_bottle");
    const bottle = try find(state, coco_bottle);
    state.mission.setStep("circle_bottle");
    try circle(state, bottle);
}

pub fn trackMission(state: *State) !void{
    state.mission.setStep("find person");
    const person = try find(state,coco_person);
    state.mission.setStep("Move to person");
    try moveTo(state, person);
}

pub fn robosubMission(state: *State) !void {
    state.mission.setStep("find_gate");
    std.log.info("{s}", .{state.mission.step()});
    const opening = try find(state, robosub_gate_opening);
    state.mission.setStep("pass_gate");
    std.log.info("{s}", .{state.mission.step()});
    try pass(state, opening);

    state.mission.setStep("find_marker");
    std.log.info("{s}", .{state.mission.step()});
    const marker = try find(state, robosub_marker);
    state.mission.setStep("circle_marker");
    std.log.info("{s}", .{state.mission.step()});
    try circle(state, marker);

    state.mission.setStep("pass_gate");
    std.log.info("{s}", .{state.mission.step()});
    try pass(state, opening);
    std.log.info("robosub complete", .{});
}
