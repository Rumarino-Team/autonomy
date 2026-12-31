// Explanation behind this new mission API. Before we had a coroutine mission API where 
// We let mission functions own the runtime loop and autonomy was a tick  that run once per frame.


// Previous API was more general  and let us define more complicated Missions where we could branch
// make conditionals put coroutines on top of other coroutines. So we could express more general missions
// and more complex mission.


//  This new API is a runtime stack based. Meaning that missions are on top of a Runtime and task 
//  are saved in a stack.  The reason why I think its better in the long run is that it forces to add complexity
// in the autonomy stack rather than in the mission API.

//  My rationale behind this is that Mission API is userspace  and we should try to limit the amount of complexity we expose
//  in there. Also putting complexity in the mission description hardcodes a lot of decisions and in general if we want to
// scale to more complicated missions it should be based on automatic perceptions and controller not on hardcoded decision 
// in the mission. So the reason I prefer this is because it maintains missions linear and enforces better behaviour in the future.



//  Also we had a lot of different while loops distributed in different coroutines. Inheriently that is not a bad thing
//  The difficultly was that when we wanted to implement fuzzing  it makes it easier to implement fuzzing as a different platform
//  COnfiguration for the simulation and its very compelling to implement the arquitecture idea that the only places where changes 
//  on Platform are run is in runtime.zig But for that we had to make runtime own the loops because if not it was impossible to maintain 
//  that invariant and have fuzzing simulator as a platform and also maintain the single responsibility of platform and runtime. Again 
//  This is not something that is necessary, for features this is a more stylistic justification than anything else but its nice
//  to also explain some of the initial reasons I also wanted to make this change.




const std = @import("std");
const math = @import("../../math.zig");
const Context = @import("../../Context.zig");
const controller = @import("../controller/controller.zig");
const perception_mod = @import("../perception/perception.zig");

pub const Goal = struct {
    position: Context.Vector3,
    look_at: math.Quaternionf,
    Ibvs_vector: controller.Ibvs_vector,
};

pub const MissionId = enum(u8) {
    prequalify_coco,
    prequalify_robosub,
    teleop,
    mission_control,
    thruster_control,
};

pub const MissionKind = enum(u8) {
    point,
    object,
};

pub const MissionManeuver = enum(u8) {
    move,
    pass,
    circle,
};

/// One operator request. No `io` of its own, so the mission schema carries it as a single field.
pub const MissionRequest = struct {
    kind: MissionKind = .point,
    maneuver: MissionManeuver = .move,
    position: Context.Vector3 = @splat(0),
    look_direction: Context.Vector3 = .{ 0, 1, 0 },
    object_class: u8 = 0,
    pending: bool = false,
};

pub const step_text_len = 64;
pub const goal_snapshot_len = 100;

pub const MissionContext = struct {
    mission_id: MissionId = .prequalify_robosub,
    request: MissionRequest = .{},
    /// Zero-filled past `step_len`.
    step_text: [step_text_len]u8 = @splat(0),
    step_len: u8 = 0,
    /// Remaining goals in order. Entries past `goals_len` stay zeroed because the whole array is sent.
    goals: [goal_snapshot_len]Goal = @splat(.{
        .position = @splat(0),
        .look_at = .{ 0, 0, 0, 1 },
        .Ibvs_vector = .{ .cx = 0, .cy = 0, .height = 0 },
    }),
    goals_len: u8 = 0,
    /// Wall-clock cutoff from `std.Io.Clock.awake`; `0` disables cooperative deadline checks.
    deadline_ns: i96 = 0,

    /// Truncates at `step_text_len`.
    pub fn setStep(self: *MissionContext, text: []const u8) void {
        const len = @min(text.len, step_text_len);
        @memcpy(self.step_text[0..len], text[0..len]);
        @memset(self.step_text[len..], 0);
        self.step_len = @intCast(len);
    }

    pub fn step(self: *const MissionContext) []const u8 {
        return self.step_text[0..@min(self.step_len, step_text_len)];
    }
};

pub const Vec = @Vector(3, f64);
pub const Class = enum(u8) { gate = 2, marker = 1, person = 0, bottle = 39 };
pub const Quat = math.Quaternionf;
pub const Object = struct {
    class: Class,
    position: Vec,
    orientation: Quat = math.identity,
};

pub const MissionFrame = struct {
    objects: []const Object = &.{},
};

pub const Status = enum { running, completed, cancelled, expired, failed };

pub const Task = union(enum) {
    find: Class,
    pass,
    pass_reverse,
    circle,
};

pub const robosub = [_]Task{
    .{ .find = .gate },
    .pass,
    .{ .find = .marker },
    .circle,
    .{ .find = .gate },
    .pass_reverse,
};

pub fn startMission(mission_ctx: *MissionContext, exec: *Executor, program: []const Task) !void {
    try exec.start(program);
    mission_ctx.goals_len = 0;
}

pub fn lookAt(control_ctx: *const controller.ControlContext, from: Vec, target: Vec) math.Quaternionf {
    const offset = target - from;
    if (math.length3f(offset) <= 1e-6) return control_ctx.target_orientation;
    return math.lookWithinLimits(
        control_ctx.camera_forward,
        math.normalize3f(offset),
        math.identity,
        control_ctx.rotation_limit,
    ) catch control_ctx.target_orientation;
}

fn applyGoal(mission_ctx: *MissionContext, control_ctx: *controller.ControlContext, goal: Target) void {
    const orientation = lookAt(control_ctx, goal.position, goal.look_at);
    control_ctx.available_vioslam_degress = .{ true, true, true, true, true, true };
    control_ctx.direct_controlled_translation = null;
    control_ctx.target_position = goal.position;
    control_ctx.target_orientation = orientation;
    mission_ctx.goals[0] = .{
        .position = goal.position,
        .look_at = orientation,
        .Ibvs_vector = control_ctx.target_ibvs_camera_vector,
    };
    mission_ctx.goals_len = 1;
}

pub fn RunMission(
    mission_ctx: *MissionContext,
    exec: *Executor,
    perception: *const perception_mod.PerceptionContext,
    control_ctx: *controller.ControlContext,
) !void {
    try exec.update(perception);
    switch (exec.status) {
        .failed => return error.MissionFailed,
        .cancelled => return error.MissionCancelled,
        .expired => return error.MissionExpired,
        .running, .completed => {},
    }
    if (exec.currentGoal()) |goal| {
        applyGoal(mission_ctx, control_ctx, goal);
    } else {
        mission_ctx.goals_len = 0;
        control_ctx.available_vioslam_degress = .{ true, true, true, true, true, true };
        control_ctx.direct_controlled_translation = null;
    }
}

fn finite(v: Vec) bool {
    return std.math.isFinite(v[0]) and std.math.isFinite(v[1]) and std.math.isFinite(v[2]);
}

pub const Target = struct {
    position: Vec,
    look_at: Vec,
    tolerance_m: f64 = 0.20,

    pub fn reached(self: Target, position: Vec) bool {
        const d = self.position - position;
        const d2 = @reduce(.Add, d * d);
        return d2 <= self.tolerance_m * self.tolerance_m;
    }

    fn validate(self: Target) !void {
        if (!finite(self.position) or !finite(self.look_at)) return error.InvalidTarget;
        if (self.tolerance_m < 0 or !std.math.isFinite(self.tolerance_m * self.tolerance_m))
            return error.InvalidTolerance;
    }
};

const clearance = 2.0;
const task_capacity = 8;
const goal_capacity = 8;

pub const Executor = struct {
    tasks: [task_capacity]Task = undefined,
    task_index: usize = 0,
    task_len: usize = 0,
    found: ?Object = null,
    goals: [goal_capacity]Target = undefined,
    goal_index: usize = 0,
    goal_len: usize = 0,
    object_buf: [Context.max_objects]Object = undefined,
    status: Status = .completed,

    pub fn start(e: *Executor, program: []const Task) !void {
        if (program.len == 0 or program.len > e.tasks.len) return error.TasksFull;
        e.* = .{ .status = .running };
        @memcpy(e.tasks[0..program.len], program);
        e.task_len = program.len;
    }

    pub fn currentGoal(e: *const Executor) ?Target {
        if (e.goal_index < e.goal_len) return e.goals[e.goal_index];
        return null;
    }

    pub fn remaining(e: *const Executor) []const Target {
        return e.goals[e.goal_index..e.goal_len];
    }

    fn stop(e: *Executor, status: Status) void {
        e.status = status;
    }

    fn pushGoal(e: *Executor, target: Target) !void {
        try target.validate();
        if (e.goal_len == e.goals.len) return error.GoalsFull;
        e.goals[e.goal_len] = target;
        e.goal_len += 1;
    }

    fn frameFromPerception(e: *Executor, perception: *const perception_mod.PerceptionContext) MissionFrame {
        const seen: usize = perception.seen_objects_len;
        var count: usize = 0;
        for (perception.persistent_yolo_objects_array[0..seen]) |object| {
            const class = std.enums.fromInt(Class, object.cls) orelse continue;
            const quat = object.bbox.pose.quat;
            const quat_len2 = @reduce(.Add, quat * quat);
            e.object_buf[count] = .{
                .class = class,
                .position = object.bbox.pose.pos,
                .orientation = if (quat_len2 > 1e-12) math.normalize4f(quat) else math.identity,
            };
            count += 1;
        }
        return .{ .objects = e.object_buf[0..count] };
    }

    fn findObject(frame: *const MissionFrame, class: Class) ?Object {
        for (frame.objects) |object| {
            if (object.class == class) return object;
        }
        return null;
    }
    // TODO: This should go once we implement a good object avoidance algorithm in the Planning Function
    fn halfAxes(object: Object) struct { x: Vec, y: Vec, z: Vec } {
        return .{
            .x = math.quaternionRotate(object.orientation, .{ 0.5, 0, 0 }),
            .y = math.quaternionRotate(object.orientation, .{ 0, 0.5, 0 }),
            .z = math.quaternionRotate(object.orientation, .{ 0, 0, 0.5 }),
        };
    }

    fn appendPass(e: *Executor, object: Object, sign: f64) !void {
        const half = halfAxes(object);
        const reach = @abs(half.x[1]) + @abs(half.y[1]) + @abs(half.z[1]) + clearance;
        const offset: Vec = .{ 0, sign * reach, 0 };
        const far = object.position + offset;
        try e.pushGoal(.{ .position = object.position - offset, .look_at = far, .tolerance_m = 0.50 });
        try e.pushGoal(.{ .position = far, .look_at = far + offset, .tolerance_m = 0.15 });
    }

    fn appendCircle(e: *Executor, obj: Object) !void {
        const half = halfAxes(obj);
        for ([_]Vec{ half.x + half.y, half.x - half.y, -half.x - half.y, -half.x + half.y }) |axis| {
            const offset: Vec = .{ axis[0], axis[1], 0 };
            const length = @sqrt(@reduce(.Add, offset * offset));
            if (!(length > 1e-6)) return error.DegenerateBox;
            const corner = obj.position + offset * @as(Vec, @splat(1 + clearance / length));
            try e.pushGoal(.{ .position = corner, .look_at = obj.position });
        }
    }

    fn runTask(e: *Executor, frame: *const MissionFrame) !void {
        if (e.task_index >= e.task_len) return;
        switch (e.tasks[e.task_index]) {
            .find => |class| {
                const object = findObject(frame, class) orelse return;
                e.found = object;
                e.task_index += 1;
            },
            .pass => {
                const object = e.found orelse return error.MissingObject;
                try e.appendPass(object, 1);
                e.task_index += 1;
            },
            .pass_reverse => {
                const object = e.found orelse return error.MissingObject;
                try e.appendPass(object, -1);
                e.task_index += 1;
            },
            .circle => {
                const object = e.found orelse return error.MissingObject;
                try e.appendCircle(object);
                e.task_index += 1;
            },
        }
    }

    pub fn update(e: *Executor, perception: *const perception_mod.PerceptionContext) !void {
        if (e.status != .running) return;
        errdefer e.stop(.failed);

        const frame = e.frameFromPerception(perception);

        if (e.goal_index < e.goal_len) {
            if (e.goals[e.goal_index].reached(perception.estimated_position)) e.goal_index += 1;
            if (e.goal_index < e.goal_len) return;
        }

        try e.runTask(&frame);
        if (e.task_index == e.task_len and e.goal_index == e.goal_len) e.stop(.completed);
    }
};
