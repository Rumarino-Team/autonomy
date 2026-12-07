//! Per-run rover mission loop. One yield is one `runtime.Vehicle` frame.
const std = @import("std");
const MissionApi = @import("../MissionApi.zig");
const MissionConfig = @import("../MissionConfig.zig");
const MissionIO = @import("../MissionIO.zig");
const math = @import("../math.zig");
const MobileRobot = @import("MobileRobot.zig");
const runtime = @import("../runtime.zig").Runtime;

var goal_buf: [1]MissionIO.Goal = undefined;
var queue: std.Deque(MissionIO.Goal) = undefined;
var step: []const u8 = "";

pub fn init() void {
    queue = .initBuffer(&goal_buf);
    step = "";
}

pub fn yieldFrame() !void {
    if (MobileRobot.shutdown_requested.load(.monotonic)) return error.MissionStopped;
    runtime.robot.run_id = runtime.telemetry.run_id;
    try runtime.runtimeLoop(&queue, step);
}

pub fn prime() !void {
    try yieldFrame();
}

pub fn run(id: MissionConfig.MissionId) !void {
    switch (id) {
        .mission_control => try missionControl(),
        .teleop, .thruster_control => {
            step = @tagName(id);
            try directDrive();
        },
        .prequalify_coco, .prequalify_robosub => return error.InvalidProfile,
    }
}

fn missionControl() !void {
    while (true) {
        step = "waiting_for_mission_command";
        try yieldFrame();
        if (runtime.robot.directActive()) continue;
        const command = runtime.telemetry.takeMissionCommand() orelse continue;
        MissionApi.dispatch(command, RoverMissionAdapter{}) catch |err| {
            if (err == error.MissionRestart or err == error.MissionStopped) return err;
            runtime.robot.controller.cancelWaypoint();
            runtime.robot.follow.cancel();
            runtime.robot.target = null;
            runtime.robot.waypoint_state = .failed;
            runtime.telemetry.result = .failed;
            MissionIO.setText(&runtime.telemetry.last_error, @errorName(err));
        };
    }
}

fn directDrive() !void {
    while (true) try yieldFrame();
}

fn yieldPoint(position: math.Vector3f, _: math.Vector3f) !void {
    if (position[2] != 0) return error.NonPlanarWaypoint;
    const waypoint: MobileRobot.Waypoint = .{ .x_m = position[0], .y_m = position[1] };
    runtime.robot.follow = .{};
    try runtime.robot.controller.setWaypoint(waypoint);
    runtime.robot.clearManual();
    runtime.robot.target = waypoint;
    runtime.robot.waypoint_state = .tracking;
    runtime.telemetry.result = .none;
    runtime.telemetry.last_error = .{};
    while (true) {
        try yieldFrame();
        if (runtime.robot.directActive()) {
            runtime.robot.waypoint_state = .waiting;
            return;
        }
        switch (runtime.robot.waypoint_state) {
            .tracking => {},
            .reached => {
                runtime.telemetry.result = .completed;
                return;
            },
            .blocked, .failed => {
                runtime.telemetry.result = .failed;
                MissionIO.setText(&runtime.telemetry.last_error, @tagName(runtime.robot.controller.stop_reason));
                return;
            },
            .waiting => return,
        }
    }
}

const RoverMissionAdapter = struct {
    pub fn moveToPoint(_: RoverMissionAdapter, position: math.Vector3f, look_direction: math.Vector3f) !void {
        step = "move_to_point";
        try yieldPoint(position, look_direction);
    }

    pub fn moveAroundObject(_: RoverMissionAdapter, object_class: u8, maneuver: MissionIO.MissionManeuver) !void {
        if (maneuver != .move) return error.UnsupportedRoverManeuver;
        _ = object_class;
        runtime.robot.follow.start(@intCast(std.Io.Clock.awake.now(runtime.io).toNanoseconds()));
        runtime.robot.controller.cancelWaypoint();
        runtime.robot.target = null;
        runtime.robot.waypoint_state = .waiting;
        runtime.telemetry.result = .none;
        runtime.telemetry.last_error = .{};
        step = "follow_object";
        while (runtime.robot.follow.status.active) try yieldFrame();
        switch (runtime.robot.follow.status.state) {
            .failed => {
                runtime.telemetry.result = .failed;
                MissionIO.setText(&runtime.telemetry.last_error, "Object target unavailable");
            },
            .canceled => runtime.telemetry.result = .stopped,
            else => {},
        }
    }
};
