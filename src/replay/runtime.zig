const std = @import("std");
const replay_context = @import("Context.zig");
const drivers = @import("io.zig");
const WaitQueue = @import("WaitQueue.zig");
const sensors = drivers.sensors;
const perception = @import("../autonomy/perception/perception.zig");
const planning = @import("../autonomy/planning/planning.zig");
const controller = @import("../autonomy/controller/controller.zig");
const mission = @import("../autonomy/mission/missionv1.zig");

pub const State = replay_context.State;
pub const Configuration = replay_context.Configuration;

pub fn init(state: *State) !void {
    Configuration.robot.initAutonomy(&state.control, &state.perception, &state.planning, &state.mission, &state.mission_exec);
    state.mission.mission_id = Configuration.mission_id;
    try mission.startMission(&state.mission, &state.mission_exec, Configuration.missions);
    try sensors.init(&state.sensor);
    try WaitQueue.init(state);
}

pub fn deinit(state: *State) void {
    WaitQueue.deinit(state);
    sensors.deinit(&state.sensor);
}

pub fn ComputeTick(state: *State) !void {
    try perception.Perception(&state.perception, &state.sensor, .replay);
    try mission.RunMission(&state.mission, &state.mission_exec, &state.perception, &state.control);
    try planning.LocalPlanning(&state.planning, &state.perception);
    try controller.control(&state.control, &state.perception, state.mission.mission_id == .thruster_control);
}

pub fn run(state: *State, io: std.Io) !void {
    _ = io;
    if (state.mission_exec.status == .running) {
        try WaitQueue.wait(state);
        try ComputeTick(state);
        try WaitQueue.flush(state);
    }
}
