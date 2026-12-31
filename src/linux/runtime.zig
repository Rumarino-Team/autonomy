const std = @import("std");
const linux_context = @import("Context.zig");
const drivers = @import("io.zig");
const sensors = drivers.sensors;
const perception = @import("../autonomy/perception/perception.zig");
const planning = @import("../autonomy/planning/planning.zig");
const controller = @import("../autonomy/controller/controller.zig");
const mission = @import("../autonomy/mission/missionv1.zig");
const events = @import("../autonomy/events.zig");
const micro = drivers.micro;
const networking = drivers.networking;
pub const State = linux_context.State;
pub const Configuration = linux_context.Configuration;
pub const WaitQueue = @import("WaitQueue.zig");

pub fn init(state: *State, io: std.Io) !void {
    Configuration.robot.initAutonomy(&state.control, &state.perception, &state.planning, &state.mission, &state.mission_exec);
    state.mission.mission_id = Configuration.mission_id;
    try mission.startMission(&state.mission, &state.mission_exec, Configuration.missions);
    try sensors.init(&state.sensor);
    errdefer sensors.deinit(&state.sensor);
    try networking.init(&state.networking, io);
    errdefer networking.deinit(&state.networking);
    state.micro = .{};
    try micro.init(&state.micro, io);
    errdefer micro.deinit(&state.micro);
    try WaitQueue.init(state);
}

pub fn deinit(state: *State) void {
    WaitQueue.deinit(state);
    micro.deinit(&state.micro);
    networking.deinit(&state.networking);
    sensors.deinit(&state.sensor);
}

pub fn ComputeTick(state: *State) !void {
    try perception.Perception(&state.perception, &state.sensor, .linux);
    try mission.RunMission(&state.mission, &state.mission_exec, &state.perception, &state.control);
    try planning.LocalPlanning(&state.planning, &state.perception);
    try controller.control(&state.control, &state.perception, state.mission.mission_id == .thruster_control);
    try micro.MicroController(&state.micro);
    try networking.Networking(&state.networking, &state.control);
}

pub fn checkMissionDeadline(state: *State, io: std.Io) !void {
    const deadline_ns = state.mission.deadline_ns;// TODO: This Function shoudl be change for a global event system that checks timing
    if (deadline_ns == 0) return;
    const now = std.Io.Clock.awake.now(io).toNanoseconds();
    if (now >= deadline_ns) {
        state.mission_exec.status = .expired;
        return error.MissionExpired;
    }
}

pub fn run(state: *State, io: std.Io) !void {
    if (state.mission_exec.status == .running) {
        try checkMissionDeadline(state, io);// TODO: This should go!!!
        state.events.frame += 1;
        events.append(&state.events ,std.Io.Clock.now(io), .frame_begin, .none);
        try WaitQueue.wait(state);
        events.append(&state.events, std.Io.Clock.now(io), .tick_begin, .none);
        try ComputeTick(state);
        events.append(&state.events, std.Io.Clock.now(io), .tick_end, .none);
        try WaitQueue.flush(state);
        events.append(&state.events, std.Io.Clock.now(io), .frame_end, .none);


        events.reset(&state.events);

    }
}
