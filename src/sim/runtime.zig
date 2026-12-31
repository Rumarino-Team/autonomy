const std = @import("std");
const sim_context = @import("Context.zig");
const drivers = @import("io.zig");
const sensors = drivers.sensors;
const perception = @import("../autonomy/perception/perception.zig");
const planning = @import("../autonomy/planning/planning.zig");
const controller = @import("../autonomy/controller/controller.zig");
const mission = @import("../autonomy/mission/missionv1.zig");
const visualizer = @import("../visualizer/visualizer.zig");
const sim_world = @import("SimulationWorld.zig");

pub const State = sim_context.State;
pub const Configuration = sim_context.Configuration;

pub fn init(state: *State, compiled: *const sim_world.SimulationWorldCompiled, allocator: std.mem.Allocator, io: std.Io) !void {
    Configuration.robot.initAutonomy(&state.control, &state.perception, &state.planning, &state.mission, &state.mission_exec);
    state.mission.mission_id = Configuration.mission_id;
    try sim_world.SimulationRuntimeInit(&state.simulator, compiled, allocator, io);
    errdefer sim_world.SimulationRuntimeDeinit(&state.simulator);
    try mission.startMission(&state.mission, &state.mission_exec, Configuration.missions);
    try sensors.init(&state.sensor, &state.simulator);
    errdefer sensors.deinit(&state.sensor, state.simulator.allocator);
    // try visualizer.init(&state.visualizer, &state.simulator, allocator);
}

pub fn deinit(state: *State) void {
    // visualizer.deinit(&state.visualizer);
    sensors.deinit(&state.sensor, state.simulator.allocator);
    sim_world.SimulationRuntimeDeinit(&state.simulator);
}

pub fn ComputeTick(state: *State) !void {
    try perception.Perception(&state.perception, &state.sensor, .simulation);
    try mission.RunMission(&state.mission, &state.mission_exec, &state.perception, &state.control);
    try planning.LocalPlanning(&state.planning, &state.perception);
    try controller.control(&state.control, &state.perception, state.mission.mission_id == .thruster_control);
    // try visualizer.Visualize(&state.visualizer, &state.simulator, &state.control, &state.perception, &state.mission);
    //TODO: THe visualizer should be out of the runtime. Because visualizer must have the possibility to handle multiple  states at the same time.
}

pub fn checkMissionDeadline(state: *State, io: std.Io) !void {
    const deadline_ns = state.mission.deadline_ns;
    if (deadline_ns == 0) return;
    const now = std.Io.Clock.awake.now(io).toNanoseconds();
    if (now >= deadline_ns) {
        state.mission_exec.status = .expired;
        return error.MissionExpired;
    }
}

pub fn run(state: *State, io: std.Io) !void {
    if (state.mission_exec.status == .running) {
        try checkMissionDeadline(state, io);
        try sim_world.SimulationRuntimeTick(&state.simulator, state.control.thrusters[0..]);
        try sensors.ReceiveSensor(&state.sensor, &state.simulator);
        try ComputeTick(state);
    }
}
