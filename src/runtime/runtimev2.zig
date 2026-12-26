const std = @import("std");
const context =  @import("../Context.zig");
const sensors =  @import("drivers/sensors/sensors.zig");
const perception =  @import("autonomy/perception/perception.zig");
const planning = @import("autonomy/planning/planning.zig");
const controller =  @import("autonomy/controller/controller.zig");
const mission = @import("autonomy/mission/missionv1.zig");
const micro =  @import("drivers/microcontroller/micro.zig");
const networking =  @import("networking/networking.zig");
const visualizer =  @import("visualizer/visualizer.zig");
const simulator_enabled = @import("build_options").simulator;
const sim_world = if (simulator_enabled) @import("../simulator/SimulationWorld.zig") else struct {};


pub const RuntimeInput = @import("../Context.zig").Input;
pub const RuntimeOutput =  @import("../Context.zig").Output;




pub const State =  context.State;
pub const Configuration =  context.Configuration;
pub const PlatformType =  context.PlatformType;


pub const SimulationWorldTick = if (simulator_enabled) sim_world.SimulationWorldTick else {};
pub const ReceiveSensor = sensors.ReceiveSensor;
pub const Perception = perception.Perception;
pub const LocalPlanning = planning.LocalPlanning;
pub const control = controller.control;
pub const controlUpdate = controller.controlUpdate;
pub const Visualize = visualizer.Visualize;
pub const RunMission =  mission.RunMission;

pub const AsyncWaitQueue =  @import("AsyncWaitQueue.zig");


// Waiting Io backend 

pub fn init(state: *State, io: std.Io) !void{
    // context.initState(state); // TODO: Change this.  This is to general we have to decompose it
    state.mission_exec = .{};
    try mission.startMission(state, &mission.robosub);
    try sensors.init(state,io);
    errdefer sensors.deinit(state);
    try networking.init(state);
    errdefer networking.deinit(state);
    try micro.init(state);
    errdefer micro.deinit(state);
}

pub fn deinit(state: *State) void{
    micro.deinit(state);
    networking.deinit(state);
    sensors.deinit(state);
    if (comptime simulator_enabled) sim_world.SimulationWorldDeinit(state);
}

// pub fn waitForTick(state: *State) !void {
//     if (comptime simulator_enabled) try SimulationWorldTick(state);
//     try ReceiveSensor(state);
// }

pub fn tick(state: *State) !void{
    sensors.consumeImu(state);
    try Perception(state);
    try RunMission(state);
    try LocalPlanning(state);
    try control(state);
}
pub fn run(state: *State) !void {
    while (state.mission_exec.status == .running) {
        try AsyncWaitQueue.wait(state);
        try tick(state);
        try AsyncWaitQueue.flush(state);
    }
}








