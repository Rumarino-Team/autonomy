const std = @import("std");
const context = @import("../Context.zig");
const build = @import("build_options");
const drivers = if (build.simulator)
    @import("../drivers/SimulatedDrivers.zig")
else
    @import("../drivers/LinuxDrivers.zig");
const sensors = drivers.sensors;
const perception = @import("../autonomy/perception/perception.zig");
const planning = @import("../autonomy/planning/planning.zig");
const controller = @import("../autonomy/controller/controller.zig");
const mission = @import("../autonomy/mission/missionv1.zig");
const micro = drivers.micro;
const networking = drivers.networking;
const visualizer = @import("../visualizer/visualizer.zig");
const sim_world = @import("../simulator/SimulationWorld.zig");

pub const State = context.State;
pub const Configuration = context.Configuration;
pub const PlatformType = context.PlatformType;

pub const SimulationWorldTick = sim_world.SimulationWorldTick;
pub const ReceiveSensor = sensors.ReceiveSensor;
pub const Perception = perception.Perception;
pub const LocalPlanning = planning.LocalPlanning;
pub const control = controller.control;
pub const controlUpdate = controller.controlUpdate;
pub const Visualize = visualizer.Visualize;
pub const RunMission = mission.RunMission;
pub const MicroController = micro.MicroController;
pub const Networking = networking.Networking;

pub const AsyncWaitQueue = @import("AsyncWaitQueue.zig");

pub fn init(state: *State, allocator: std.mem.Allocator, io: std.Io) !void {
    try sim_world.SimulationWorldInit(state, allocator, io);
    try mission.startMission(state, &mission.robosub);
    try sensors.init(state);
    errdefer sensors.deinit(state);
    try networking.init(state, io);
    errdefer networking.deinit(state);
    state.micro = .{};
    try micro.init(state, io);
    errdefer micro.deinit(state);
    try visualizer.init(state, allocator);
    errdefer visualizer.deinit(state);
    try AsyncWaitQueue.init(state);
}

pub fn deinit(state: *State) void {
    AsyncWaitQueue.deinit(state);
    visualizer.deinit(state);
    micro.deinit(state);
    networking.deinit(state);
    sensors.deinit(state);
    sim_world.SimulationWorldDeinit(state);
}

pub fn ComputeTick(state: *State) !void {
    try Perception(state);
    try RunMission(state);
    try LocalPlanning(state);
    try control(state);
    try MicroController(state);
    try Networking(state);
    try Visualize(state);
}
// TODO: There's something about this that I dont fully like. This is use for fuzzing but
// ideally runtime should be fuzzing agnostic.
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
    if(state.mission_exec.status == .running) {
        try checkMissionDeadline(state, io);
        try AsyncWaitQueue.wait(state);
        try ComputeTick(state);
        try AsyncWaitQueue.flush(state);
    }
}
