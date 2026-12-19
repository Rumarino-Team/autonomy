const std = @import("std");
const context = @import("Context.zig");
const sim_world = @import("simulator/SimulationWorld.zig");
const sensors = @import("sensors/sensors.zig");
const perception = @import("perception/perception.zig");
const planning = @import("planning/planning.zig");
const controller = @import("controller/controller.zig");
const micro = @import("microcontroller/micro.zig");
const networking = @import("networking/networking.zig");
const visualizer = @import("visualizer/visualizer.zig");

pub const State = context.State;
pub const Configuration = context.Configuration;
pub const PlatformType = context.PlatformType;

pub const SimulationWorldTick = sim_world.SimulationWorldTick;
pub const ReceiveSensor = sensors.ReceiveSensor;
pub const Perception = perception.Perception;
pub const LocalPlanning = planning.LocalPlanning;
pub const control = controller.control;
pub const controlUpdate = controller.controlUpdate;
pub const MicroController = micro.MicroController;
pub const Networking = networking.Networking;
pub const Visualize = visualizer.Visualize;

pub fn init(state: *State, allocator: std.mem.Allocator, io: std.Io) !void {
    context.initState(state);
    if (Configuration.platform == .Simulation) try sim_world.SimulationWorldInit(state, allocator, io);
    try sensors.init(state);
    try networking.init(state, io);
    try micro.init(state, io);
    try visualizer.init(state, allocator);
}

pub fn deinit(state: *State) void {
    visualizer.deinit(state);
    micro.deinit(state);
    networking.deinit(state);
    sensors.deinit(state);
    if (Configuration.platform == .Simulation) sim_world.SimulationWorldDeinit(state);
}

pub fn checkMissionDeadline(state: *State, io: std.Io) !void {
    const deadline_ns = state.mission.deadline_ns;
    if (deadline_ns == 0) return;
    const now = std.Io.Clock.awake.now(io).toNanoseconds();
    if (now >= deadline_ns) return error.DeadlineExceeded;
}

pub fn tick(state: *State) !void {
    try SimulationWorldTick(state);
    try ReceiveSensor(state);
    try Perception(state);
    try LocalPlanning(state);
    try control(state);
    try MicroController(state); // TODO: Send data through UART to Motors
    try Networking(state); // TODO: Networking Interactions  Send and receive data.
    try Visualize(state); // Optional Render GUI (state);
}