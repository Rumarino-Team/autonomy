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

pub fn tick_core2(state: *State) void {
    _ = state;

    //  The idea of this is to have another routine for
    // Another core. Implementing a ThreadPool that is a assigned to the number
    //  of Physical Workers Cores in the CPU

    //  We can coordinate and syncronize work between ticks.
    //  Ideally we should have have a double buffer swap buffer approach for data syncronization


    // Also We should try to not put importants things in  here.
    //  I'm expecting to run in parallel otehr computer Vision things only


    // Before putting things in another threads you have to submit a
    //  diagram that explains  sequence diagram and Scheduling diagram of the algorithms
    //  it has to be documented that the algorithm is actually parallel
    //  and bring performance improvements into the system.
}