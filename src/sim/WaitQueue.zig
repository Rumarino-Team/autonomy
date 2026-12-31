//! Sim WaitQueue: `wait` ticks MuJoCo and samples sensors.
const sim_context = @import("Context.zig");
const drivers = @import("io.zig");
const sensors = drivers.sensors;
const sim_world = @import("SimulationWorld.zig");
const State = sim_context.State;

pub fn init(_: *State) !void {}

pub fn deinit(_: *State) void {}

pub fn wait(state: *State) !void {
    try sim_world.SimulationWorldTick(&state.simulator, state.control.thrusters[0..]);
    try sensors.ReceiveSensor(&state.sensor, &state.simulator);
    sensors.consumeImu(&state.sensor);
}

pub fn flush(_: *State) !void {}
