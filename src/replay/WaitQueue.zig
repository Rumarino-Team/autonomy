//! Replay WaitQueue: `wait` reads the next recorded sample. Playback is not implemented yet.
const replay_context = @import("Context.zig");
const drivers = @import("io.zig");
const sensors = drivers.sensors;
const State = replay_context.State;

pub fn init(_: *State) !void {}

pub fn deinit(_: *State) void {}

pub fn wait(state: *State) !void {
    try sensors.ReceiveSensor(&state.sensor, &state.recording);
    sensors.consumeImu(&state.sensor);
}

pub fn flush(_: *State) !void {}
