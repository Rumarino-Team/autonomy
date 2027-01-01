//! Replay WaitQueue: `wait` reads the next recorded sample. Playback is not implemented yet.
const replay_context = @import("Context.zig");
const drivers = @import("io.zig");
const sensors = drivers.sensors;
const State = replay_context.State;

pub fn init(_: *State) !void {}

pub fn deinit(_: *State) void {}

pub fn wait(state: *State) !void {
    try sensors.ReceiveSensor(&state.sensor, &state.recording);
    const samples = state.sensor.imu_buffer.measurements();
    state.sensor.imu_ok = samples.len != 0;
    if (state.sensor.imu_ok) state.sensor.imu = samples[samples.len - 1];
}

pub fn flush(_: *State) !void {}
