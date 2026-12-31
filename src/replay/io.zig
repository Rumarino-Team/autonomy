//! Replay drivers: recorded sensor playback. Recording and playback are not implemented yet.
const sensor_types = @import("sensors.zig");

pub const RecordingContext = struct {
    path: ?[]const u8 = null,
};

pub const sensors = struct {
    pub fn init(_: *sensor_types.ReplaySensorContext) !void {
        return error.ReplayNotImplemented;
    }

    pub fn deinit(_: *sensor_types.ReplaySensorContext) void {}

    pub fn ReceiveSensor(_: *sensor_types.ReplaySensorContext, _: *RecordingContext) !void {
        return error.ReplayNotImplemented;
    }

    pub fn consumeImu(sensor: *sensor_types.ReplaySensorContext) void {
        sensor_types.consumeImu(sensor);
    }
};
