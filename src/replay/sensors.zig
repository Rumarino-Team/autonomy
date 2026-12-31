//! Recorded-sample placeholders. Playback fills these once a recording format exists.
const shared = @import("../sensors.zig");

pub const ImuSample = shared.ImuSample;
pub const ImuBuffer = shared.ImuBuffer;
pub const ImageFrame = shared.ImageFrame;
pub const consumeImu = shared.consumeImu;

pub const ReplaySensorContext = struct {
    imu_buffer: ImuBuffer = .{},
    rgb: ImageFrame = shared.empty_image,
    imu: ImuSample = shared.empty_imu,
    imu_ok: bool = false,
};
