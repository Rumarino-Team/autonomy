//! Dispatch high-level mission commands through the selected vehicle's adapter.
const MissionIO = @import("MissionIO.zig");

pub fn dispatch(command: MissionIO.MissionCommand, vehicle: anytype) !void {
    switch (command.kind) {
        .point => {
            if (command.maneuver != .move) return error.InvalidPointManeuver;
            try vehicle.moveToPoint(command.position, command.look_direction);
        },
        .object => try vehicle.moveAroundObject(command.object_class, command.maneuver),
    }
}
