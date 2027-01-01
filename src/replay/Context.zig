const context = @import("../Context.zig");
const controller = @import("../autonomy/controller/controller.zig");
const perception = @import("../autonomy/perception/perception.zig");
const planning = @import("../autonomy/planning/planning.zig");
const mission = @import("../autonomy/mission/missionv1.zig");
const hydrus = @import("../robots/auvs/hydrus_auv.zig");
const sensor_types = @import("sensors.zig");
const drivers = @import("io.zig");

/// Compile-time policy for recorded-sensor playback. Recording is not implemented yet.
pub const Configuration = struct {
    pub const kind: context.RuntimeKind = .replay;
    pub const robot = hydrus;
    pub const mission_id: mission.MissionId = .prequalify_robosub;
    pub const missions: []const mission.Task = &mission.robosub;
};

pub const ControlContext = controller.ControlContext(Configuration.robot.thruster_count);

pub const State = struct {
    recording: drivers.RecordingContext = .{},
    sensor: sensor_types.ReplaySensorContext = .{},
    control: ControlContext = undefined,
    perception: perception.PerceptionContext = undefined,
    planning: planning.PlanningContext = .{},
    mission: mission.MissionContext = .{},
    mission_exec: mission.Executor = .{},
};
