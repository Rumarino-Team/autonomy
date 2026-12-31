const context = @import("../Context.zig");
const build = @import("build_options");
const controller = @import("../autonomy/controller/controller.zig");
const perception = @import("../autonomy/perception/perception.zig");
const planning = @import("../autonomy/planning/planning.zig");
const mission = @import("../autonomy/mission/missionv1.zig");
const hydrus = @import("../robots/auvs/hydrus_auv.zig");
const sensor_types = @import("sensors.zig");
const visualizer = @import("../visualizer/visualizer.zig");
const simulator = @import("SimulationWorld.zig");

/// Compile-time policy from `build_options`; never stored on `State`.
pub const Configuration = struct {
    pub const kind: context.RuntimeKind = .simulation;
    pub const robot = hydrus;
    pub const mission_id: mission.MissionId = .prequalify_robosub;
    pub const missions: []const mission.Task = &mission.robosub;
    pub const sim_robot: [:0]const u8 = "hydrus";
    pub const sim_scene: [:0]const u8 = "robosub_course";
    pub const sim_realtime: bool = build.sim_realtime;
    /// Opens the embedded visualizer window.
    pub const visualizer: bool = build.gui;
    pub const parallel_missions_fuzz: bool = true;
};

pub const ControlContext = controller.ControlContext(Configuration.robot.thruster_count);

pub const State = struct {
    simulator: simulator.SimulationWorldContext = undefined,
    visualizer: visualizer.VisualizerContext = .{},
    sensor: sensor_types.SimulatedSensorContext = .{},
    control: ControlContext = undefined,
    perception: perception.PerceptionContext = undefined,
    planning: planning.PlanningContext = .{},
    mission: mission.MissionContext = .{},
    mission_exec: mission.Executor = .{},
};
