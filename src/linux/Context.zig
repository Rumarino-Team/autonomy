const context = @import("../Context.zig");
const protocol = @import("../protocol.zig");
const build = @import("build_options");
const wait_queue = @import("WaitQueue.zig");
const controller = @import("../autonomy/controller/controller.zig");
const perception = @import("../autonomy/perception/perception.zig");
const planning = @import("../autonomy/planning/planning.zig");
const mission = @import("../autonomy/mission/missionv1.zig");
const hydrus = @import("../robots/auvs/hydrus_auv.zig");
const drivers = @import("io.zig");
const sensor_types = @import("sensors.zig");
const events = @import("../autonomy/events.zig");
const recorder = @import("recorder.zig");

pub const PlatformType = enum {
    LinuxJetson,
    LinuxLaptop,
};

/// Compile-time policy from `build_options`; never stored on `State`.
pub const Configuration = struct {
    pub const kind: context.RuntimeKind = .linux;
    pub const platform: PlatformType = .LinuxJetson;
    /// Preserve camera-driven ticks on ZED builds. Without a camera, tick at mission_hz.
    pub const waiting_policy: wait_queue.WaitingPolicy =
        if (build.zed_camera or build.zed_x_nano) .Camera else .Timer;
    pub const robot = hydrus;
    pub const mission_id: mission.MissionId = .prequalify_robosub;
    pub const missions: []const mission.Task = &mission.robosub;
    pub const camera_device: [:0]const u8 = "/dev/video0";
    /// IP literal of the visualizer; null leaves networking off.
    pub const visualizer_host: ?[]const u8 = build.visualizer_host;
    /// Thruster microcontroller tty (for example /dev/ttyACM0); null leaves the serial link off.
    pub const serial_device: ?[:0]const u8 = null;
    pub const serial_baud: u32 = protocol.serial_baud;
};

pub const ControlContext = controller.ControlContext(Configuration.robot.thruster_count);

pub const State = struct {
    wait_queue: wait_queue.LinuxQueue = undefined,

    events: events.EventContext = .{},
    recorder: recorder.RecorderContext = .{},

    networking: drivers.networking.NetworkingContext = .{},
    micro: drivers.micro.MicroControllerContext = .{},
    sensor: sensor_types.LinuxSensorContext = .{},
    control: ControlContext = undefined,
    perception: perception.PerceptionContext = undefined,
    planning: planning.PlanningContext = .{},
    mission: mission.MissionContext = .{},
    mission_exec: mission.Executor = .{},
};
