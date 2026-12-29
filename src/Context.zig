const math = @import("math.zig");
const std = @import("std");
const protocol = @import("drivers/microcontroller/protocol.zig");
const build = @import("build_options");
const wait_queue = @import("runtime/AsyncWaitQueue.zig");

pub const Vector3 = math.Vector3f; // Position and rotation
pub const Vector2 = math.Vector2f; // 2d image points
pub const Vector4 = math.Quaternionf; // Quaternions
pub const Vector6 = math.Vector6f; // Odometry pose

pub const DOF6 = 6;
pub const DOF3 = 3;
pub const IBVSDOF = 3;
pub const thruster_count = 8;
pub const max_objects = 64;

pub const mission_hz: usize = 30;

pub const Object = struct {
    bbox: math.BoundingBox,
    top_left: Point2u,
    bottom_right: Point2u,
    id: u32,
    cls: u8,
};
pub const Point2u = struct {
    x: u32,
    y: u32,
};

pub const AxisOk = @Vector(DOF3, bool);

pub const PlatformType = enum {
    LinuxJetson,
    LinuxLaptop,
    LinuxSimulator,
    SimFuzzing,
};

const controller = @import("autonomy/controller/controller.zig");
const perception = @import("autonomy/perception/perception.zig");
const mission = @import("autonomy/mission/missionv1.zig");
const drivers = if (build.simulator)
    @import("drivers/SimulatedDrivers.zig")
else
    @import("drivers/LinuxDrivers.zig");
const sensor_types = @import("drivers/sensors.zig");
const micro = drivers.micro;
const networking = drivers.networking;
const visualizer = @import("visualizer/visualizer.zig");
const simulator = if (build.simulator) @import("simulator/SimulationWorld.zig") else struct {};

// Initial Configuration

pub const RobotId = enum { hydrus, proteus };

/// Compile-time policy from `build_options`; never stored on `State`.
pub const Configuration = struct {
    pub const platform: PlatformType = if (build.simulator) .LinuxSimulator else .LinuxJetson;
    pub const linux_io = platform == .LinuxJetson or platform == .LinuxLaptop;
    /// Preserve camera-driven ticks on ZED builds. Without a camera, tick at mission_hz.
    pub const waiting_policy: wait_queue.WaitingPolicy =
        if (build.zed_camera or build.zed_x_nano) .Camera else .Timer;
    pub const robot: RobotId = .hydrus;
    pub const camera_device: [:0]const u8 = "/dev/video0";
    pub const sim_robot: [:0]const u8 = "hydrus";
    pub const sim_scene: [:0]const u8 = "robosub_course";
    pub const sim_realtime: bool = build.sim_realtime;
    /// IP literal of the visualizer; null leaves networking off.
    pub const visualizer_host: ?[]const u8 = build.visualizer_host;
    /// Opens the embedded visualizer window (needs `-Dsimulator`).
    pub const visualizer: bool = build.gui;
    /// Thruster microcontroller tty (for example /dev/ttyACM0); null leaves the serial link off.
    pub const serial_device: ?[:0]const u8 = null;
    pub const serial_baud: u32 = protocol.serial_baud;
    pub const parallel_missions_fuzz: bool = true;
};

comptime {
    if (Configuration.visualizer and !build.simulator)
        @compileError("embedded visualizer requires -Dsimulator");
}

pub const State = struct {
    wait_queue: if (Configuration.linux_io) ?wait_queue.LinuxQueue else void =
        if (Configuration.linux_io) null else {},
    simulator: if (build.simulator) simulator.SimulationWorldContext else void, // TODO: We need to specialize this in Comptime
    visualizer: visualizer.VisualizerContext, // TODO: We need to specialize this in Comptime
    networking: networking.NetworkingContext,
    micro: micro.MicroControllerContext,
    sensor: sensor_types.SensorContext,
    control: controller.ControlContext,
    perception: perception.PerceptionContext,
    mission: mission.MissionContext,
    mission_exec: mission.Executor = .{},
};
