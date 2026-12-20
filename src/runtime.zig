const std = @import("std");
const context = @import("Context.zig");
const simulator_enabled = @import("build_options").simulator;
const sim_world = if (simulator_enabled) @import("simulator/SimulationWorld.zig") else struct {};
const sensors = @import("sensors/sensors.zig");
const perception = @import("perception/perception.zig");
const planning = @import("planning/planning.zig");
const controller = @import("controller/controller.zig");
const micro = @import("microcontroller/micro.zig");
const networking = @import("networking/networking.zig");
const visualizer = @import("visualizer/visualizer.zig");
const linux = std.os.linux;

pub const State = context.State;
pub const Configuration = context.Configuration;
pub const PlatformType = context.PlatformType;

pub const SimulationWorldTick = if (simulator_enabled) sim_world.SimulationWorldTick else {};
pub const ReceiveSensor = sensors.ReceiveSensor;
pub const Perception = perception.Perception;
pub const LocalPlanning = planning.LocalPlanning;
pub const control = controller.control;
pub const controlUpdate = controller.controlUpdate;
pub const MicroController = micro.MicroController;
pub const Networking = networking.Networking;
pub const Visualize = visualizer.Visualize;

const PollEvent = enum(u8) {
    imu,
    camera,
    camera_right,
};

pub fn init(state: *State, allocator: std.mem.Allocator, io: std.Io) !void {
    context.initState(state);
    if (comptime simulator_enabled) try sim_world.SimulationWorldInit(state, allocator, io);
    try sensors.init(state);
    if (Configuration.platform == .Linux) try initIoUring(state);
    try networking.NetworkingInit(state, io);
    try micro.init(state, io);
    try visualizer.init(state, allocator);
}

pub fn deinit(state: *State) void {
    visualizer.deinit(state);
    micro.deinit(state);
    networking.deinit(state);
    if (Configuration.platform == .Linux) state.io_uring.deinit();
    sensors.deinit(state);
    if (comptime simulator_enabled) sim_world.SimulationWorldDeinit(state);
}

pub fn checkMissionDeadline(state: *State, io: std.Io) !void {
    const deadline_ns = state.mission.deadline_ns;
    if (deadline_ns == 0) return;
    const now = std.Io.Clock.awake.now(io).toNanoseconds();
    if (now >= deadline_ns) return error.DeadlineExceeded;
}

fn initIoUring(state: *State) !void {
    state.io_uring = try linux.IoUring.init(8, 0);
    errdefer state.io_uring.deinit();
    state.camera_poll_armed = false;
    state.camera_right_poll_armed = false;
    state.imu_poll_armed = false;
    try rearmPoll(state, .camera);
    if (sensors.cameraRightFd(state) != null) try rearmPoll(state, .camera_right);
    if (sensors.imuFd(state) != null) try rearmPoll(state, .imu);
}

fn waitPoll(state: *State) !PollEvent {
    _ = try state.io_uring.submit_and_wait(1);
    const cqe = try state.io_uring.copy_cqe();
    if (cqe.res < 0) return error.IoUringPollFailed;
    const tag = std.math.cast(u8, cqe.user_data) orelse return error.UnknownPollEvent;
    const event = std.meta.intToEnum(PollEvent, tag) catch return error.UnknownPollEvent;
    switch (event) {
        .camera => state.camera_poll_armed = false,
        .camera_right => state.camera_right_poll_armed = false,
        .imu => state.imu_poll_armed = false,
    }
    const revents: u32 = @intCast(cqe.res);
    if (revents & (linux.POLL.ERR | linux.POLL.HUP | linux.POLL.NVAL) != 0) return error.SensorDeviceError;
    return event;
}

fn rearmPoll(state: *State, event: PollEvent) !void {
    const fd = switch (event) {
        .camera => try sensors.cameraFd(state),
        .camera_right => sensors.cameraRightFd(state) orelse return error.CameraNotConfigured,
        .imu => sensors.imuFd(state) orelse return error.ImuNotConfigured,
    };
    const armed = switch (event) {
        .camera => &state.camera_poll_armed,
        .camera_right => &state.camera_right_poll_armed,
        .imu => &state.imu_poll_armed,
    };
    if (armed.*) return error.AlreadyArmed;

    _ = try state.io_uring.poll_add(@intFromEnum(event), fd, linux.POLL.IN);
    const submitted = try state.io_uring.submit();
    if (submitted != 1) return error.IncompleteSubmission;
    armed.* = true;
}

fn waitForLinuxTick(state: *State) !void {
    if (comptime Configuration.platform != .Linux) unreachable else {
        state.sensor.imu_buffer.reset();
        while (true) {
            const event = try waitPoll(state);
            switch (event) {
                .imu => {
                    try sensors.acquireImu(state);
                    try rearmPoll(state, .imu);
                },
                .camera, .camera_right => |eye| {
                    if (sensors.cameraRightFd(state) != null) {
                        try sensors.acquireCameraEye(state, eye == .camera_right);
                        try rearmPoll(state, eye);
                        if (!sensors.nanoPairReady()) continue;
                        sensors.finishNanoPair();
                        return;
                    }
                    const have_frame = try sensors.acquireCamera(state);
                    try rearmPoll(state, .camera);
                    if (!have_frame) continue;
                    return;
                },
            }
        }
    }
}

pub fn waitForTick(state: *State) !void {
    if (comptime Configuration.platform == .Simulation) {
        try SimulationWorldTick(state);
        try ReceiveSensor(state);
        return;
    }
    try waitForLinuxTick(state);
}

pub fn tick(state: *State) !void {
    sensors.consumeImu(state);
    try Perception(state);
    try LocalPlanning(state);
    try control(state);
    try MicroController(state);
    try Networking(state);
    try Visualize(state);
}
