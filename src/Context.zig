const math = @import("math.zig");
const std = @import("std");
const micro = @import("microcontroller/micro.zig");
const protocol = @import("microcontroller/protocol.zig");
const build = @import("build_options");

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
pub const imu_hz: usize = 400;
pub const imu_samples_per_tick = (imu_hz + mission_hz - 1 ) / mission_hz;
pub const imu_buffer_ticks : usize = 3;
pub const imu_buffer_capacity = imu_samples_per_tick * imu_buffer_ticks;


pub const ImuSample = struct {
    /// Body frame, m/s^2, gravity included.
    linear_acceleration: Vector3,
    /// Body frame, rad/s.
    angular_velocity: Vector3,
    /// Only present if the IMU fuses orientation onboard.
    orientation: ?Vector4,
    magnetic_field: ?Vector3,
    temperature_c: f32,
    timestamp_ns: u64,
};
pub const ImuNoise = struct {
    accel_noise_density: f64,
    accel_random_walk: f64,
    gyro_noise_density: f64,
    gyro_random_walk: f64,
};

pub const ImuBuffer = struct{
    items: [imu_buffer_capacity]ImuSample = undefined,
    len: usize = 0,

    pub fn append(self: *ImuBuffer, sample: ImuSample) !void{
        if(self.len == self.items.len)
            return error.ImuBuferFull;
        self.items[self.len] = sample;
        self.len += 1;
    }
    pub fn measurements(self: *const ImuBuffer )[]const ImuSample{
        return self.items[0..self.len];
    }
    pub fn reset(self: *ImuBuffer) void{
        self.len = 0;
    }
};


pub const  ControlVariables = 3 + 3 + 3 + 3; //  Positions xyz, Rotations rpy, velocities dxdydz, angular velocities drdpdy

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

const CameraType =  enum(u8){
    DepthCamera,
    MonocularCamera,
    // I'm not considering other type of cameras for now
};

pub const PixelFormat = enum(u8) { rgb8, bgr8, rgba8, mono8, yuyv, ba10 };
pub const DepthEncoding = enum(u8) { u16_mm, f32_m };
pub const DistortionModel = enum(u8) { none, plumb_bob, equidistant }; // radtan / fisheye
pub const CameraIntrinsics = struct {
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    distortion_model: DistortionModel,
    /// k1 k2 p1 p2 k3 for plumb_bob; k1..k4 for equidistant.
    distortion: [5]f64,
};
/// Sensor frame expressed in the body frame.
pub const Extrinsics = struct {
    translation: Vector3,
    rotation: Vector4,
};
pub const ImageFrame = struct {
    data: []const u8,
    width: u32,
    height: u32,
    /// Bytes per row; can be larger than width * bytes_per_pixel when rows are padded.
    stride: u32,
    format: PixelFormat,
    timestamp_ns: u64,
    sequence: u32,
};
pub const DepthFrame = struct {
    data: []const u8,
    width: u32,
    height: u32,
    stride: u32,
    encoding: DepthEncoding,
    /// Multiply the raw value by this to get meters (0.001 for u16_mm).
    depth_scale: f32,
    min_range_m: f32,
    max_range_m: f32,
    timestamp_ns: u64,
    sequence: u32,
};


pub const PlatformType =  enum(u8){
    Linux,
    Simulation,
};


const MappedBuffer = []align(std.heap.page_size_min) u8;
const buffer_count  = 4;
pub const V4l2Data =  struct {
 fd: c_int,
 /// Full side-by-side width; the left eye is the first `width / 2` pixels of each row.
 width: u32,
 height: u32,
 /// Bytes per row. Can exceed `width * 2` because the driver may pad rows for alignment.
 stride:  u32,
 /// Driver buffers mapped into this process; reading them needs no copy out of the kernel.
 buffers: [buffer_count]MappedBuffer, 
 buffer_len: u32,
 /// Whether VIDIOC_STREAMON succeeded, so shutdown knows to call VIDIOC_STREAMOFF.
 streaming: bool,
 /// Buffer that `SensorContext.rgb` points into. The driver can't reuse it until it is queued again.
 held_index: ?u32,
};

/// Simulator ground truth carried with a sensor sample.
pub const GroundTruth = struct {
    active: bool = false,
    camera_pose: math.Pose = .{ .pos = @splat(0), .quat = .{ 0, 0, 0, 1 } },
    position_ok: AxisOk = @splat(false),
    attitude_ok: AxisOk = @splat(false),
    objects_len: u8 = 0,
    objects: [max_objects]Object = undefined,
};

pub const SensorSimulatedData =  struct{
// Fill with the data of the simulation 
// In my arquitecture I think that Simulation things
// Should be more of a platform rather than a separated object
// In the applications.
    timestamp_ns: u64 = 0,
    image_width: u32 = 0,
    image_height: u32 = 0,
    accel: Vector3 = @splat(0),
    gyro: Vector3 = @splat(0),
    imu_quat: Vector4 = .{ 0, 0, 0, 1 },
    pressure_depth: f64 = 0,
    pressure_depth_ok: bool = false,
    ground_truth: GroundTruth = .{},
    /// Last generated robot-sensor readings. Camera object slices point into `detections`.
    samples: []runtime.SensorSample = &.{},
    detections: []runtime.Detection = &.{},
};

pub const PlatformData = union(PlatformType){
    Linux: V4l2Data,
    Simulation: SensorSimulatedData 
}  ;
pub const SensorContext = struct {

    // TODO: To Implement We should assign all Sensor data to Platforms

    // camera_type: CameraType, 
 
    // 


    platform_data: PlatformData,


    imu_buffer: ImuBuffer = .{},
    /// Latest RGB view; on Linux this may alias a mapped V4L2 buffer (see V4l2Data.held_index).
    rgb: ImageFrame = .{
        .data = &.{},
        .width = 0,
        .height = 0,
        .stride = 0,
        .format = .yuyv,
        .timestamp_ns = 0,
        .sequence = 0,
    },
    /// Latest IMU sample. Simulation fills this each tick; Linux stays `imu_ok = false` until a driver exists.
    imu: ImuSample = .{
        .linear_acceleration = @splat(0),
        .angular_velocity = @splat(0),
        .orientation = null,
        .magnetic_field = null,
        .temperature_c = 0,
        .timestamp_ns = 0,
    },
    imu_ok: bool = false,
    /// Linux ZED MCU hidraw fd. `-1` when the HID IMU is closed.
    imu_hid_fd: c_int = -1,
    /// Linux ZED X Nano right eye. `null` on ZED 2i and simulation.
    right: ?V4l2Data = null,
    /// Latest right-eye view; on Nano this aliases a mapped V4L2 buffer.
    rgb_right: ImageFrame = .{
        .data = &.{},
        .width = 0,
        .height = 0,
        .stride = 0,
        .format = .ba10,
        .timestamp_ns = 0,
        .sequence = 0,
    },
    /// Linux ZED X SPSC IMU fd. `-1` when the SPSC device is closed.
    imu_spsc_fd: c_int = -1,
};

pub const VisualizerContext = struct {
    enabled: bool = false,
    /// The visualizer's window state; opaque so raylib types stay out of Context.
    gui: ?*anyopaque = null,
};

/// Serial link with the thruster microcontroller. `serial` is null when no device is configured.
pub const MicroControllerContext = struct {
    io: std.Io = undefined,
    serial: ?micro.SerialDriver = null,
    tx_buffer: [micro.ThrusterCommand.size]u8 = undefined,
    /// Partial firmware reply, accumulated across ticks.
    reply: [micro.max_reply_size]u8 = undefined,
    reply_len: u8 = 0,
    /// Set once the firmware sends its ready packet after its startup delay.
    ready: bool = false,
    last_error: ?micro.FirmwareError = null,
    last_error_detail: u8 = 0,
    sent_commands: u32 = 0,
    /// Ticks whose command was skipped because the previous one was still being written.
    skipped_commands: u32 = 0,
    bad_replies: u32 = 0,
};

/// UDP link with the visualizer. `socket` is null when no visualizer host is configured.
pub const NetworkingContext = struct {
    io: std.Io = undefined,
    socket: ?std.Io.net.Socket = null,
    ip_address: std.Io.net.IpAddress = undefined,
    received_packets: u32 = 0,
    send_errors: u32 = 0,
};



pub const PerceptionContext = struct {
    persistent_yolo_objects_array: [max_objects]Object,
    seen_objects_len: u8,
    delta_time: f64,
    position_ok: AxisOk,
    attitude_ok: AxisOk,
    estimated_velocity: math.Vector3f,
    /// Body frame (gyro).
    estimated_angular_velocity: math.Vector3f,
    estimated_acceleration: math.Vector3f,
    estimated_attitude: math.Quaternionf,
    estimated_position: math.Vector3f,
    image_width: u32,
    image_height:u32,
    estimated_depth: f64,


    
    // DEPTH Estimation

};

pub const DepthKeyFrames =  struct {
    // TODOD
};
pub const VoxelFrame  = struct {
// TODOD
};
pub const MeshFrame =  struct {

};

pub const PlanningContext = struct {
    depth_keyframes_buffer: [10]DepthKeyFrames,
    voxel_representation: [5]VoxelFrame,
    mesh_representation: [5]MeshFrame,

    


};


pub const OdometryPid = struct {
    rotation_gate: f64,
    kp: Vector6,
    ki: Vector6,
    kd: Vector6,
};

/// Inner loop of the cascade. Lanes 0..3 are body linear velocity (force out),
/// lanes 3..6 are body angular velocity (torque out).
pub const VelocityPid = struct {
    kp: Vector6,
    ki: Vector6,
    kd: Vector6,
    /// Clamp on the setpoint the outer position/attitude loop asks for (m/s, rad/s).
    max_velocity: Vector6,
};

pub const PidConstants = [ControlVariables]f32;

pub const Ibvs_vector =  struct {
    cx: f64,
    cy: f64,
    height: f64, 
};

/// Body-frame translation toward a target, plus the orientation to hold.
const BodyCommand = struct {
    translation: Vector3,
    orientation: Vector4,
    velocity:   Vector3,
    angular_velocity: Vector3
};



pub const ControlContext = struct {
    target_position: Vector3,
    target_velocity: Vector3,
    target_ibvs_camera_vector: Ibvs_vector,
    target_orientation: Vector4,
    target_angular_velocity: Vector3,
    direct_controlled_translation: ?Vector3,

    odometry: OdometryPid,
    pose_sum_err: Vector6,
    pose_prev_err: Vector6,
    velocity_pid: VelocityPid,
    velocity_sum_err: Vector6,
    velocity_prev_err: Vector6,

    current_ibvs_state: Ibvs_vector,
    ibvs_center_deadband: f32,

    available_vioslam_degress: [DOF6]bool,

    tilt_correction: Vector3,
    force_error: Vector3,
    pose_prev_timestamp_ns: ?u64,
    rotation_limit: Vector3,
    camera_forward: Vector3,

    /// Row i maps the body wrench {Fx, Fy, Fz, Mx, My, Mz} to thruster i. Unused rows stay zero.
    tam: [thruster_count]Vector6,
    force_directions: math.ThrustDirections,
    moment_directions: math.ThrustDirections,
    ibvs_interaction: [ControlVariables][IBVSDOF]f64,
    goal_dist_threshold: f64,
    thrustor_saturate: f64,
    /// Written by a peer. Copied onto `thrusters` while the mission is `thruster_control`.
    commanded_thrusters: [thruster_count]f64,
    thrusters: [thruster_count]f64,
};

pub const Goal = struct {
    position: Vector3,
    look_at: math.Quaternionf,
    Ibvs_vector: Ibvs_vector,
};

pub const MissionId = enum(u8) {
    prequalify_coco,
    prequalify_robosub,
    teleop,
    mission_control,
    thruster_control,
};

pub const MissionKind = enum(u8) {
    point,
    object,
};

pub const MissionManeuver = enum(u8) {
    move,
    pass,
    circle,
};

/// One operator request. No `io` of its own, so the mission schema carries it as a single field.
pub const MissionRequest = struct {
    kind: MissionKind,
    maneuver: MissionManeuver,
    position: Vector3,
    look_direction: Vector3,
    object_class: u8,
    pending: bool,
};

pub const step_text_len = 64;
pub const goal_snapshot_len = 100;

pub const MissionContext = struct {
    mission_id: MissionId,
    request: MissionRequest,
    /// Zero-filled past `step_len`.
    step_text: [step_text_len]u8,
    step_len: u8,
    /// Remaining goals in order. Entries past `goals_len` stay zeroed because the whole array is sent.
    goals: [goal_snapshot_len]Goal,
    goals_len: u8,
    /// Wall-clock cutoff from `std.Io.Clock.awake`; `0` disables cooperative deadline checks.
    deadline_ns: i96 = 0,

    /// Truncates at `step_text_len`.
    pub fn setStep(self: *MissionContext, text: []const u8) void {
        const len = @min(text.len, step_text_len);
        @memcpy(self.step_text[0..len], text[0..len]);
        @memset(self.step_text[len..], 0);
        self.step_len = @intCast(len);
    }

    pub fn step(self: *const MissionContext) []const u8 {
        return self.step_text[0..@min(self.step_len, step_text_len)];
    }
};

const abi =  @import("simulator/Abi.zig");
const runtime =  abi.runtime;
const compile =  abi.compile;

const mj = @import("mujoco_c");
// Native builds can carry the context without importing the MuJoCo bindings.
const Model = if (build.simulator) mj.mjModel else opaque {};
const ModelData = if (build.simulator) mj.mjData else opaque {};

pub const Force = enum { gravity, hydrodynamics, thrusters };



/// In-process simulation session: scene ownership, physics, and mission frames.
/// Behavior lives in simulator/SimulationWorld.zig; this struct is the shared data.
pub const SimulationWorldContext = struct {
    io: std.Io,
    robot_catalog: compile.RobotCatalog,
    scene_catalog: compile.SceneCatalog,

    // SETTINGS DATA
    dt_numerator: u32 = 1,
    dt_denominator: u32 = 360,
    integrator: runtime.Integrator = .default,
    hydro_period: u32 = 7,
    gravity: runtime.Vec3 = .{ 0, 0, 9.81 },
    current: runtime.Vec3 = @splat(0),
    water_density: f64 = 1025,
    bounds: runtime.Bounds = .{},

    // OLD SCENES DATA
    allocator: std.mem.Allocator,
    objects: []const compile.BodySlot,
    local_bounds: []LocalBounds = &.{},
    robot_spawn_pose: ?runtime.Pose = null,
    thruster_len: u8,
    sensor_len: u8,
    forces: []const runtime.Force = &.{ .gravity, .hydrodynamics, .thrusters },
    //OLD SCENES DATA LAYOUT
        
    
    
    
    // MUJOCO BACKEND DATA: engine handles; `states` and `contacts` are refreshed after every step.
    model: ?*Model = null,
    data: ?*ModelData = null,
    body_ids: []c_int = &.{},
    states: []runtime.BodyState = &.{},
    contacts: std.ArrayList(runtime.Contact) = .empty,

    wrenches: []runtime.Wrench,
    hulls: [runtime.max_hulls]@import("simulator/Hydrodynamics.zig").Hull = @splat(.{}),
    fluid: []runtime.Wrench,
    previous_linear: []compile.Vec3f,
    previous_angular: []compile.Vec3f,
    scratch: []align(@alignOf(f64)) u8,
    rotors: [runtime.thruster_count]runtime.RotorState = @splat(runtime.RotorState{ .omega = 0, .integral = 0, .torque = 0, .thrust = 0 }),
    preset_robot: []const u8 = "",
    preset_scene: []const u8 = "",
    commands: runtime.ThrusterCommands = @splat(0),
    tick: u64 = 0,
    realtime: bool,
    tam_len: usize,
    failed: bool = false,
    live: bool = false,
    started: std.Io.Clock.Timestamp,
};

pub const LocalBounds = struct { lo: Vector3, hi: Vector3 };

// Initial Configuration

pub const RobotId = enum { hydrus, proteus };

/// Compile-time policy from `build_options`; never stored on `State`.
pub const Configuration = struct {
    pub const platform: PlatformType = if (build.simulator) .Simulation else .Linux;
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
    pub const parallel_missions_fuzz : bool  =  true;
};


pub const ThreadPool = struct{
    const worker_count = 8;
};

comptime {
    if (Configuration.visualizer and !build.simulator)
        @compileError("embedded visualizer requires -Dsimulator");
}

pub const State = struct {
    simulator: SimulationWorldContext, //TODO: We need to specialize this in Comptime
    visualizer: VisualizerContext, // TODO: We need to specialize this in Comptime
    networking: NetworkingContext,
    micro: MicroControllerContext,
    sensor: SensorContext,
    control: ControlContext,
    perception: PerceptionContext,
    mission: MissionContext,
    /// Linux camera/IMU poll ring. Unused on simulator builds.
    io_uring: if (build.simulator) void else std.os.linux.IoUring = if (build.simulator) {} else undefined,
    camera_poll_armed: bool = false,
    camera_right_poll_armed: bool = false,
    imu_poll_armed: bool = false,
};

/// Resets every context and loads the tuning of `Configuration.robot`.
/// The robot tables are checked at compile time by `assertRobot`.
pub fn initState(state: *State) void {
    state.visualizer = .{};
    // The socket is opened by networking.NetworkingInit.
    state.networking = .{};
    // The serial port is opened by micro.init.
    state.micro = .{};
    // Platform data is opened by sensors.init.
    state.sensor = .{ .platform_data = .{ .Simulation = .{} } };
    state.control = std.mem.zeroes(ControlContext);
    state.perception = std.mem.zeroes(PerceptionContext);
    state.perception.estimated_attitude = .{ 0, 0, 0, 1 };
    state.mission = std.mem.zeroes(MissionContext);
    state.camera_poll_armed = false;
    state.camera_right_poll_armed = false;
    state.imu_poll_armed = false;

    const camera_forward: Vector3 = .{ 0, 1, 0 };
    // TODO: Untuned starting point for the inner velocity loop; tune on each robot.
    const default_velocity_pid = VelocityPid{
        .kp = .{ 4.0, 4.0, 4.0, 2.0, 2.0, 2.0 },
        .ki = .{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
        .kd = .{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
        .max_velocity = .{ 0.5, 0.5, 0.5, 0.6, 0.6, 0.6 },
    };

    const control = &state.control;
    control.camera_forward = camera_forward;
    control.target_orientation = .{ 0, 0, 0, 1 };
    control.goal_dist_threshold = 1;
    control.thrustor_saturate = 5;
    control.ibvs_center_deadband = 0.05;
    control.target_ibvs_camera_vector = .{ .cx = 0, .cy = 0, .height = 0.9 };
    control.velocity_pid = default_velocity_pid;

    switch (Configuration.robot) {
        .hydrus => {
            const hydrus_tam = [_]Vector6{
                .{ -2.4142, 1.0, 0.0, 0.0, 0.0, 1.0 },
                .{ 2.4142, 1.0, 0.0, 0.0, 0.0, -1.0 },
                .{ -2.4142, -1.0, 0.0, 0.0, 0.0, -1.0 },
                .{ 2.4142, -1.0, 0.0, 0.0, 0.0, 1.0 },
                .{ 0.0, 0.0, -1.0, -1.0, 1.0, 0.0 },
                .{ 0.0, 0.0, -1.0, -1.0, -1.0, 0.0 },
                .{ 0.0, 0.0, -1.0, 1.0, 1.0, 0.0 },
                .{ 0.0, 0.0, -1.0, 1.0, -1.0, 0.0 },
            };
            const hydrus_odometry = OdometryPid{
                .rotation_gate = 0.292699081688714,
                .kp = .{ 1.0, 0.7, 1.1, 3.0, 6.0, 8.0 },
                .ki = .{ 0.0, 0.0, 0.4, 1.0, 1.0, 0.0 },
                .kd = .{ 0.3, 0.3, 0.35, 3.3, 6.2, 8.0 },
            };
            const hydrus_interaction = [6][3]f64{
                .{ 0, 0, 0 },
                .{ 0, 0, 4 },
                .{ 0, -1, 0 },
                .{ -1, 0, 0 },
                .{ 0, 0, 0 },
                .{ 0, 0, 0 },
            };
            const hydrus_rotation_limit: Vector3 = .{ 0, 0, 100 };
            comptime assertRobot("hydrus", &hydrus_tam, hydrus_odometry, hydrus_interaction, hydrus_rotation_limit, camera_forward);

            control.rotation_limit = hydrus_rotation_limit;
            control.odometry = hydrus_odometry;
            control.ibvs_interaction = @splat(@splat(0));
            control.ibvs_interaction[0..hydrus_interaction.len].* = hydrus_interaction;
            setAllocation(control, &hydrus_tam);
            state.mission.mission_id = .prequalify_robosub;
        },
        .proteus => {
            const proteus_tam = [_]Vector6{
                .{ 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 },
                .{ 0.0, 1.0, 0.0, 0.0, 0.0, -1.0 },
                .{ 0.0, 0.0, -1.0, 1.0, 1.0, 0.0 },
                .{ 0.0, 0.0, -1.0, 1.0, -1.0, 0.0 },
                .{ 0.0, 0.0, -1.0, -1.0, 1.0, 0.0 },
                .{ 0.0, 0.0, -1.0, -1.0, -1.0, 0.0 },
            };
            const proteus_odometry = OdometryPid{
                .rotation_gate = 0.392699081688714,
                .kp = .{ 1.0, 1.0, 2.2, 2.4, 2.4, 2.0 },
                .ki = .{ 0.0, 0.0, 0.05, 0.05, 0.05, 0.0 },
                .kd = .{ 0.1, 0.1, 0.4, 0.2, 0.2, 2.0 },
            };
            const proteus_interaction = [6][3]f64{
                .{ 0, 0, 0 },
                .{ 0, 0, 1 },
                .{ 0, 0, 0 },
                .{ 0, 0, 0 },
                .{ 0, 0, 0 },
                .{ -1, 0, 0 },
            };
            const proteus_rotation_limit: Vector3 = .{ 0.3, 0, 100 };
            comptime {
                if (proteus_tam.len != 6) @compileError("Proteus requires six TAM rows");
                assertRobot("proteus", &proteus_tam, proteus_odometry, proteus_interaction, proteus_rotation_limit, camera_forward);
            }

            control.rotation_limit = proteus_rotation_limit;
            control.odometry = proteus_odometry;
            control.target_ibvs_camera_vector.height = 0.35;
            control.ibvs_interaction = @splat(@splat(0));
            control.ibvs_interaction[0..proteus_interaction.len].* = proteus_interaction;
            setAllocation(control, &proteus_tam);
            state.mission.mission_id = .mission_control;
        },
    }
}

/// The two control projections depend only on the robot's allocation matrix.
fn setAllocation(control: *ControlContext, comptime rows: []const Vector6) void {
    control.tam = @splat(@splat(0));
    @memcpy(control.tam[0..rows.len], rows);
    control.force_directions = comptime math.ThrustDirections.fromTamLinearForces(rows) catch unreachable;
    control.moment_directions = comptime math.ThrustDirections.fromTamMoments(rows) catch unreachable;
}

fn rowIsZero(row: Vector6) bool {
    inline for (0..6) |column| if (row[column] != 0) return false;
    return true;
}

fn assertRobot(
    comptime name: []const u8,
    comptime tam: []const Vector6,
    comptime odometry: OdometryPid,
    comptime interaction: [6][3]f64,
    comptime rotation_limit: math.Vector3f,
    comptime camera_forward: math.Vector3f,
) void {
    @setEvalBranchQuota(100_000);
    if (tam.len == 0 or tam.len > 8) @compileError(name ++ ": tam length out of range");
    var last_nonzero: usize = 0;
    for (tam, 0..) |row, index| {
        inline for (0..6) |column| {
            if (!std.math.isFinite(row[column])) @compileError(name ++ ": TAM gain is not finite");
        }
        if (!rowIsZero(row)) last_nonzero = index + 1;
    }
    if (last_nonzero != tam.len) @compileError(name ++ ": TAM length does not match the last nonzero row");

    inline for (.{ odometry.kp, odometry.ki, odometry.kd }) |gains| {
        inline for (0..6) |column| {
            if (!std.math.isFinite(gains[column])) @compileError(name ++ ": odometry gain is not finite");
        }
    }
    if (!std.math.isFinite(odometry.rotation_gate)) @compileError(name ++ ": rotation_gate is not finite");
    for (interaction) |row| {
        for (row) |gain| {
            if (!std.math.isFinite(gain)) @compileError(name ++ ": interaction gain is not finite");
        }
    }
    if (!(math.length3f(camera_forward) > 1e-4)) @compileError(name ++ ": camera_forward has zero length");

    const forces = math.ThrustDirections.fromTamLinearForces(tam) catch {
        @compileError(name ++ ": TAM forces are not finite");
    };
    const moments = math.ThrustDirections.fromTamMoments(tam) catch {
        @compileError(name ++ ": TAM moments are not finite");
    };
    if (moments.rank != 3) @compileError(name ++ ": TAM does not torque about roll, pitch, and yaw");
    if (forces.rank == 0) @compileError(name ++ ": TAM produces no body force");

    const axes = [3]math.Vector3f{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } };
    const axis_names = [_][]const u8{ "X", "Y", "Z" };
    inline for (axes, axis_names, 0..) |axis, axis_name, i| {
        const direct = forces.alongThrust(axis);
        if (@abs(direct[i]) > 1e-3) continue;
        var recovered = false;
        for (forces.basis[0..forces.rank]) |thrust| {
            const covered = math.coverForce(forces, moments, axis + thrust, rotation_limit, camera_forward);
            if (@abs(covered.force[i]) > 1e-3) recovered = true;
        }
        if (!recovered) @compileError(name ++ ": body " ++ axis_name ++ " force is not in the TAM and coverForce cannot recover it");
    }
}
