const math = @import("math.zig");
const std = @import("std");

pub const Vector3 = math.Vector3f; // Position and rotation
pub const Vector2 = math.Vector2f; // 2d image points
pub const Vector4 = math.Quaternionf; // Quaternions
pub const Vector6 = math.Vector6f; // Odometry pose

pub const DOF6 = 6;
pub const DOF3 = 3;
pub const IBVSDOF = 3;
pub const thruster_count = 8;
pub const max_objects = 64;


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

pub const PixelFormat = enum(u8) { rgb8, bgr8, rgba8, mono8, yuyv };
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

pub const SensorSimulatedData =  struct{
// Fill with the data of the simulation 
// In my arquitecture I think that Simulation things
// Should be more of a platform rather than a separated object
// In the applications.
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
};

pub const VisualizerContext = struct {
    enabled: bool = false,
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
const SimSession = @import("simulator/Session.zig");
const SimScene = @import("simulator/Scene.zig");
const SimSensors = @import("simulator/sensors.zig");
const MujocoBackend =  @import("simulator/mujoco.zig");
const runtime =  abi.runtime;
const compile =  abi.compile;

const mj = @import("mujoco_c");

pub const MujocoBackendData  =  struct {
    source: *const SimulationWorldContext,
    allocator: std.mem.Allocator,
    model: ?*mj.mjModel = null,
    data: ?*mj.mjData = null,
    body_ids: []c_int = &.{},
    states: []runtime.BodyState = &.{},
    contacts: std.ArrayList(runtime.Contact) = .empty,

};

pub const Force = enum { gravity, hydrodynamics, thrusters };



/// In-process simulation session: scene ownership, physics, and mission frames.
/// Behavior lives in simulator/Session.zig and simulator/Scene.zig; this struct is the shared data.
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
    robot_spawn_pose: ?runtime.Pose = null,
    thruster_len: u8,
    sensor_len: u8,
    routing: runtime.Routing,
    forces: []const runtime.Force = &.{ .gravity, .hydrodynamics, .thrusters },
    //OLD SCENES DATA LAYOUT
        
    
    
    
    backend: MujocoBackend,
    sensors: SimSensors,
    wrenches: []runtime.Wrench,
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

    pub const init = SimSession.init;
    pub const deinit = SimSession.deinit;
    pub const setThrusters = SimSession.setThrusters;
    pub const timestamp = SimSession.timestamp;
    pub const reset = SimSession.reset;
    pub const refreshSensors = SimSession.refreshSensors;
    pub const observation = SimSession.observation;
    pub const bodyStates = SimSession.bodyStates;
    pub const advanceSimulation = SimSession.advanceSimulation;
    pub const fillCameraSample = SimSession.fillCameraSample;

    pub const robot = SimScene.robot;
    pub const initialPose = SimScene.initialPose;
    pub const centerOfMass = SimScene.centerOfMass;
    pub const timestep = SimScene.timestep;
};

// Initial Configuration

pub const Configuration = struct {
    current_platform: PlatformType,
    camera_device: []const u8 = "/dev/video0",
};

pub const State = struct {
    simulator: SimulationWorldContext, //TODO: We need to specialize this in Comptime
    visualizer: VisualizerContext, // TODO: We need to specialize this in Comptime
    sensor: SensorContext,
    control: ControlContext,
    perception: PerceptionContext,
    mission: MissionContext,
    config: Configuration,
};
