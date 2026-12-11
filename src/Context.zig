const math = @import("math.zig");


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
