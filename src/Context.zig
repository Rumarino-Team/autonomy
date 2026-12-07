//! Shared application data definitions. No Linux drivers, runtime or node-state generator.
//! A node declares only the contexts it actually needs. No storage is allocated here.
const Auv = @import("Auv.zig");
const math = @import("math.zig");

pub const Access = enum { controllable, runtime, private };

pub const Vector3 = math.Vector3f; // Position and rotation
pub const Vector2 = math.Vector2f; // 2d image points
pub const Vector4 = math.Quaternionf; // Quaternions
pub const Vector6 = math.Vector6f; // Odometry pose

pub const DOF6 = 6;
pub const DOF3 = 3;
pub const thruster_count = 8;

pub const PerceptionContext = struct {
    persistent_objects_array: [Auv.Frame.max_objects]Auv.Object,
    seen_objects_len: u8, // TODO: Can we replace this with a slice?
    persistent_2d_objects_array: [Auv.Frame.max_objects]Auv.Object2d,
    seen_objects2d_len: u8,
    pub const io = .{
        .persistent_objects_array = Access.runtime,
        .seen_objects_len = Access.runtime,
        .persistent_2d_objects_array = Access.runtime,
        .seen_objects2d_len = Access.runtime,
    };
};

pub const OdometryPid = struct {
    rotation_gate: f64,
    kp: Vector6,
    ki: Vector6,
    kd: Vector6,
};

pub const ControlContext = struct {
    target_position: Vector3,
    target_orientation: Vector4,
    translation: ?Vector3,

    pose_sum_err: Vector6,
    pose_prev_err: Vector6,

    available_pose_axes: [DOF6]bool,

    tilt_correction: Vector3,
    force_error: Vector3,
    pose_prev_timestamp_ns: ?u64,

    desired_2d_position: Vector2,
    desired_2d_object_height: f64,
    rotation_limit: Vector3,
    camera_forward: Vector3,

    tam: [thruster_count]Vector6,
    tam_len: u8,
    odometry: OdometryPid,

    ibvs_center_deadband: f64,
    ibvs_interaction_cols: u8,
    ibvs_interaction: [DOF6][DOF3]f64,
    goal_dist_threshold: f64,
    thrustor_saturate: f64,
    /// Written by a peer. Copied onto `thrusters` while the mission is `thruster_control`.
    commanded_thrusters: [thruster_count]f64,
    thrusters: [thruster_count]f64,
    /// Copied from the sensor frame each publish so a peer can draw the vehicle.
    camera_pose: math.Pose,
    position_ok: Auv.AxisOk,
    attitude_ok: Auv.AxisOk,
    depth: f64,
    depth_ok: bool,

    pub const io = .{
        .target_position = Access.controllable,
        .target_orientation = Access.controllable,
        .translation = Access.controllable,
        .desired_2d_position = Access.controllable,
        .desired_2d_object_height = Access.controllable,
        .available_pose_axes = Access.controllable,
        .odometry = Access.controllable,
        .commanded_thrusters = Access.controllable,
        .force_error = Access.runtime,
        .tam_len = Access.runtime,
        .thrusters = Access.runtime,
        .camera_pose = Access.runtime,
        .position_ok = Access.runtime,
        .attitude_ok = Access.runtime,
        .depth = Access.runtime,
        .depth_ok = Access.runtime,
    };
};

pub const Goal = struct {
    position: Vector3,
    look_at: Vector3,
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

    pub const io = .{
        .mission_id = Access.controllable,
        .request = Access.controllable,
        .step_text = Access.runtime,
        .step_len = Access.runtime,
        .goals = Access.runtime,
        .goals_len = Access.runtime,
    };
};
