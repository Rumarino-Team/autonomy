const std = @import("std");
const math = @import("../../math.zig");
const context = @import("../../Context.zig");
const controller = @import("../../autonomy/controller/controller.zig");
const perception = @import("../../autonomy/perception/perception.zig");

const Vector3 = context.Vector3;
const Vector6 = context.Vector6;
const VelocityPid = controller.VelocityPid;
const OdometryPid = controller.OdometryPid;
const mission = @import("../../autonomy/mission/missionv1.zig");
const planning = @import("../../autonomy/planning/planning.zig");

/// Hydrus thruster allocation: row i maps body wrench to thruster i.
pub const tam = [_]Vector6{
    .{ -2.4142, 1.0, 0.0, 0.0, 0.0, 1.0 },
    .{ 2.4142, 1.0, 0.0, 0.0, 0.0, -1.0 },
    .{ -2.4142, -1.0, 0.0, 0.0, 0.0, -1.0 },
    .{ 2.4142, -1.0, 0.0, 0.0, 0.0, 1.0 },
    .{ 0.0, 0.0, -1.0, -1.0, 1.0, 0.0 },
    .{ 0.0, 0.0, -1.0, -1.0, -1.0, 0.0 },
    .{ 0.0, 0.0, -1.0, 1.0, 1.0, 0.0 },
    .{ 0.0, 0.0, -1.0, 1.0, -1.0, 0.0 },
};

pub const thruster_count: usize = tam.len;

pub const ControlContext = controller.ControlContext(thruster_count);

pub const odometry = OdometryPid{
    .rotation_gate = 0.292699081688714,
    .kp = .{ 1.0, 0.7, 1.1, 3.0, 6.0, 8.0 },
    .ki = .{ 0.0, 0.0, 0.4, 1.0, 1.0, 0.0 },
    .kd = .{ 0.3, 0.3, 0.35, 3.3, 6.2, 8.0 },
};

pub const interaction = [controller.ControlVariables][context.IBVSDOF]f64{
    .{ 0, 0, 0 },
    .{ 0, 0, 4 },
    .{ 0, -1, 0 },
    .{ -1, 0, 0 },
    .{ 0, 0, 0 },
    .{ 0, 0, 0 },
    .{ 0, 0, 0 },
    .{ 0, 0, 0 },
    .{ 0, 0, 0 },
    .{ 0, 0, 0 },
    .{ 0, 0, 0 },
    .{ 0, 0, 0 },
};

pub const rotation_limit: Vector3 = .{ 0, 0, 100 };
pub const camera_forward: Vector3 = .{ 0, 1, 0 };
pub const velocity_pid = VelocityPid{
    .kp = .{ 4.0, 4.0, 4.0, 2.0, 2.0, 2.0 },
    .ki = .{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
    .kd = .{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
    .max_velocity = .{ 0.5, 0.5, 0.5, 0.6, 0.6, 0.6 },
};
pub const goal_dist_threshold: f64 = 1;
pub const thrustor_saturate: f64 = 5;
pub const ibvs_center_deadband: f32 = 0.05;
pub const target_ibvs_camera_vector = controller.Ibvs_vector{ .cx = 0, .cy = 0, .height = 0.9 };

/// Resets autonomy contexts and loads Hydrus tuning. Runtime IO fields stay with the runtime.
pub fn initAutonomy(
    control_ctx: *ControlContext,
    perception_ctx: *perception.PerceptionContext,
    planning_ctx: *planning.PlanningContext,
    mission_ctx: *mission.MissionContext,
    mission_exec: *mission.Executor,
) void {
    control_ctx.* = std.mem.zeroes(ControlContext);
    perception_ctx.* = std.mem.zeroes(perception.PerceptionContext);
    perception_ctx.estimated_attitude = .{ 0, 0, 0, 1 };
    planning_ctx.* = .{};
    mission_ctx.* = .{};
    mission_exec.* = .{};

    const control = control_ctx;
    control.camera_forward = camera_forward;
    control.target_orientation = .{ 0, 0, 0, 1 };
    control.goal_dist_threshold = goal_dist_threshold;
    control.thrustor_saturate = thrustor_saturate;
    control.ibvs_center_deadband = ibvs_center_deadband;
    control.target_ibvs_camera_vector = target_ibvs_camera_vector;
    control.velocity_pid = velocity_pid;
    control.rotation_limit = rotation_limit;
    control.odometry = odometry;
    control.ibvs_interaction = interaction;
    control.tam = tam;
    control.force_directions = comptime math.ThrustDirections.fromTamLinearForces(&tam) catch unreachable;
    control.moment_directions = comptime math.ThrustDirections.fromTamMoments(&tam) catch unreachable;
}
