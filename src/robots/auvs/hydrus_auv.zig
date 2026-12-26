const std =  @import("std");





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
    state.mission_runner = .{};
    state.mission_exec = .{};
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



