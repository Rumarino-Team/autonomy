
const context = @import("Context.zig");
const bc = @import("BodyControl.zig");
const perception =  @import("Perception.zig");

const math = @import("math.zig");
const std = @import("std");
const zed_enabled = @import("build_options").zed_camera;
const zed = if (zed_enabled) @import("camera/ZedV4l2.zig") else @import("camera/ZedStub.zig");



const visualizer =  @import("visualizer/visualizer.zig");
const sensors  =  @import("sensors/sensors.zig");
const perception =  @import("perception/perception.zig");
const microcontroller =  @import("microcontroller/micro.zig");
const controller  =  @import("controller.zig");

pub const PlatformType =  enum(u8){
    Linux,
    Simulation,
};
const fscalar : type = f64;
const zero3: math.Vector3f = @splat(0);



// Initial Configuration 

const Configuration =  struct {
    current_platform: PlatformType,
    camera_device: []const u8 = "/dev/video0",
};





pub const State = struct {
    simulator: context.SimulationWorldContext, //TODO: We need to specialize this in Comptime
    visualizer: context.VisualizerContext, // TODO: We need to specialize this in Comptime 
    sensor: context.SensorContext,
    control: context.ControlContext,
    perception: context.PerceptionContext,
    mission: context.MissionContext,
    config: Configuration,
};




fn  control(state: *State) void {
    // Direct Control of the Thusters bypass Controller algoritms
    if(state.context.mission.mission_id == .thruster_control){
        state.control.thrusters = state.control.commanded_thrusters;
    }
    else{
        state.control.thrusters = controlUpdate(state);
    }
}

/// Updates the controller state and writes `control_ctx.thrusters`.
pub fn controlUpdate(state: *State) []f64 {

    // VisualCommand
    //VECTORIZATION OF THE DATA
    const desired: math.Quaternionf = .{ //TODO this is not a quaternion but is a f32 simd vector we need to change the type
        state.control.target_ibvs_camera_vector.cx,
        state.control.target_ibvs_camera_vector.cy,
        state.control.target_ibvs_camera_vector.height,
        0,
    };
    const measured: math.Quaternionf = .{ //TODO same thing
        state.control.current_ibvs_state.cx,
        state.control.current_ibvs_state.cy,
        state.control.current_ibvs_state.height,
        0,
    };
    const deadband: math.Quaternionf = .{ //TODO: Same Thing
        state.control.ibvs_center_deadband,
        state.control.ibvs_center_deadband,
        -1,
        0,
    };
    const err = desired - measured;
    const image_error = @select(f64, @abs(err) <= deadband, @as(f32, @splat(0)),err);
    //
    const mapped = math.mapInteraction(state.control.ibvs_interaction, image_error);

    //CONTINUE THE VISUAL COMMAND FUNCTION
    // IBVS body command from the interaction map: X Y Z roll pitch yaw
    const ibvs_translation: math.Vector3f = .{ mapped[0], mapped[1], mapped[2] };
    const ibvs_rotation: math.Vector3f = .{ mapped[3], mapped[4], mapped[5] };
    const ibvs_ok: context.AxisOk = @splat(state.perception.seen_objects_len > 0);

    // SLAM tracking error, body frame
    const world_to_body = math.quaternionConjugate(state.perception.estimated_attitude);
    const slam_translation = math.quaternionRotate(world_to_body, state.control.target_position - state.perception.estimated_position);
    const slam_rotation = math.quaternionToRotationVector(math.quaternionMul(world_to_body, state.control.target_orientation));
    const target_velocity_body = math.quaternionRotate(world_to_body, state.control.target_velocity);
    const estimated_velocity_body = math.quaternionRotate(world_to_body, state.perception.estimated_velocity);
    const position_ok = state.perception.position_ok;
    const attitude_ok = state.perception.attitude_ok;

    // Direct translation command
    const direct_ok: context.AxisOk = @splat(state.control.direct_controlled_translation != null);
    const direct_translation = state.control.direct_controlled_translation orelse zero3;

    // Greedy per-axis composition, highest priority first: direct > SLAM > IBVS > 0
    const translation = @select(f64, direct_ok, direct_translation,
        @select(f64, position_ok, slam_translation,
        @select(f64, ibvs_ok, ibvs_translation, zero3)));
    const rotation = @select(f64, attitude_ok, slam_rotation,
        @select(f64, ibvs_ok, ibvs_rotation, zero3));
    // SLAM axes have a measured velocity; direct and IBVS axes do not.
    const velocity_ok = @select(bool, direct_ok, @as(context.AxisOk, @splat(false)), position_ok);

    const thrust_direction = bc.ThrustDirections.fromTamLinearForces(&state.control.tam) catch unreachable;
    const moments = bc.ThrustDirections.fromTamMoments(&state.control.tam) catch unreachable;
    const odom = state.control.odometry;
    const vel = state.control.velocity_pid;
    // Zero on the first frame: no integral, no derivative.
    const dt = state.perception.delta_time;
    const dt_v: math.Vector3f = @splat(if (dt > 0) dt else 0);
    const linear_lanes = [3]i32{ 0, 1, 2 };
    const angular_lanes = [3]i32{ 3, 4, 5 };

    // Translation. Axes with a measured velocity run the cascade: odometry.kp turns position error into a
    // velocity setpoint around target_velocity, and velocity_pid turns the velocity error into force.
    // Axes without one keep the position PID straight to force. Integrals only accumulate what the thrusters can produce.
    state.control.force_error = translation;
    const translation_pid_result: math.Vector3f = blk: {
        const position_kp = @shuffle(f64, odom.kp, undefined, linear_lanes);
        const position_ki = @shuffle(f64, odom.ki, undefined, linear_lanes);
        const position_kd = @shuffle(f64, odom.kd, undefined, linear_lanes);
        const velocity_kp = @shuffle(f64, vel.kp, undefined, linear_lanes);
        const velocity_ki = @shuffle(f64, vel.ki, undefined, linear_lanes);
        const velocity_kd = @shuffle(f64, vel.kd, undefined, linear_lanes);
        const max_velocity = @shuffle(f64, vel.max_velocity, undefined, linear_lanes);

        // Cascade
        const velocity_setpoint = @max(@min(target_velocity_body + position_kp * translation, max_velocity), -max_velocity);
        const velocity_error = @select(f64, velocity_ok, velocity_setpoint - estimated_velocity_body, zero3);
        const velocity_prev = @shuffle(f64, state.control.velocity_prev_err, undefined, linear_lanes);
        const velocity_sum = @select(f64, velocity_ok,
            @shuffle(f64, state.control.velocity_sum_err, undefined, linear_lanes) + thrust_direction.alongThrust(velocity_error) * dt_v,
            zero3);
        const velocity_rate: math.Vector3f = if (dt > 0) (velocity_error - velocity_prev) / dt_v else zero3;
        const cascade_force = velocity_kp * velocity_error + velocity_ki * velocity_sum + velocity_kd * velocity_rate;

        // Position PID for axes without velocity
        const position_prev = @shuffle(f64, state.control.pose_prev_err, undefined, linear_lanes);
        const position_sum = @select(f64, velocity_ok,
            zero3,
            @shuffle(f64, state.control.pose_sum_err, undefined, linear_lanes) + thrust_direction.alongThrust(translation) * dt_v);
        const position_rate: math.Vector3f = if (dt > 0) (translation - position_prev) / dt_v else zero3;
        const position_force = position_kp * translation + position_ki * position_sum + position_kd * position_rate;

        var pose_sum_err: [context.DOF6]f64 = state.control.pose_sum_err;
        var pose_prev_err: [context.DOF6]f64 = state.control.pose_prev_err;
        var velocity_sum_err: [context.DOF6]f64 = state.control.velocity_sum_err;
        var velocity_prev_err: [context.DOF6]f64 = state.control.velocity_prev_err;
        pose_sum_err[0..3].* = position_sum;
        pose_prev_err[0..3].* = translation;
        velocity_sum_err[0..3].* = velocity_sum;
        velocity_prev_err[0..3].* = velocity_error;
        state.control.pose_sum_err = pose_sum_err;
        state.control.pose_prev_err = pose_prev_err;
        state.control.velocity_sum_err = velocity_sum_err;
        state.control.velocity_prev_err = velocity_prev_err;

        break :blk @select(f64, velocity_ok, cascade_force, position_force);
    };

    // coverForce reshapes the PID force and asks for a tilt when a component has no thruster.
    const coverage = bc.coverForce(
        thrust_direction,
        moments,
        translation_pid_result,
        state.control.rotation_limit,
        state.control.camera_forward,
    );
    const desired_tilt: math.Vector3f = if (coverage.tilt) |tilt|
        tilt.axis * @as(math.Vector3f, @splat(tilt.angle))
    else
        zero3;

    // Slew tilt_correction at 0.8 rad/s so the attitude loop does not see a step. No dt means hold.
    if (dt > 0) {
        const tilt_step = 0.8 * dt;
        const tilt_delta = desired_tilt - state.control.tilt_correction;
        const tilt_delta_len = math.length3f(tilt_delta);
        state.control.tilt_correction = if (tilt_delta_len <= tilt_step or tilt_delta_len <= 1e-6)
            desired_tilt
        else
            state.control.tilt_correction + tilt_delta * @as(math.Vector3f, @splat(tilt_step / tilt_delta_len));
    }

    // Compose the slewed tilt onto the attitude error: q_err' = q_err * q_tilt, both body frame.
    const rotation_ok = @select(bool, attitude_ok, attitude_ok, ibvs_ok);
    var attitude_error = rotation;
    const tilt_len = math.length3f(state.control.tilt_correction);
    if (tilt_len > 1e-4) {
        const tilt_q = bc.forwardRotation(state.control.tilt_correction, tilt_len) catch bc.identity;
        const rotation_len = math.length3f(rotation);
        const error_q = if (rotation_len > 1e-9)
            bc.forwardRotation(rotation, rotation_len) catch bc.identity
        else
            bc.identity;
        attitude_error = math.quaternionToRotationVector(math.quaternionMul(error_q, tilt_q));
    }
    attitude_error = @select(f64, rotation_ok, attitude_error, zero3);

    // Drop Fx and Fy when the attitude error is past the rotation gate. Keep Fz.
    var force = thrust_direction.alongThrust(coverage.force);
    if (math.length3f(attitude_error) > odom.rotation_gate) {
        force[0] = 0;
        force[1] = 0;
    }//TODO : WE WILL NEED TO DELETE THIS WHEN WE IMPLEMENT THE PATH FOLLOWING TRAJECTORY based on BodyCommands

    // Attitude cascade. odometry.kp turns attitude error into an angular-rate setpoint around
    // target_angular_velocity; velocity_pid turns the rate error into torque. The gyro always
    // measures rate, so the inner loop runs on every axis and still damps axes without attitude.
    const rotation_command: math.Vector3f = blk: {
        const attitude_kp = @shuffle(f64, odom.kp, undefined, angular_lanes);
        const rate_kp = @shuffle(f64, vel.kp, undefined, angular_lanes);
        const rate_ki = @shuffle(f64, vel.ki, undefined, angular_lanes);
        const rate_kd = @shuffle(f64, vel.kd, undefined, angular_lanes);
        const max_rate = @shuffle(f64, vel.max_velocity, undefined, angular_lanes);

        const rate_setpoint = @max(@min(state.control.target_angular_velocity + attitude_kp * attitude_error, max_rate), -max_rate);
        const rate_error = rate_setpoint - state.perception.estimated_angular_velocity;
        const rate_prev = @shuffle(f64, state.control.velocity_prev_err, undefined, angular_lanes);
        const rate_sum = @shuffle(f64, state.control.velocity_sum_err, undefined, angular_lanes) + moments.alongThrust(rate_error) * dt_v;
        const rate_rate: math.Vector3f = if (dt > 0) (rate_error - rate_prev) / dt_v else zero3;

        var pose_sum_err: [context.DOF6]f64 = state.control.pose_sum_err;
        var pose_prev_err: [context.DOF6]f64 = state.control.pose_prev_err;
        var velocity_sum_err: [context.DOF6]f64 = state.control.velocity_sum_err;
        var velocity_prev_err: [context.DOF6]f64 = state.control.velocity_prev_err;
        pose_sum_err[3..6].* = zero3;
        pose_prev_err[3..6].* = attitude_error;
        velocity_sum_err[3..6].* = rate_sum;
        velocity_prev_err[3..6].* = rate_error;
        state.control.pose_sum_err = pose_sum_err;
        state.control.pose_prev_err = pose_prev_err;
        state.control.velocity_sum_err = velocity_sum_err;
        state.control.velocity_prev_err = velocity_prev_err;

        break :blk rate_kp * rate_error + rate_ki * rate_sum + rate_kd * rate_rate;
    };

    // Body wrench to thrusters: each TAM row dots with the wrench, then saturates and scales.
    const wrench: math.Vector6f = .{
        force[0],            force[1],            force[2],
        rotation_command[0], rotation_command[1], rotation_command[2],
    };
    return math.tamToThrusters(&state.control.tam, wrench, state.control.thrustor_saturate, 5.0, &state.control.thrusters);
}   



pub fn ReceiveSensor(state: *State) !void{
    switch(state.sensor.platform_data)  {
        .Linux => |*v4l2| try captureV4l2Frame(&state.sensor, v4l2),
        .Simulation => {},
    }
}

/// Points `sensor.rgb` at the newest driver buffer without copying it.
pub fn  captureV4l2Frame(sensor: *context.SensorContext, v4l2: *context.V4l2Data) !void{
    if (v4l2.held_index) |index| {
        v4l2.held_index = null;
        try zed.enqueue(v4l2.fd, index);
    }

    const buf = try zed.dequeueLatest(v4l2.fd);
    errdefer zed.enqueue(v4l2.fd, buf.index) catch {};
    if (buf.index >= v4l2.buffer_len) return error.V4l2BadBufferIndex;
    if (buf.bytesused < @as(usize, v4l2.stride) * v4l2.height) return error.V4l2ShortFrame;

    v4l2.held_index = buf.index;
    sensor.rgb = .{
        .data = v4l2.buffers[buf.index][0..buf.bytesused],
        .width = v4l2.width,
        .height = v4l2.height,
        .stride = v4l2.stride,
        .format = .yuyv,
        .timestamp_ns = zed.timestampNs(&buf),
        .sequence = buf.sequence,
    };
}

fn openV4l2(sensor: *context.SensorContext, device_path: []const u8) !void {
    const device = try zed.ZedV4l2.open(device_path);
    var v4l2: context.V4l2Data = .{
        .fd = device.fd,
        .width = device.width,
        .height = device.height,
        .stride = device.stride,
        .buffers = undefined,
        .buffer_len = device.buffers_len,
        .streaming = device.streaming,
        .held_index = null,
    };
    @memcpy(v4l2.buffers[0..device.buffers_len], device.buffers[0..device.buffers_len]);
    sensor.platform_data = .{ .Linux = v4l2 };
}






pub fn Perception(state: *State) !void{
    perception.CalculateDepth();
    perception.CalculateVIO();
    perception.RunYoloDetection();
    perception.CalculateClassicalSLAM(); // Loop Closures and Graphs optimizations    
}


pub fn LocalPlanning(state: *State) void{

    // Planning depends on the map representation
    // I have the following ideas:

    // The main data we should always saved for planning
    // is a buffer of the source of truth data that we are going 
    //  to save our maps or have a hierarchy cache system
    
    
    generateWaypoints(depth,&candidates);

    generateCandidateEdges(candidates,&edges);

    generateCollisionQueries(edges,&queries);
    spatial.queryBatch(queries,&results,execution_policy);
    searchPath(candidates,edges,results);



}


pub fn MicroController(state: *State) !void{
    switch (state.config.current_platform) {
        .Linux => {},
        .Simulation => {}
    }

}



pub fn Networking(state: *State) !void {
    switch (state.config.current_platform) {
        .Linux => {
            PollData(); // TODO: implement Networking IO system calls 
            SendData();
        },
        .Simulation =>{
            SimulatedPollData();
            SimulatedSendData();
        }
    }
}


pub fn Visualize(state: *State) !void {
    if(rendering_enabled){
        // Visualizer.tick() 
    }
}




pub fn init(state: *State) !void{
    // TODO: INIT the State Structs Specially Configuration should happen here
    switch (state.config.current_platform) {
        .Linux => try openV4l2(&state.sensor, state.config.camera_device),
        .Simulation => state.sensor.platform_data = .{ .Simulation = .{} },
    }
}

pub fn deinit(state: *State) void {
    switch (state.sensor.platform_data) {
        .Linux => |*v4l2| zed.close(v4l2.fd, v4l2.buffers[0..v4l2.buffer_len], v4l2.streaming),
        .Simulation => {},
    }
}


pub fn SimulationWorldTick(state: *State) !void{

    // Functions from old implementation TODO: We need to port it to the new code
    // There is no Frame abstractions in this code.

    // pub fn nextFrame(self: *Session, out: *Auv.Frame) !void {
    // try self.advanceSimulation();
    // var sample: Camera.Sample = .{};
    // try self.fillCameraSample(&sample);
    // const ComputerVision = @import("../ComputerVision.zig");
    // var cv = try ComputerVision.State.init(self.scene.allocator);
    // defer cv.deinit();
    // try cv.update(&sample, out);
    for (state.simulator.) |force| forces.evaluate(force, self) catch |err| {
        std.log.warn("simulator step failed: {s}", .{@errorName(err)});
            self.failed = true;
            return error.SimulationFailed;
        };




}


pub fn tick( state: *State) !void{
    try SimulationWorldTick(state);
    try ReceiveSensor(state);
    try Perception(state);
    try LocalPlanning(state);
    try control(state);
    try MicroController(state);    // TODO: Send data through UART to Motors
    try Networking(state);  // TODO: Networking Interactions  Send and receive data.            
    try Visualize(state);  // Optional Render GUI (state);

}


pub fn tick_core2(state: *State)void {

    //  The idea of this is to have another routine for 
    // Another core. Implementing a ThreadPool that is a assigned to the number
    //  of Physical Workers Cores in the CPU

    //  We can coordinate and syncronize work between ticks. 
    //  Ideally we should have have a double buffer swap buffer approach for data syncronization


    // Also We should try to not put importants things in  here.
    //  I'm expecting to run in parallel otehr computer Vision things only


    // Before putting things in another threads you have to submit a 
    //  diagram that explains  sequence diagram and Scheduling diagram of the algorithms
    //  it has to be documented that the algorithm is actually parallel
    //  and bring performance improvements into the system.

}
