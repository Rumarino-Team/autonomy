const context = @import("../../Context.zig");
const math = @import("../../math.zig");
const State = context.State;
const simulator_enabled = @import("build_options").simulator;
const SimulationWorld = if (simulator_enabled) @import("../../simulator/SimulationWorld.zig") else struct {};
const vio = @import("vio.zig");

pub const PerceptionContext = struct {
    persistent_yolo_objects_array: [context.max_objects]context.Object,
    seen_objects_len: u8,
    delta_time: f64,
    position_ok: context.AxisOk,
    attitude_ok: context.AxisOk,
    estimated_velocity: math.Vector3f,
    /// Body frame (gyro).
    estimated_angular_velocity: math.Vector3f,
    estimated_acceleration: math.Vector3f,
    estimated_attitude: math.Quaternionf,
    estimated_position: math.Vector3f,
    image_width: u32,
    image_height: u32,
    estimated_depth: f64,


    
    // DEPTH Estimation

};


var vio_state: vio.VioState = .{};

pub fn CalculateDepth(state: *State) void {
    _ = state;
    // IMPLEMENT ALL THE DEPTH CALCULATIONS Possiblities

    // First idea to implement: Gather the data of the zed stereocamera
    //  and calculate the disparity. References the following link
    //https://github.com/stereolabs/zed-open-capture.git
    //

    // The other main idea is to calculate this with respect of the
    //  Of a neural network which input was an RGB frame
}

pub fn CalculateVIO(state: *State) void {
    const convention: vio.AccelConvention = switch (context.Configuration.platform) {
        .LinuxSimulator, .SimFuzzing => .simulation,
        .LinuxJetson, .LinuxLaptop => .hardware,
    };
    const estimate = vio.update(
        &vio_state,
        state.sensor.rgb,
        state.sensor.imu,
        state.sensor.imu_ok,
        convention,
        state.perception.delta_time,
    );
    const perception = &state.perception;
    perception.delta_time = estimate.dt;
    perception.estimated_position = estimate.position;
    perception.estimated_attitude = estimate.attitude;
    perception.estimated_velocity = estimate.velocity;
    perception.estimated_angular_velocity = estimate.angular_velocity;
    perception.estimated_acceleration = estimate.acceleration;
    perception.position_ok = @splat(estimate.position_ok);
    perception.attitude_ok = @splat(estimate.attitude_ok);
    if (estimate.width != 0) perception.image_width = estimate.width;
    if (estimate.height != 0) perception.image_height = estimate.height;
    if (state.sensor.platform_data == .Simulation) {
        perception.estimated_depth = state.sensor.platform_data.Simulation.pressure_depth;
    }
}

pub fn RunYoloDetection(state: *State) void {
    _ = state;
}

pub fn CalculateClassicalSLAM(state: *State) void {
    _ = state;
}

/// Simulation stands in for perception: copies the simulated sensor sample's ground truth
/// (robot pose, rates, depth and camera detections) into the perception context.
/// Detections are kept by id, so `persistent_yolo_objects_array` only grows.
pub fn SimulatedGroundTruth(state: *State) void {
    const world = &state.simulator;
    const sim = &state.sensor.platform_data.Simulation;
    const truth = &sim.ground_truth;
    const perception = &state.perception;
    perception.delta_time = SimulationWorld.tickDuration(world);
    perception.position_ok = truth.position_ok;
    perception.attitude_ok = truth.attitude_ok;
    perception.estimated_position = truth.camera_pose.pos;
    perception.estimated_attitude = truth.camera_pose.quat;
    perception.estimated_velocity = SimulationWorld.fromAbi3(world.states[0].linear_vel);
    perception.estimated_angular_velocity = sim.gyro;
    perception.estimated_acceleration = sim.accel;
    perception.estimated_depth = sim.pressure_depth;
    perception.image_width = sim.image_width;
    perception.image_height = sim.image_height;
    for (truth.objects[0..truth.objects_len]) |object| {
        const len: usize = perception.seen_objects_len;
        const slot = for (perception.persistent_yolo_objects_array[0..len]) |*known| {
            if (known.id == object.id) break known;
        } else if (len < context.max_objects) blk: {
            perception.seen_objects_len += 1;
            break :blk &perception.persistent_yolo_objects_array[len];
        } else continue;
        slot.* = object;
    }
}

pub fn Perception(state: *State) !void {
    switch (context.Configuration.platform) {
        .LinuxJetson, .LinuxLaptop => {
            CalculateDepth(state);
            CalculateVIO(state);
            RunYoloDetection(state);
            CalculateClassicalSLAM(state); // Loop Closures and Graphs optimizations
        },
        .LinuxSimulator, .SimFuzzing => SimulatedGroundTruth(state),
    }
}
