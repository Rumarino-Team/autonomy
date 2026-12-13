const context = @import("../Context.zig");
const State = context.State;
const SimulationWorld = @import("../simulator/SimulationWorld.zig");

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
    _ = state;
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
        .Linux => {
            CalculateDepth(state);
            CalculateVIO(state);
            RunYoloDetection(state);
            CalculateClassicalSLAM(state); // Loop Closures and Graphs optimizations
        },
        .Simulation => SimulatedGroundTruth(state),
    }
}
