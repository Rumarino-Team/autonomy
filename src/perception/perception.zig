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

/// Simulation stands in for perception: copies the simulator's ground truth
/// (robot pose, rates, depth and camera detections) into the perception context.
/// Detections are kept by id, so `persistent_yolo_objects_array` only grows.
pub fn SimulatedGroundTruth(state: *State) void {
    const world = &state.simulator;
    const obs = world.observation;
    const perception = &state.perception;
    perception.delta_time = SimulationWorld.tickDuration(world);
    perception.position_ok = .{ obs.position_axes & 1 != 0, obs.position_axes & 2 != 0, obs.position_axes & 4 != 0 };
    perception.attitude_ok = .{ obs.attitude_axes & 1 != 0, obs.attitude_axes & 2 != 0, obs.attitude_axes & 4 != 0 };
    perception.estimated_position = obs.body.pos;
    perception.estimated_attitude = obs.body.quat;
    perception.estimated_velocity = SimulationWorld.fromAbi3(world.states[0].linear_vel);
    perception.estimated_angular_velocity = obs.gyro;
    perception.estimated_acceleration = obs.accel;
    perception.estimated_depth = obs.depth;
    perception.image_width = obs.image_width;
    perception.image_height = obs.image_height;
    for (obs.objects) |detection| {
        if (detection.cls > 255) continue;
        const object: context.Object = .{
            .bbox = .{ .pose = detection.pose, .size = detection.size },
            .top_left = .{ .x = detection.x0, .y = detection.y0 },
            .bottom_right = .{ .x = detection.x1, .y = detection.y1 },
            .id = detection.id,
            .cls = @intCast(detection.cls),
        };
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
    switch (state.config.current_platform) {
        .Linux => {
            CalculateDepth(state);
            CalculateVIO(state);
            RunYoloDetection(state);
            CalculateClassicalSLAM(state); // Loop Closures and Graphs optimizations
        },
        .Simulation => SimulatedGroundTruth(state),
    }
}
