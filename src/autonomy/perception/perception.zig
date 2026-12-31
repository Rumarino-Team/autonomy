const context = @import("../../Context.zig");
const math = @import("../../math.zig");
const sensors = @import("../../sensors.zig");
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

pub fn CalculateDepth(perception: *PerceptionContext) void {
    _ = perception;
    // IMPLEMENT ALL THE DEPTH CALCULATIONS Possiblities

    // First idea to implement: Gather the data of the zed stereocamera
    //  and calculate the disparity. References the following link
    //https://github.com/stereolabs/zed-open-capture.git
    //

    // The other main idea is to calculate this with respect of the
    //  Of a neural network which input was an RGB frame
}

pub fn CalculateVIO(
    perception: *PerceptionContext,
    rgb: sensors.ImageFrame,
    imu: sensors.ImuSample,
    imu_ok: bool,
) void {
    const estimate = vio.update(
        &vio_state,
        rgb,
        imu,
        imu_ok,
        .hardware,
        perception.delta_time,
    );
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
}

pub fn RunYoloDetection(perception: *PerceptionContext) void {
    _ = perception;
}

pub fn CalculateClassicalSLAM(perception: *PerceptionContext) void {
    _ = perception;
}

/// Simulation stands in for perception: copies the simulated sensor sample's ground truth
/// (robot pose, rates, depth and camera detections) into the perception context.
/// Detections are kept by id, so `persistent_yolo_objects_array` only grows.
pub fn SimulatedGroundTruth(perception: *PerceptionContext, sim: anytype) void {
    const truth = &sim.ground_truth;
    perception.delta_time = sim.tick_duration;
    perception.position_ok = truth.position_ok;
    perception.attitude_ok = truth.attitude_ok;
    perception.estimated_position = truth.camera_pose.pos;
    perception.estimated_attitude = truth.camera_pose.quat;
    perception.estimated_velocity = sim.linear_velocity;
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

pub fn Perception(
    perception: *PerceptionContext,
    sensor: anytype,
    comptime kind: context.RuntimeKind,
) !void {
    switch (kind) {
        .linux, .replay => {
            CalculateDepth(perception);
            CalculateVIO(perception, sensor.rgb, sensor.imu, sensor.imu_ok);
            RunYoloDetection(perception);
            CalculateClassicalSLAM(perception); // Loop Closures and Graphs optimizations
        },
        .simulation => SimulatedGroundTruth(perception, &sensor.data),
    }
}
