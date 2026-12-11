const std = @import("std");
const math = @import("math.zig");

/// Perception types shared by the runtime, missions, and visualizer.
/// Object class ids match [include/object_classes.h](include/object_classes.h).
pub const c = struct {
    pub const AUV_FRAME_MAX_OBJECTS = 128;
    pub const AUV_COCO_PERSON = 0;
    pub const AUV_COCO_BOTTLE = 39;
    pub const AUV_COCO_TOOTHBRUSH = 79;
    pub const AUV_COCO_COUNT = 80;
    pub const AUV_ROBOSUB_GATE = 0;
    pub const AUV_ROBOSUB_MARKER = 1;
    pub const AUV_ROBOSUB_GATE_OPENING = 2;
};

pub const Object = struct {
    bbox: math.BoundingBox,
    id: u32,
    cls: u8,
};

pub const Point2u = struct {
    x: u32,
    y: u32,
};

pub const Object2d = struct {
    top_left: Point2u,
    bottom_right: Point2u,
    id: u32,
    cls: u8,
};

/// One flag per axis. False means that component of the pose must not be used.
pub const AxisOk = struct {
    x: bool,
    y: bool,
    z: bool,
};

pub const FrameError = struct {
    pub const none: u32 = 0;
    pub const sensor: u32 = 2;
    pub const end_of_stream: u32 = 3;
    pub const not_initialized: u32 = 4;
    pub const timeout: u32 = 5;
    pub const initialization: u32 = 6;

    code: u32 = none,
    message: [256]u8 = @splat(0),
};

const default_pose = math.Pose{ .pos = @splat(0), .quat = .{ 0, 0, 0, 1 } };
const default_bbox = math.BoundingBox{ .pose = default_pose, .size = @splat(0) };
const default_object = Object{ .bbox = default_bbox, .id = 0, .cls = 0 };
const default_point = Point2u{ .x = 0, .y = 0 };
const default_object2d = Object2d{ .top_left = default_point, .bottom_right = default_point, .id = 0, .cls = 0 };
const default_axis_ok = AxisOk{ .x = false, .y = false, .z = false };

/// Fused perception output consumed by control and telemetry.
pub const Frame = struct {
    pub const max_objects = c.AUV_FRAME_MAX_OBJECTS;

    objects: [max_objects]Object = @splat(default_object),
    objects_len: u8 = 0,
    camera_pose: math.Pose = default_pose,
    timestamp: u64 = 0,
    position_ok: AxisOk = default_axis_ok,
    attitude_ok: AxisOk = default_axis_ok,
    accel: math.Vector3f = @splat(0),
    gyro: math.Vector3f = @splat(0),
    imu_quat: math.Quaternionf = .{ 0, 0, 0, 1 },
    objects2d: [max_objects]Object2d = @splat(default_object2d),
    objects2d_len: u8 = 0,
    image_width: u32 = 0,
    image_height: u32 = 0,
    pressure_depth: f64 = 0,
    pressure_depth_ok: bool = false,
    frame_error: FrameError = .{},
};