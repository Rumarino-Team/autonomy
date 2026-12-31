const math = @import("math.zig");

pub const Vector3 = math.Vector3f; // Position and rotation
pub const Vector2 = math.Vector2f; // 2d image points
pub const Vector4 = math.Quaternionf; // Quaternions
pub const Vector6 = math.Vector6f; // Odometry pose

pub const DOF6 = 6;
pub const DOF3 = 3;
pub const IBVSDOF = 3;
pub const max_objects = 64;

pub const mission_hz: usize = 30;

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

/// Host runtimes that execute the autonomy stack. MCU firmware is a separate binary.
pub const RuntimeKind = enum {
    linux,
    simulation,
    replay,
};


pub const EventKind = enum(u8){
    //Runtime Events
    runtime_start,
    runtime_stop,
    tick_begin,
    tick_end,
    deadline_missed,

    //Sensors Events
    camera_received,
    imu_received,
};

pub const PayloadID = u64;
pub const Payload = union(enum){
    none,
    inline_data : []const u8,
    reference: PayloadID
};

pub const Event = struct{
    id: u64,
    timestamp_ns: u64,
    frame: u64,
    kind: EventKind,
    payload: Payload
};