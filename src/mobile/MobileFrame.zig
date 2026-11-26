//! Observations used by the rover waypoint controller.
//! Sample times share the monotonic nanosecond clock passed to the controller.

pub const Pose = struct {
    /// Rear-axle midpoint in the waypoint's odometry frame.
    x_m: f64,
    y_m: f64,
    /// Zero faces +X, with positive angles turning toward +Y.
    yaw_rad: f64,
    sampled_at_ns: u64,
};

pub const Clearance = struct {
    /// True when the sensor backend has cleared forward motion for the controller.
    clear: bool,
    sampled_at_ns: u64,
};

pose: ?Pose = null,
clearance: ?Clearance = null,
/// Monotonic clock used by the runtime for this sample. Stdin JSON may omit it.
timestamp: u64 = 0,
