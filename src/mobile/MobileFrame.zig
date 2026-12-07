//! Observations used by the rover waypoint controller.
//! Sample times share the monotonic nanosecond clock passed to the controller.
const std = @import("std");

pub const Detection = struct {
    class_id: u8 = 255,
    confidence: f32 = 0,
    /// Normalized RGB image coordinates: left, top, right, bottom.
    box: [4]f32 = .{ 0, 0, 0, 0 },
    pub fn validBox(self: Detection) bool {
        for (self.box) |v| if (!std.math.isFinite(v) or v < 0 or v > 1) return false;
        return self.box[2] > self.box[0] and self.box[3] > self.box[1];
    }

};

pub const VlmReply = struct {
    seq: u32 = 0,
    label: [48]u8 = @splat(0),
    label_len: u8 = 0,
    text: [180]u8 = @splat(0),
    text_len: u8 = 0,

    pub fn set(self: *VlmReply, seq: u32, label_text: []const u8, body: []const u8) void {
        self.* = .{ .seq = seq };
        const ln = @min(label_text.len, self.label.len);
        @memcpy(self.label[0..ln], label_text[0..ln]);
        self.label_len = @intCast(ln);
        const tn = @min(body.len, self.text.len);
        for (body[0..tn], 0..) |byte, i| self.text[i] = if (byte < 0x20) ' ' else byte;
        self.text_len = @intCast(tn);
    }

    pub fn jsonStringify(self: VlmReply, jw: anytype) !void {
        try jw.beginObject();
        try jw.objectField("seq");
        try jw.write(self.seq);
        try jw.objectField("label");
        try jw.write(self.label[0..self.label_len]);
        try jw.objectField("text");
        try jw.write(self.text[0..self.text_len]);
        try jw.endObject();
    }

    pub fn jsonParse(allocator: std.mem.Allocator, source: anytype, options: std.json.ParseOptions) !VlmReply {
        const parsed = try std.json.innerParse(struct {
            seq: u32 = 0,
            label: []const u8 = "",
            text: []const u8 = "",
        }, allocator, source, options);
        var out: VlmReply = .{};
        out.set(parsed.seq, parsed.label, parsed.text);
        return out;
    }
};

pub const DetectionFrame = struct {
    session: u64 = 0,
    seq: u64 = 0,
    sampled_at_ns: u64 = 0,
    /// VLM square proposal with per-frame histogram tracking; image-space follow in Zig.
    color_track_mode: bool = false,
    /// Frozen model square (LTRB 0–1); shown in the viewer until follow starts.
    vlm_box: [4]f32 = .{ 0, 0, 0, 0 },
    items: [24]Detection = @splat(.{}),
    vlm: VlmReply = .{},

    pub fn validNormBox(box: [4]f32) bool {
        const det = Detection{ .box = box };
        return det.validBox();
    }
};

/// Diagnostic sensor-relative LD19 display bins, clockwise from sensor zero.
/// Zero means no return. Never use these downsampled bins to clear a path.
pub const LidarScan = struct {
    session: u64 = 0,
    seq: u64 = 0,
    sampled_at_ns: u64 = 0,
    ranges_mm: [90]u16 = @splat(0),
};

pub const VisionClearance = struct {
    sampled_at_ns: u64 = 0,
    clear: bool = false,
    /// Rectangle in rover coordinates: near X, far X, half width.
    envelope: [3]f32 = .{ 0, 0, 0 },
    /// Rectangle in rover coordinates: rear X, front X, half width.
    body: [3]f32 = .{ 0, 0, 0 },
    coverage: bool = true,
    obstacle: bool = false,
    /// The checked region includes points closer than the depth sensor's configured minimum.
    near_blind: bool = false,
    /// Chassis geometry used to compute the envelope.
    wheelbase_m: f32 = 0,
    steering_limit_rad: f32 = 0,

    pub fn valid(self: VisionClearance) bool {
        for (self.envelope) |v| if (!std.math.isFinite(v)) return false;
        return self.envelope[0] >= 0 and self.envelope[1] > self.envelope[0] and self.envelope[2] > 0;
    }

    pub fn matchesChassis(self: VisionClearance, wheelbase_m: f64, steering_limit_rad: f64) bool {
        return std.math.isFinite(self.wheelbase_m) and std.math.isFinite(self.steering_limit_rad) and
            @abs(@as(f64, self.wheelbase_m) - wheelbase_m) <= 1e-6 and
            @as(f64, self.steering_limit_rad) + 1e-6 >= steering_limit_rad;
    }
};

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
detections: ?DetectionFrame = null,
vision_clearance: ?VisionClearance = null,
lidar: ?LidarScan = null,
/// Monotonic clock used by the runtime for this sample. Stdin JSON may omit it.
timestamp: u64 = 0,
