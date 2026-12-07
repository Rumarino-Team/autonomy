//! Image-space color tracking for the MentorPi rover.
const std = @import("std");
const Frame = @import("MobileFrame.zig");

pub const detection_age = 650 * std.time.ns_per_ms;
const loss_timeout: u64 = 5 * std.time.ns_per_s;
const color_close_area: f32 = 0.18;
pub const color_min_confidence: f32 = 0.12;

pub const AxisPid = struct {
    kp: f32 = 0,
    ki: f32 = 0,
    kd: f32 = 0,
};

/// Live-adjustable color-follow control (steering PID + per-wheel trim).
pub const FollowTune = struct {
    steering: AxisPid = .{ .kp = 2.4, .ki = 0, .kd = 0 },
    left: AxisPid = .{},
    right: AxisPid = .{},
    speed_mps: f32 = 0.06,
    max_curvature: f32 = 1.8,

    pub fn clamp(self: FollowTune) FollowTune {
        return .{
            .steering = .{
                .kp = std.math.clamp(self.steering.kp, 0, 8),
                .ki = std.math.clamp(self.steering.ki, -3, 3),
                .kd = std.math.clamp(self.steering.kd, -3, 3),
            },
            .left = .{
                .kp = std.math.clamp(self.left.kp, -2, 2),
                .ki = std.math.clamp(self.left.ki, -2, 2),
                .kd = std.math.clamp(self.left.kd, -2, 2),
            },
            .right = .{
                .kp = std.math.clamp(self.right.kp, -2, 2),
                .ki = std.math.clamp(self.right.ki, -2, 2),
                .kd = std.math.clamp(self.right.kd, -2, 2),
            },
            .speed_mps = std.math.clamp(self.speed_mps, 0.02, 0.2),
            .max_curvature = std.math.clamp(self.max_curvature, 0.3, 3),
        };
    }

    pub fn eql(a: FollowTune, b: FollowTune) bool {
        return axisEql(a.steering, b.steering) and axisEql(a.left, b.left) and axisEql(a.right, b.right) and
            @abs(a.speed_mps - b.speed_mps) <= 1e-4 and @abs(a.max_curvature - b.max_curvature) <= 1e-4;
    }
};

fn axisEql(a: AxisPid, b: AxisPid) bool {
    return @abs(a.kp - b.kp) <= 1e-4 and @abs(a.ki - b.ki) <= 1e-4 and @abs(a.kd - b.kd) <= 1e-4;
}

pub const State = enum(u8) { idle, acquiring, following, holding, target_lost, stale, failed, canceled };
pub const StartDoc = struct { start_follow: bool = true };
pub const CancelDoc = struct { cancel_follow: bool = true };
pub const Status = struct {
    active: bool = false,
    state: State = .idle,
    target_valid: bool = false,
    target: Frame.Detection = .{},
    remembered: bool = false,
    last_seen_ns: u64 = 0,
    target_session: u64 = 0,
    curvature: f64 = 0,
    wheel_rps: [2]f32 = .{ 0, 0 },
};
pub const Demand = struct {
    curvature: f64,
    speed_mps: f64,
    left_scale: f64 = 1,
    right_scale: f64 = 1,
};

pub fn fresh(sample: u64, now: u64, age: u64) bool {
    return sample != 0 and sample <= now and now - sample <= age;
}

pub const Tracker = struct {
    status: Status = .{},
    session: u64 = 0,
    seq: u64 = 0,
    confirmed: u8 = 0,
    locked_once: bool = false,
    last_seen: u64 = 0,
    tune: FollowTune = .{},
    steer_integral: f64 = 0,
    left_integral: f64 = 0,
    right_integral: f64 = 0,
    prev_centroid_error: f64 = 0,
    prev_centroid_ns: u64 = 0,

    pub fn setTune(self: *Tracker, tune: FollowTune) void {
        const next = tune.clamp();
        if (!FollowTune.eql(self.tune, next)) {
            self.tune = next;
            self.resetPidState();
        }
    }

    fn resetPidState(self: *Tracker) void {
        self.steer_integral = 0;
        self.left_integral = 0;
        self.right_integral = 0;
        self.prev_centroid_error = 0;
        self.prev_centroid_ns = 0;
    }

    pub fn start(self: *Tracker, now: u64) void {
        const tune = self.tune;
        self.* = .{ .status = .{ .active = true, .state = .acquiring }, .last_seen = now, .tune = tune };
        self.resetPidState();
    }

    pub fn cancel(self: *Tracker) void {
        if (!self.status.active) return;
        self.status = .{ .state = .canceled };
    }

    pub fn update(self: *Tracker, frame: Frame) ?Demand {
        self.status.curvature = 0;
        self.status.wheel_rps = .{ 0, 0 };
        if (!self.status.active) return null;
        const now = frame.timestamp;
        const batch = frame.detections orelse {
            self.status.state = .stale;
            return null;
        };
        if (!batch.color_track_mode) {
            self.status.state = .stale;
            return null;
        }
        return self.updateColorTrack(batch, now);
    }

    fn updateColorTrack(self: *Tracker, batch: Frame.DetectionFrame, now: u64) ?Demand {
        self.status.target_valid = false;
        if (!fresh(batch.sampled_at_ns, now, detection_age) or batch.session == 0 or batch.seq == 0) {
            self.status.state = .stale;
            return null;
        }
        const target = batch.items[0];
        if (!target.validBox() or target.confidence < color_min_confidence) {
            if (now -| self.last_seen >= loss_timeout) {
                self.status.active = false;
                self.status.state = .failed;
            } else self.status.state = if (self.locked_once) .target_lost else .acquiring;
            return null;
        }
        if (self.session != batch.session or self.seq != batch.seq) {
            if (self.session != 0 and self.session != batch.session) self.confirmed = 0;
            self.session = batch.session;
            self.seq = batch.seq;
            self.confirmed = @min(self.confirmed + 1, 2);
        }
        self.status.target = target;
        self.status.target_valid = self.confirmed >= 2;
        if (!self.status.target_valid) {
            self.status.state = .acquiring;
            return null;
        }
        self.status.target_session = batch.session;
        self.status.last_seen_ns = batch.sampled_at_ns;
        self.status.remembered = true;
        self.last_seen = batch.sampled_at_ns;
        self.locked_once = true;

        const width = target.box[2] - target.box[0];
        const height = target.box[3] - target.box[1];
        const area = width * height;
        if (area >= color_close_area) {
            self.status.state = .holding;
            return null;
        }

        const cx = (target.box[0] + target.box[2]) * 0.5;
        const e: f64 = @floatCast(cx - 0.5);
        const t = self.tune;
        var dt: f64 = 0.05;
        if (self.prev_centroid_ns != 0 and now > self.prev_centroid_ns) {
            dt = @as(f64, @floatFromInt(now - self.prev_centroid_ns)) * 1e-9;
            dt = std.math.clamp(dt, 0.01, 0.25);
        }
        const derivative = if (self.prev_centroid_ns != 0) (e - self.prev_centroid_error) / dt else 0;
        self.steer_integral = std.math.clamp(self.steer_integral + e * dt, -0.8, 0.8);
        self.left_integral = std.math.clamp(self.left_integral + e * dt, -0.8, 0.8);
        self.right_integral = std.math.clamp(self.right_integral + e * dt, -0.8, 0.8);
        self.prev_centroid_error = e;
        self.prev_centroid_ns = now;

        const steer = @as(f64, t.steering.kp) * e +
            @as(f64, t.steering.ki) * self.steer_integral +
            @as(f64, t.steering.kd) * derivative;
        const max_k = @as(f64, t.max_curvature);
        const curvature = std.math.clamp(steer, -max_k, max_k);

        const left_trim = @as(f64, t.left.kp) * e + @as(f64, t.left.ki) * self.left_integral + @as(f64, t.left.kd) * derivative;
        const right_trim = @as(f64, t.right.kp) * e + @as(f64, t.right.ki) * self.right_integral + @as(f64, t.right.kd) * derivative;
        const left_scale = std.math.clamp(1 + left_trim, 0.25, 2);
        const right_scale = std.math.clamp(1 - right_trim, 0.25, 2);

        self.status.state = .following;
        return .{
            .curvature = curvature,
            .speed_mps = @floatCast(t.speed_mps),
            .left_scale = left_scale,
            .right_scale = right_scale,
        };
    }
};

test "color track steers toward image centroid and holds when blob is large" {
    var tracker: Tracker = .{};
    const now: u64 = 2 * std.time.ns_per_s;
    tracker.start(now);
    var batch: Frame.DetectionFrame = .{
        .session = 3,
        .seq = 1,
        .sampled_at_ns = now,
        .color_track_mode = true,
    };
    batch.items[0] = .{
        .confidence = 0.4,
        .box = .{ 0.55, 0.3, 0.75, 0.7 },
    };
    try std.testing.expect(tracker.update(.{ .timestamp = now, .detections = batch }) == null);
    batch.seq += 1;
    const demand = tracker.update(.{ .timestamp = now, .detections = batch }).?;
    try std.testing.expect(demand.curvature > 0);
    try std.testing.expect(demand.speed_mps > 0);
    try std.testing.expectEqual(State.following, tracker.status.state);

    batch.seq += 1;
    batch.items[0].box = .{ 0.2, 0.1, 0.9, 0.95 };
    try std.testing.expect(tracker.update(.{ .timestamp = now, .detections = batch }) == null);
    try std.testing.expectEqual(State.holding, tracker.status.state);
}