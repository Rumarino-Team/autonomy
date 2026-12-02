//! f32 wire ↔ f64 runtime conversion and simulator-specific wrench/pose checks.
const std = @import("std");
const abi = @import("Abi.zig");
const runtime = abi.runtime;
const compile = abi.compile;
const math = @import("../math.zig");

pub const Vec3 = runtime.Vec3;
pub const Quat = runtime.Quat;
pub const Pose = runtime.Pose;

pub fn fromAbi3(v: compile.Vec3f) Vec3 {
    return .{ @floatCast(v[0]), @floatCast(v[1]), @floatCast(v[2]) };
}

pub fn fromAbi4(v: compile.Quatf) Quat {
    return .{ @floatCast(v[0]), @floatCast(v[1]), @floatCast(v[2]), @floatCast(v[3]) };
}

pub fn toAbi3(v: Vec3) compile.Vec3f {
    return .{ @floatCast(v[0]), @floatCast(v[1]), @floatCast(v[2]) };
}

pub fn toAbi4(v: Quat) compile.Quatf {
    return .{ @floatCast(v[0]), @floatCast(v[1]), @floatCast(v[2]), @floatCast(v[3]) };
}

pub fn finite3(v: Vec3) bool {
    inline for (0..3) |axis| if (!std.math.isFinite(v[axis])) return false;
    return true;
}

pub fn finite4(v: Quat) bool {
    inline for (0..4) |axis| if (!std.math.isFinite(v[axis])) return false;
    return true;
}

pub fn posePoint(pose: Pose, point: Vec3) Vec3 {
    return pose.pos + math.quaternionRotate(pose.quat, point);
}

pub fn poseCompose(parent: Pose, child: Pose) Pose {
    return .{ .pos = posePoint(parent, child.pos), .quat = math.quaternionMul(parent.quat, child.quat) };
}

pub fn validPose(a: Pose) error{InvalidPose}!void {
    const n = @reduce(.Add, a.quat * a.quat);
    if (!finite3(a.pos) or !finite4(a.quat) or @abs(n - 1) >= 1e-4) return error.InvalidPose;
}

pub fn bodyPose(s: runtime.BodyState) Pose {
    return .{ .pos = fromAbi3(s.pose_pos), .quat = fromAbi4(s.pose_quat) };
}

pub fn addForce(w: *runtime.Wrench, f: Vec3, p: Vec3, com: Vec3) void {
    const arm = p - com;
    w.force = toAbi3(fromAbi3(w.force) + f);
    w.torque = toAbi3(fromAbi3(w.torque) + math.cross3f(arm, f));
}