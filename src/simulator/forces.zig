const std = @import("std");
const abi = @import("Abi.zig");
const runtime = abi.runtime;
const compile = abi.compile;
const sim = @import("support.zig");
const math = @import("../math.zig");
const Session = @import("Session.zig");

pub fn evaluate(force: runtime.Force, session: *Session) !void {
    switch (force) {
        .gravity => gravity(session),
        .hydrodynamics => try hydro(session),
        .thrusters => thrusters(session),
    }
}

fn coefficients(force: runtime.Vec3, basis: runtime.Quat, cd: runtime.Vec3, scale: f64) runtime.Vec3 {
    const d = math.quaternionRotate(math.quaternionConjugate(basis), force);
    const len = math.length3f(d);
    const factor = if (len < 1.4901161193847656e-8) 0 else scale * (@abs(d[0]) * cd[0] + @abs(d[1]) * cd[1] + @abs(d[2]) * cd[2]) / len;
    return force * @as(runtime.Vec3, @splat(factor));
}

fn gravity(session: *Session) void {
    const scene = session.scene;
    for (session.wrenches, scene.objects) |*wrench, slot| {
        const e = slot.body();
        if (e.motion == .dynamic)
            wrench.force = sim.toAbi3(sim.fromAbi3(wrench.force) + scene.settings.gravity * @as(runtime.Vec3, @splat(e.dry_mass - e.mass)));
    }
}

fn hydro(session: *Session) !void {
    const model = session.scene;
    const bodies = session.backend.states;
    const w = session.wrenches;
    const robot = model.robot();
    if (session.tick % model.settings.hydro_period == 0) {
        const zero_wrench = runtime.Wrench{ .id = 0, .force = @splat(0), .torque = @splat(0) };
        @memset(session.fluid, zero_wrench);
        var scratch = std.heap.FixedBufferAllocator.init(session.scratch);
        const minz = try scratch.allocator().alloc(f64, w.len);
        const maxz = try scratch.allocator().alloc(f64, w.len);
        @memset(minz, std.math.inf(f64));
        @memset(maxz, -std.math.inf(f64));
        const Wet = struct { lo: f64 = std.math.inf(f64), hi: f64 = -std.math.inf(f64) };
        var wet: [runtime.max_hulls]Wet = @splat(.{});
        const robot_entity = robot.robot();
        const hull_count: usize = @intCast(robot_entity.hull_children.count);
        for (0..hull_count) |hi| {
            const h = compile.childAt(compile.Hull, model.robot_catalog.column("hulls"), model.robot_catalog.column("link_head_references"), robot_entity.hull_children, hi);
            const index = compile.sceneBodyIndex(model.robot_catalog.column("link_head_references"), h.scene_bodies);
            const transform = sim.poseCompose(sim.bodyPose(bodies[index]), .{ .pos = sim.fromAbi3(h.pos), .quat = sim.fromAbi4(h.quat) });
            const positions = compile.rna.vec3s(robot.positions, h.vertex_start, h.vertex_count);
            for (positions) |position| {
                const z = sim.posePoint(transform, sim.fromAbi3(position))[2];
                wet[hi].lo = @min(wet[hi].lo, z);
                wet[hi].hi = @max(wet[hi].hi, z);
            }
            minz[index] = @min(minz[index], wet[hi].lo);
            maxz[index] = @max(maxz[index], wet[hi].hi);
        }
        for (w, 0..) |_, index| if (minz[index] > 0 and std.math.isFinite(minz[index])) {
            const e = model.objects[index].body();
            const body = bodies[index];
            const pose = sim.bodyPose(body);
            sim.addForce(
                &session.fluid[index],
                model.settings.gravity * @as(runtime.Vec3, @splat(-model.settings.water_density * e.volume)),
                sim.posePoint(pose, sim.fromAbi3(e.buoyancy)),
                sim.fromAbi3(body.com),
            );
        };
        for (0..hull_count) |hi| {
            const h = compile.childAt(compile.Hull, model.robot_catalog.column("hulls"), model.robot_catalog.column("link_head_references"), robot_entity.hull_children, hi);
            const extent = wet[hi];
            const index = compile.sceneBodyIndex(model.robot_catalog.column("link_head_references"), h.scene_bodies);
            const body = bodies[index];
            if (maxz[index] <= 0) continue;
            const transform = sim.poseCompose(sim.bodyPose(body), .{ .pos = sim.fromAbi3(h.pos), .quat = sim.fromAbi4(h.quat) });
            const out = &session.fluid[index];
            if (minz[index] <= 0 and extent.hi > 0) {
                const fraction = if (extent.lo > 0) 1 else extent.hi / (extent.hi - extent.lo);
                sim.addForce(
                    out,
                    model.settings.gravity * @as(runtime.Vec3, @splat(-fraction * h.volume * model.settings.water_density)),
                    sim.posePoint(transform, sim.fromAbi3(h.centroid)),
                    sim.fromAbi3(body.com),
                );
            }
            var pressure_linear: runtime.Vec3 = @splat(0);
            var pressure_angular: runtime.Vec3 = @splat(0);
            var skin_linear: runtime.Vec3 = @splat(0);
            var skin_angular: runtime.Vec3 = @splat(0);
            const positions = compile.rna.vec3s(robot.positions, h.vertex_start, h.vertex_count);
            var vertex: usize = 0;
            while (vertex < positions.len) : (vertex += 3) {
                const a = sim.posePoint(transform, sim.fromAbi3(positions[vertex]));
                const b = sim.posePoint(transform, sim.fromAbi3(positions[vertex + 1]));
                const d = sim.posePoint(transform, sim.fromAbi3(positions[vertex + 2]));
                var normal = math.cross3f(b - a, d - a);
                const twice = math.length3f(normal);
                if (twice < 1e-6) continue;
                normal = normal * @as(runtime.Vec3, @splat(1 / twice));
                const center = (a + b + d) * @as(runtime.Vec3, @splat(1.0 / 3.0));
                if (minz[index] <= 0 and center[2] <= 0) continue;
                const arm = center - sim.fromAbi3(body.com);
                const relative = model.settings.current - (sim.fromAbi3(body.linear_vel) + math.cross3f(sim.fromAbi3(body.angular_vel), arm));
                const vn = math.dot3f(relative, normal);
                if (vn < -1e-12) {
                    const force = relative * @as(runtime.Vec3, @splat(math.length3f(relative) * -vn * 0.5 * twice));
                    pressure_linear += force;
                    pressure_angular += math.cross3f(arm, force);
                }
                const tangent = relative - normal * @as(runtime.Vec3, @splat(vn));
                if (math.dot3f(tangent, tangent) > 1e-9) {
                    const force = tangent * @as(runtime.Vec3, @splat(0.5 * twice));
                    skin_linear += force;
                    skin_angular += math.cross3f(arm, force);
                }
            }
            const rho = model.settings.water_density;
            const frame = math.quaternionMul(sim.bodyPose(body).quat, sim.fromAbi4(h.coefficient_frame));
            out.force = sim.toAbi3(sim.fromAbi3(out.force) + coefficients(pressure_linear, frame, sim.fromAbi3(h.drag), 0.5 * rho) + coefficients(skin_linear, frame, sim.fromAbi3(h.skin), rho));
            out.torque = sim.toAbi3(sim.fromAbi3(out.torque) + coefficients(pressure_angular, frame, sim.fromAbi3(h.drag), 0.5 * rho) + coefficients(skin_angular, frame, sim.fromAbi3(h.skin), rho));
        }
    }
    for (w, 0..) |*wrench, index| {
        wrench.force = sim.toAbi3(sim.fromAbi3(wrench.force) + sim.fromAbi3(session.fluid[index].force));
        wrench.torque = sim.toAbi3(sim.fromAbi3(wrench.torque) + sim.fromAbi3(session.fluid[index].torque));
    }
}

fn thrusters(session: *Session) void {
    const model = session.scene;
    const bodies = session.backend.states;
    const dt = model.settings.timestep();
    const robot = model.robot();
    const robot_entity = robot.robot();
    for (0..model.thruster_len) |ti| {
        const t = compile.childAt(compile.Thruster, model.robot_catalog.column("thrusters"), model.robot_catalog.column("link_head_references"), robot_entity.thruster_children, ti);
        const rotor = &session.rotors[ti];
        const command = session.commands[ti];
        const id runtime.ndex = compile.sceneBodyIndex(model.robot_catalog.column("link_head_references"), t.scene_bodies);
        const body = bodies[index];
        const max = t.max_rpm / 60 * 2 * std.math.pi;
        const target = t.command_sign * std.math.clamp(command, -1, 1) * max;
        const error_omega = target - rotor.omega;
        const damping = if (rotor.omega > 0) @abs(rotor.torque) else -@abs(rotor.torque);
        rotor.omega = std.math.clamp((t.inertia * rotor.omega + dt * (t.kp * target + t.ki * rotor.integral - damping)) / (t.inertia + dt * t.kp), -2 * max, 2 * max);
        rotor.integral = std.math.clamp(rotor.integral + error_omega * dt, -5, 5);
        const pose = sim.bodyPose(body);
        const p = sim.posePoint(pose, sim.fromAbi3(t.position));
        const axis = math.quaternionRotate(pose.quat, sim.fromAbi3(t.direction));
        rotor.thrust = 0;
        if (p[2] <= 0) {
            rotor.torque = 0;
            continue;
        }
        const inflow = math.dot3f(
            axis,
            sim.fromAbi3(body.linear_vel) + math.cross3f(sim.fromAbi3(body.angular_vel), p - sim.fromAbi3(body.com)) - model.settings.current,
        );
        const n = rotor.omega / (2 * std.math.pi);
        const d = t.diameter;
        const rho = model.settings.water_density;
        rotor.thrust = rho * d * d * d * @abs(n) * (d * t.thrust * n - t.thrust * inflow);
        rotor.torque = -rho * d * d * d * d * @abs(n) * (d * t.torque * n - t.torque * inflow);
        const wrench = &session.wrenches[index];
        sim.addForce(wrench, axis * @as(runtime.Vec3, @splat(rotor.thrust)), p, sim.fromAbi3(body.com));
        wrench.torque = sim.toAbi3(sim.fromAbi3(wrench.torque) + axis * @as(runtime.Vec3, @splat(rotor.torque)));
    }
}d runtime.