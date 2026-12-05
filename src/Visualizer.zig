const rl = @import("raylib");
const math = @import("math.zig");

const Self = @This();

pub const SceneDraw = struct {
    ctx: *const anyopaque,
    draw: *const fn (ctx: *const anyopaque) void,
};

orbit_yaw: f32 = 0.8,
orbit_pitch: f32 = 0.55,
orbit_dist: f32 = 8,

pub fn init() !Self {
    rl.setConfigFlags(.{ .window_resizable = true });
    rl.initWindow(1280, 1000, "Autonomy Simulator");
    if (!rl.isWindowReady()) return error.WindowInitializationFailed;
    errdefer rl.closeWindow();
    rl.setWindowMinSize(640, 480);
    return .{};
}

pub fn deinit(_: *Self) void {
    rl.closeWindow();
}

pub fn shouldClose() bool {
    return rl.windowShouldClose();
}

pub fn tick(self: *Self, pose: math.Pose, scene_draw: ?SceneDraw) void {
    if (rl.isWindowFocused() and rl.isMouseButtonDown(.right)) {
        const delta = rl.getMouseDelta();
        self.orbit_yaw -= delta.x * 0.01;
        self.orbit_pitch = @min(1.35, @max(0.15, self.orbit_pitch - delta.y * 0.01));
    }
    if (rl.isWindowFocused()) self.orbit_dist = @max(1.5, self.orbit_dist - rl.getMouseWheelMove());

    const pos = narrow3(pose.pos);
    const sub = toRay(pos);
    const camera = rl.Camera3D{
        .position = .{
            .x = sub.x + self.orbit_dist * @cos(self.orbit_pitch) * @sin(self.orbit_yaw),
            .y = sub.y + self.orbit_dist * @sin(self.orbit_pitch),
            .z = sub.z + self.orbit_dist * @cos(self.orbit_pitch) * @cos(self.orbit_yaw),
        },
        .target = sub,
        .up = .{ .x = 0, .y = 1, .z = 0 },
        .fovy = 50,
        .projection = .perspective,
    };

    rl.beginDrawing();
    rl.clearBackground(.{ .r = 12, .g = 18, .b = 28, .a = 255 });
    rl.beginMode3D(camera);
    drawFollowingGrid(sub);
    if (scene_draw) |hook| hook.draw(hook.ctx);
    rl.drawLine3D(sub, .{ .x = sub.x, .y = 0, .z = sub.z }, rl.fade(rl.Color.sky_blue, 0.45));
    drawBox(pos, narrowQuat(pose.quat), .{ 0.35, 0.8, 0.22 }, rl.Color.sky_blue);
    const nose = math.quaternionRotate(pose.quat, .{ 0, 1, 0 });
    rl.drawLine3D(sub, toRay(add3(pos, narrow3(nose))), rl.Color.orange);
    rl.endMode3D();
    rl.endDrawing();
}

fn toRay(v: [3]f32) rl.Vector3 {
    return .{ .x = v[0], .y = -v[2], .z = -v[1] };
}

fn add3(a: [3]f32, b: [3]f32) [3]f32 {
    return .{ a[0] + b[0], a[1] + b[1], a[2] + b[2] };
}

fn drawBox(pos: [3]f32, quat: [4]f32, size: [3]f32, color: rl.Color) void {
    var corners: [8]rl.Vector3 = undefined;
    var n: usize = 0;
    const signs = [_]f32{ -1, 1 };
    for (signs) |sx| {
        for (signs) |sy| {
            for (signs) |sz| {
                const local = [3]f32{
                    sx * size[0] * 0.5,
                    sy * size[1] * 0.5,
                    sz * size[2] * 0.5,
                };
                const rotated = math.quaternionRotate(widenQuat(quat), widen3(local));
                corners[n] = toRay(add3(pos, narrow3(rotated)));
                n += 1;
            }
        }
    }
    const edges = [_][2]usize{
        .{ 0, 1 }, .{ 2, 3 }, .{ 4, 5 }, .{ 6, 7 },
        .{ 0, 2 }, .{ 1, 3 }, .{ 4, 6 }, .{ 5, 7 },
        .{ 0, 4 }, .{ 1, 5 }, .{ 2, 6 }, .{ 3, 7 },
    };
    for (edges) |edge| rl.drawLine3D(corners[edge[0]], corners[edge[1]], color);
}

fn widen3(v: [3]f32) math.Vector3f {
    return .{ v[0], v[1], v[2] };
}

fn widenQuat(q: [4]f32) math.Quaternionf {
    return .{ q[0], q[1], q[2], q[3] };
}

fn narrow3(v: math.Vector3f) [3]f32 {
    return .{ @floatCast(v[0]), @floatCast(v[1]), @floatCast(v[2]) };
}

fn narrowQuat(q: math.Quaternionf) [4]f32 {
    return .{ @floatCast(q[0]), @floatCast(q[1]), @floatCast(q[2]), @floatCast(q[3]) };
}

fn drawFollowingGrid(sub: rl.Vector3) void {
    const center_x = @floor(sub.x);
    const center_z = @floor(sub.z);
    for (0..21) |index| {
        const offset: f32 = @as(f32, @floatFromInt(index)) - 10;
        rl.drawLine3D(
            .{ .x = center_x + offset, .y = 0, .z = center_z - 10 },
            .{ .x = center_x + offset, .y = 0, .z = center_z + 10 },
            rl.Color.gray,
        );
        rl.drawLine3D(
            .{ .x = center_x - 10, .y = 0, .z = center_z + offset },
            .{ .x = center_x + 10, .y = 0, .z = center_z + offset },
            rl.Color.gray,
        );
    }
}
