const std = @import("std");
const rl = @import("raylib");
const ui = @import("visualizer/ui.zig");
const C = @import("Context.zig");
const math = @import("math.zig");
const bc = @import("BodyControl.zig");
const Auv = @import("Auv.zig");
const Self = @This();

const teleop_step: f64 = 0.05;
const teleop_period: f64 = 0.05;
const mission_target_step: f64 = 0.25;
const mission_look_step: f32 = 0.1;
const tune_step: f64 = 0.1;
const tune_period: f64 = 0.1;

pub const Video = struct {
    enabled: bool = false,
    texture: rl.Texture2D = std.mem.zeroes(rl.Texture2D),
    width: c_int = 0,
    height: c_int = 0,
    status: ui.Status = .disabled,
};

pub const SceneDraw = struct {
    ctx: *const anyopaque,
    draw: *const fn (ctx: *const anyopaque) void,
};

pub const Picture = struct {
    live: bool = false,
    pose: math.Pose = .{ .pos = .{ 0, 0, 0 }, .quat = .{ 0, 0, 0, 1 } },
    position_ok: Auv.AxisOk = .{ .x = false, .y = false, .z = false },
    attitude_ok: Auv.AxisOk = .{ .x = false, .y = false, .z = false },
    depth: f64 = 0,
    depth_ok: bool = false,
    step: []const u8 = "",
    force_error: math.Vector3f = @splat(0),
    target_orientation: math.Quaternionf = .{ 0, 0, 0, 1 },
    thrusters: []const f64 = &.{},
    commanded_thrusters: []const f64 = &.{},
    tam_len: u8 = 0,
    goals: []const C.Goal = &.{},
    objects: []const Auv.Object = &.{},
    boxes: []const Auv.Object2d = &.{},
    mission_id: C.MissionId = .teleop,
    odometry: C.OdometryPid = .{
        .rotation_gate = 0,
        .kp = @splat(0),
        .ki = @splat(0),
        .kd = @splat(0),
    },
    video: Video = .{},
    send_error: bool = false,

    pub fn fromContexts(control: *const C.ControlContext, mission: ?*const C.MissionContext, perception: ?*const C.PerceptionContext, live: bool, send_error: bool) Picture {
        const thrusters = @min(control.tam_len, control.thrusters.len);
        return .{
            .live = live,
            .pose = control.camera_pose,
            .position_ok = control.position_ok,
            .attitude_ok = control.attitude_ok,
            .depth = control.depth,
            .depth_ok = control.depth_ok,
            .step = if (mission) |m| m.step() else "",
            .force_error = control.force_error,
            .target_orientation = control.target_orientation,
            .thrusters = control.thrusters[0..thrusters],
            .commanded_thrusters = control.commanded_thrusters[0..thrusters],
            .tam_len = control.tam_len,
            .goals = if (mission) |m| m.goals[0..@min(m.goals_len, m.goals.len)] else &.{},
            .objects = if (perception) |p| p.persistent_objects_array[0..@min(p.seen_objects_len, p.persistent_objects_array.len)] else &.{},
            .boxes = if (perception) |p| p.persistent_2d_objects_array[0..@min(p.seen_objects2d_len, p.persistent_2d_objects_array.len)] else &.{},
            .mission_id = if (mission) |m| m.mission_id else .teleop,
            .odometry = control.odometry,
            .send_error = send_error,
        };
    }
};

pub const Command = struct {
    mission_id: ?C.MissionId = null,
    request: ?C.MissionRequest = null,
    translation: ?math.Vector3f = null,
    clear_translation: bool = false,
    orientation: ?math.Quaternionf = null,
    odometry: ?C.OdometryPid = null,
    commanded_thrusters: ?[8]f64 = null,
};

font: rl.Font,
owns_font: bool,
scene_w: i32 = 900,
scene_h: i32 = 470,
scene: rl.RenderTexture2D,
orbit_yaw: f32 = 0.8,
orbit_pitch: f32 = 0.55,
orbit_dist: f32 = 8,
translation: math.Vector3f = @splat(0),
orientation: math.Quaternionf = .{ 0, 0, 0, 1 },
last_teleop: f64 = -1,
mission_target_initialized: bool = false,
mission_kind: C.MissionKind = .point,
mission_maneuver: C.MissionManeuver = .move,
mission_position: math.Vector3f = @splat(0),
mission_look_direction: math.Vector3f = .{ 0, 1, 0 },
mission_look_yaw: f32 = 0,
mission_look_pitch: f32 = 0,
mission_object_class: u8 = 0,
command_mission: bool = false,
chosen_mission: C.MissionId = .teleop,
follow_mission: bool = true,
pending_mission: ?C.MissionId = null,
dropdown_open: bool = false,
font_percent: u8 = ui.default_font_percent,
mission_sent: bool = false,
tune_sent: bool = false,
tune_selection: usize = 0,
last_tune_adjust: f64 = -1,
pid_drag: ?usize = null,
direct_thruster_drag: ?usize = null,
last_thruster_adjust: f64 = -1,
odometry: C.OdometryPid = .{
    .rotation_gate = 0,
    .kp = @splat(0),
    .ki = @splat(0),
    .kd = @splat(0),
},
direct_values: [8]f64 = @splat(0),
saw_picture: bool = false,

pub fn init(embedded: bool) !Self {
    rl.setConfigFlags(.{ .window_resizable = true });
    rl.initWindow(1280, 1000, if (embedded) "Autonomy Simulator" else "viewer");
    if (!rl.isWindowReady()) return error.WindowInitializationFailed;
    errdefer rl.closeWindow();

    rl.setWindowMinSize(1000, 700);
    if (!embedded) rl.setTargetFPS(60);
    const embedded_font = @embedFile("visualizer/assets/IBMPlexSans-Regular.ttf");
    const loaded_font = rl.loadFontFromMemory(".ttf", embedded_font, 32, null) catch null;
    errdefer if (loaded_font) |font| rl.unloadFont(font);
    const font = loaded_font orelse try rl.getFontDefault();
    if (loaded_font != null) rl.setTextureFilter(font.texture, .bilinear);

    return .{
        .font = font,
        .owns_font = loaded_font != null,
        .scene = try rl.loadRenderTexture(900, 470),
    };
}

pub fn deinit(self: *Self) void {
    rl.unloadRenderTexture(self.scene);
    if (self.owns_font) rl.unloadFont(self.font);
    rl.closeWindow();
}

pub fn shouldClose() bool {
    return rl.windowShouldClose();
}

pub fn tick(self: *Self, picture: Picture, scene_draw: ?SceneDraw) !Command {
    const now = rl.getTime();
    if (picture.live and !self.saw_picture) {
        self.chosen_mission = picture.mission_id;
        self.command_mission = picture.mission_id == .mission_control;
        self.odometry = picture.odometry;
        self.saw_picture = true;
    }
    if (self.pending_mission) |id| {
        if (picture.mission_id == id) {
            self.pending_mission = null;
            self.follow_mission = true;
        }
    } else if (self.follow_mission and picture.live and !self.dropdown_open) {
        self.chosen_mission = picture.mission_id;
        self.command_mission = picture.mission_id == .mission_control;
    }
    const tuning = self.pid_drag != null or rl.isKeyDown(.z) or rl.isKeyDown(.x);
    if (picture.live and !tuning) self.odometry = picture.odometry;
    if (picture.live and self.direct_thruster_drag == null) {
        const n = @min(self.direct_values.len, picture.commanded_thrusters.len);
        @memcpy(self.direct_values[0..n], picture.commanded_thrusters[0..n]);
    }

    var command: Command = .{};
    const layout = ui.Layout.init(@floatFromInt(rl.getScreenWidth()), @floatFromInt(rl.getScreenHeight()), picture.video.enabled);
    if (rl.isKeyPressed(.equal) or rl.isKeyPressed(.kp_add)) self.font_percent = ui.adjustFontPercent(self.font_percent, 5);
    if (rl.isKeyPressed(.minus) or rl.isKeyPressed(.kp_subtract)) self.font_percent = ui.adjustFontPercent(self.font_percent, -5);
    if (rl.isKeyPressed(.zero)) self.font_percent = ui.default_font_percent;
    const menu_was_open = self.dropdown_open;
    if (rl.isMouseButtonPressed(.left)) {
        const mouse = rl.getMousePosition();
        if (rl.checkCollisionPointRec(mouse, layout.fontButton(false))) self.font_percent = ui.adjustFontPercent(self.font_percent, -5);
        if (rl.checkCollisionPointRec(mouse, layout.fontButton(true))) self.font_percent = ui.adjustFontPercent(self.font_percent, 5);
        if (self.dropdown_open) {
            const modes = @typeInfo(C.MissionId).@"enum".field_names;
            for (0..modes.len) |i| {
                if (rl.checkCollisionPointRec(mouse, layout.dropdownOption(i))) {
                    self.chosen_mission = @fromBackingInt(@intCast(i));
                    self.follow_mission = false;
                    break;
                }
            }
            self.dropdown_open = false;
        } else if (rl.checkCollisionPointRec(mouse, layout.dropdownRect())) {
            self.dropdown_open = true;
        } else if (rl.checkCollisionPointRec(mouse, layout.activateRect()) and picture.live) {
            self.pending_mission = self.chosen_mission;
            self.command_mission = self.chosen_mission == .mission_control;
            command.mission_id = self.chosen_mission;
        }
    }
    const view3d = layout.sceneContent({});
    const next_w: i32 = @max(1, @as(i32, @intFromFloat(view3d.width)));
    const next_h: i32 = @max(1, @as(i32, @intFromFloat(view3d.height)));
    if (next_w != self.scene_w or next_h != self.scene_h) {
        const replacement = try rl.loadRenderTexture(next_w, next_h);
        rl.unloadRenderTexture(self.scene);
        self.scene = replacement;
        self.scene_w = next_w;
        self.scene_h = next_h;
    }

    const focused = rl.isWindowFocused() and !self.dropdown_open and !menu_was_open;
    const mouse_click = focused and rl.isMouseButtonPressed(.left);
    if (mouse_click and self.command_mission) {
        if (rl.checkCollisionPointRec(rl.getMousePosition(), layout.missionButton(0))) self.mission_kind = .point;
        if (rl.checkCollisionPointRec(rl.getMousePosition(), layout.missionButton(1))) self.mission_kind = .object;
    }

    if (self.command_mission and !self.mission_target_initialized and picture.live) {
        self.mission_position = picture.pose.pos + math.Vector3f{ 0, 2, 0 };
        self.mission_target_initialized = true;
    }

    if (focused and rl.isKeyPressed(.t) and picture.live) {
        if (!self.command_mission) {
            command.clear_translation = true;
            self.translation = @splat(0);
        }
        const next: C.MissionId = if (self.command_mission) .teleop else .mission_control;
        self.command_mission = next == .mission_control;
        self.chosen_mission = next;
        self.pending_mission = next;
        self.follow_mission = false;
        if (self.command_mission) self.mission_target_initialized = false;
        command.mission_id = next;
    }

    if (self.command_mission and focused) {
        if (rl.isKeyPressed(.p)) self.mission_kind = .point;
        if (rl.isKeyPressed(.o)) self.mission_kind = .object;
        if (rl.isKeyPressed(.m)) self.mission_maneuver = .move;
        if (rl.isKeyPressed(.b)) self.mission_maneuver = .pass;
        if (rl.isKeyPressed(.c)) self.mission_maneuver = .circle;

        if (self.mission_kind == .point) {
            if (rl.isKeyDown(.d)) self.mission_position[0] += mission_target_step;
            if (rl.isKeyDown(.a)) self.mission_position[0] -= mission_target_step;
            if (rl.isKeyDown(.w)) self.mission_position[1] += mission_target_step;
            if (rl.isKeyDown(.s)) self.mission_position[1] -= mission_target_step;
            if (rl.isKeyDown(.r)) self.mission_position[2] += mission_target_step;
            if (rl.isKeyDown(.f)) self.mission_position[2] -= mission_target_step;
        } else {
            if (rl.isKeyPressed(.q)) self.mission_object_class -%= 1;
            if (rl.isKeyPressed(.e)) self.mission_object_class +%= 1;
        }

        if (rl.isKeyDown(.right)) self.mission_look_yaw -= mission_look_step;
        if (rl.isKeyDown(.left)) self.mission_look_yaw += mission_look_step;
        if (rl.isKeyDown(.up)) self.mission_look_pitch = @min(1.4, self.mission_look_pitch + mission_look_step);
        if (rl.isKeyDown(.down)) self.mission_look_pitch = @max(-1.4, self.mission_look_pitch - mission_look_step);
        self.mission_look_direction = .{
            @sin(self.mission_look_yaw) * @cos(self.mission_look_pitch),
            @cos(self.mission_look_yaw) * @cos(self.mission_look_pitch),
            @sin(self.mission_look_pitch),
        };

        const clicked_send = mouse_click and rl.checkCollisionPointRec(rl.getMousePosition(), layout.sendButton());
        if ((rl.isKeyPressed(.enter) or clicked_send) and picture.live and (self.mission_kind != .point or self.mission_target_initialized)) {
            command.request = switch (self.mission_kind) {
                .point => .{
                    .kind = .point,
                    .maneuver = .move,
                    .position = self.mission_position,
                    .look_direction = self.mission_look_direction,
                    .object_class = 0,
                    .pending = true,
                },
                .object => .{
                    .kind = .object,
                    .maneuver = self.mission_maneuver,
                    .position = .{ 0, 0, 0 },
                    .look_direction = .{ 0, 1, 0 },
                    .object_class = self.mission_object_class,
                    .pending = true,
                },
            };
            self.mission_sent = true;
        }
    } else if (!self.command_mission and picture.mission_id == .teleop and picture.live and now - self.last_teleop >= teleop_period) {
        self.last_teleop = now;
        self.translation = .{ 0, 0, 0 };
        if (focused and rl.isKeyDown(.d)) self.translation[0] += 1;
        if (focused and rl.isKeyDown(.a)) self.translation[0] -= 1;
        if (focused and rl.isKeyDown(.w)) self.translation[1] += 1;
        if (focused and rl.isKeyDown(.s)) self.translation[1] -= 1;
        if (focused and rl.isKeyDown(.r)) self.translation[2] += 1;
        if (focused and rl.isKeyDown(.f)) self.translation[2] -= 1;
        normalizeTranslation(&self.translation);

        if (focused and rl.isKeyDown(.right)) self.orientation = math.quaternionMul(axisAngle(.{ 0, 0, 1 }, -teleop_step), self.orientation);
        if (focused and rl.isKeyDown(.left)) self.orientation = math.quaternionMul(axisAngle(.{ 0, 0, 1 }, teleop_step), self.orientation);
        if (focused and rl.isKeyDown(.up)) self.orientation = math.quaternionMul(self.orientation, axisAngle(.{ 1, 0, 0 }, -teleop_step));
        if (focused and rl.isKeyDown(.down)) self.orientation = math.quaternionMul(self.orientation, axisAngle(.{ 1, 0, 0 }, teleop_step));
        if (focused and rl.isKeyDown(.i)) self.orientation = math.quaternionMul(self.orientation, axisAngle(.{ 0, 1, 0 }, teleop_step));
        if (focused and rl.isKeyDown(.k)) self.orientation = math.quaternionMul(self.orientation, axisAngle(.{ 0, 1, 0 }, -teleop_step));
        normalizeQuaternion(&self.orientation);

        const held = @reduce(.Add, self.translation * self.translation) > 1e-6;
        if (held) command.translation = self.translation else command.clear_translation = true;
        command.orientation = self.orientation;
    }

    if (!self.command_mission and focused) {
        if (rl.isKeyPressed(.q)) self.tune_selection = (self.tune_selection + 17) % 18;
        if (rl.isKeyPressed(.e)) self.tune_selection = (self.tune_selection + 1) % 18;
    }

    var tune_changed = false;
    if (focused and picture.live and rl.isMouseButtonPressed(.left) and rl.checkCollisionPointRec(rl.getMousePosition(), layout.resetPidRect())) {
        self.odometry.kp = @splat(0);
        self.odometry.ki = @splat(0);
        self.odometry.kd = @splat(0);
        tune_changed = true;
    }
    if (focused and rl.isMouseButtonPressed(.left)) {
        const mouse = rl.getMousePosition();
        for (0..18) |index| {
            if (rl.checkCollisionPointRec(mouse, layout.pidRect(index))) {
                self.tune_selection = index;
                self.pid_drag = index;
                break;
            }
        }
    }
    if (!focused or !rl.isMouseButtonDown(.left)) self.pid_drag = null;
    if (self.pid_drag) |index| {
        if (now - self.last_tune_adjust >= tune_period) {
            const value = ui.pidSliderValue(index, rl.getMousePosition().x, layout);
            if (@abs(readGain(self.odometry, index) - value) > 1e-5) {
                writeGain(&self.odometry, index, value);
                self.last_tune_adjust = now;
                tune_changed = true;
            }
        }
    }
    if (focused and now - self.last_tune_adjust >= tune_period) {
        var delta: f64 = 0;
        if (rl.isKeyDown(.z)) delta -= tune_step;
        if (rl.isKeyDown(.x)) delta += tune_step;
        if (delta != 0) {
            writeGain(&self.odometry, self.tune_selection, readGain(self.odometry, self.tune_selection) + delta);
            self.last_tune_adjust = now;
            tune_changed = true;
        }
    }
    if (tune_changed and picture.live) {
        command.odometry = self.odometry;
        self.tune_sent = true;
    }

    const direct_thrusters = picture.mission_id == .thruster_control or self.chosen_mission == .thruster_control and self.pending_mission != null;
    const direct_count: usize = @min(picture.tam_len, self.direct_values.len);
    if (direct_thrusters and picture.live and focused) {
        if (rl.isMouseButtonPressed(.left)) {
            const mouse = rl.getMousePosition();
            if (rl.checkCollisionPointRec(mouse, layout.directThrusterZeroRect())) {
                self.direct_values = @splat(0);
                command.commanded_thrusters = self.direct_values;
                self.last_thruster_adjust = now;
            } else {
                for (0..direct_count) |i| {
                    if (rl.checkCollisionPointRec(mouse, layout.directThrusterSliderRect(i, direct_count))) {
                        self.direct_thruster_drag = i;
                        break;
                    }
                }
            }
        }
        if (self.direct_thruster_drag) |index| {
            if (index < direct_count) {
                const track = layout.directThrusterSliderRect(index, direct_count);
                const value: f64 = ui.thrusterSliderValue(rl.getMousePosition().x, track);
                if (@abs(self.direct_values[index] - value) > 1e-4 and
                    (now - self.last_thruster_adjust >= tune_period or !rl.isMouseButtonDown(.left)))
                {
                    self.direct_values[index] = value;
                    command.commanded_thrusters = self.direct_values;
                    self.last_thruster_adjust = now;
                }
            }
        }
    }
    if (!focused or !rl.isMouseButtonDown(.left)) self.direct_thruster_drag = null;

    if (picture.live and focused and rl.checkCollisionPointRec(rl.getMousePosition(), view3d)) {
        if (rl.isMouseButtonDown(.right)) {
            const delta = rl.getMouseDelta();
            self.orbit_yaw -= delta.x * 0.01;
            self.orbit_pitch = @min(1.35, @max(0.15, self.orbit_pitch - delta.y * 0.01));
        }
        self.orbit_dist = @max(1.5, self.orbit_dist - rl.getMouseWheelMove());
    }

    drawScene(self, picture, scene_draw);
    const euler = math.quaternionToEuler(picture.pose.quat) * @as(math.Vector3f, @splat(180.0 / std.math.pi));
    const attitude = bc.attitudeError(picture.pose.quat, picture.target_orientation) catch math.Vector3f{ 0, 0, 0 };
    ui.draw(.{
        .font = self.font,
        .font_percent = self.font_percent,
        .layout = layout,
        .live = picture.live,
        .video_status = picture.video.status,
        .video = picture.video.texture,
        .video_w = picture.video.width,
        .video_h = picture.video.height,
        .scene = self.scene,
        .chosen_mission = self.chosen_mission,
        .active_mission = picture.mission_id,
        .dropdown_open = self.dropdown_open,
        .mission_pending = self.pending_mission != null,
        .control_ready = picture.live,
        .send_error = picture.send_error,
        .command_mission = self.command_mission,
        .direct_thrusters = direct_thrusters,
        .mission_kind = self.mission_kind,
        .mission_maneuver = self.mission_maneuver,
        .mission_position = picture3(self.mission_position),
        .mission_look = picture3(self.mission_look_direction),
        .mission_class = self.mission_object_class,
        .target_initialized = self.mission_target_initialized,
        .mission_sent = self.mission_sent,
        .tune_sent = self.tune_sent,
        .tune_selection = self.tune_selection,
        .requested = gainsOf(self.odometry),
        .observed = gainsOf(picture.odometry),
        .position_error = picture3(picture.force_error),
        .attitude_error = picture3(attitude),
        .depth = picture.depth,
        .depth_ok = picture.depth_ok,
        .step = picture.step,
        .position = picture3(picture.pose.pos),
        .euler_deg = picture3(euler),
        .pose_valid = picture.position_ok.x and picture.position_ok.y and picture.position_ok.z and picture.attitude_ok.x and picture.attitude_ok.y and picture.attitude_ok.z,
        .thrusters = picture.thrusters,
        .direct_thruster_count = direct_count,
        .direct_thruster_values = self.direct_values[0..direct_count],
        .direct_thruster_drag = self.direct_thruster_drag,
        .boxes = picture.boxes,
    });
    rl.endDrawing();
    return command;
}

fn drawScene(self: *Self, picture: Picture, scene_draw: ?SceneDraw) void {
    const sub = toRay(narrow3(picture.pose.pos));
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

    rl.beginTextureMode(self.scene);
    rl.clearBackground(.{ .r = 12, .g = 18, .b = 28, .a = 255 });
    rl.beginMode3D(camera);
    drawFollowingGrid(sub);
    if (scene_draw) |hook| hook.draw(hook.ctx);
    if (picture.live) {
        rl.drawLine3D(sub, .{ .x = sub.x, .y = 0, .z = sub.z }, rl.fade(rl.Color.sky_blue, 0.45));
        drawBox(narrow3(picture.pose.pos), narrowQuat(picture.pose.quat), .{ 0.35, 0.8, 0.22 }, rl.Color.sky_blue);
        const nose = math.quaternionRotate(picture.pose.quat, .{ 0, 1, 0 });
        rl.drawLine3D(sub, toRay(narrow3(picture.pose.pos + nose)), rl.Color.orange);
        const command_forward = math.quaternionRotate(self.orientation, .{ 0, 2, 0 });
        drawArrow(narrow3(picture.pose.pos), narrow3(command_forward), 0.02, rl.Color.green);
        const command_move = math.quaternionRotate(self.orientation, self.translation);
        if (math.dot3f(command_move, command_move) > 1e-6)
            drawArrow(narrow3(picture.pose.pos), narrow3(command_move * @as(math.Vector3f, @splat(1.2))), 0.045, rl.Color.magenta);
        if (self.command_mission and self.mission_target_initialized) {
            rl.drawSphere(toRay(narrow3(self.mission_position)), 0.18, rl.Color.yellow);
            drawArrow(narrow3(self.mission_position), narrow3(self.mission_look_direction), 0.035, rl.Color.yellow);
        }
        const force_error = math.quaternionRotate(picture.pose.quat, picture.force_error);
        if (math.dot3f(force_error, force_error) > 1e-6)
            drawArrow(narrow3(picture.pose.pos), narrow3(force_error), 0.03, rl.Color.yellow);

        if (scene_draw == null) {
            for (picture.objects, 0..) |object, i| {
                if (i == 0) rl.drawLine3D(sub, toRay(narrow3(object.bbox.pose.pos)), rl.fade(rl.Color.ray_white, 0.45));
                var size = narrow3(object.bbox.size);
                for (&size) |*axis| if (axis.* < 0.05) {
                    axis.* = 0.3;
                };
                drawBox(narrow3(object.bbox.pose.pos), narrowQuat(object.bbox.pose.quat), size, objectColor(object.cls));
            }
        } else for (picture.objects, 0..) |object, i| {
            if (i == 0) rl.drawLine3D(sub, toRay(narrow3(object.bbox.pose.pos)), rl.fade(rl.Color.ray_white, 0.45));
        }
        for (picture.goals, 0..) |goal, i| {
            const at = toRay(narrow3(goal.position));
            const look = toRay(narrow3(goal.look_at));
            const color = if (i == 0) rl.Color.white else rl.Color.lime;
            if (i + 1 < picture.goals.len)
                rl.drawLine3D(at, toRay(narrow3(picture.goals[i + 1].position)), rl.Color.lime);
            rl.drawLine3D(at, look, rl.fade(color, 0.65));
            rl.drawSphere(at, if (i == 0) 0.18 else 0.1, color);
        }
    }
    rl.endMode3D();
    rl.endTextureMode();
    rl.beginDrawing();
}

fn readGain(odometry: C.OdometryPid, index: usize) f64 {
    const values: [6]f64 = switch (index / 6) {
        0 => odometry.kp,
        1 => odometry.ki,
        else => odometry.kd,
    };
    return values[index % 6];
}

fn writeGain(odometry: *C.OdometryPid, index: usize, value: f64) void {
    const slot = switch (index / 6) {
        0 => &odometry.kp,
        1 => &odometry.ki,
        else => &odometry.kd,
    };
    var values: [6]f64 = slot.*;
    values[index % 6] = value;
    slot.* = values;
}

fn gainsOf(odometry: C.OdometryPid) [18]f64 {
    var out: [18]f64 = undefined;
    const kp: [6]f64 = odometry.kp;
    const ki: [6]f64 = odometry.ki;
    const kd: [6]f64 = odometry.kd;
    @memcpy(out[0..6], &kp);
    @memcpy(out[6..12], &ki);
    @memcpy(out[12..18], &kd);
    return out;
}

fn picture3(v: math.Vector3f) [3]f64 {
    return .{ v[0], v[1], v[2] };
}

fn toRay(v: [3]f32) rl.Vector3 {
    return .{ .x = v[0], .y = -v[2], .z = -v[1] };
}

fn drawArrow(origin: [3]f32, vector: [3]f32, radius: f32, color: rl.Color) void {
    const from = toRay(origin);
    const to = toRay(.{ origin[0] + vector[0], origin[1] + vector[1], origin[2] + vector[2] });
    rl.drawCylinderEx(from, to, radius, radius, 8, color);
    rl.drawSphere(to, radius * 2.5, color);
}

fn drawBox(pos: [3]f32, quat: [4]f32, size: [3]f32, color: rl.Color) void {
    var corners: [8]rl.Vector3 = undefined;
    var n: usize = 0;
    const signs = [_]f32{ -1, 1 };
    for (signs) |sx| {
        for (signs) |sy| {
            for (signs) |sz| {
                const local: math.Vector3f = .{
                    @as(f64, sx) * size[0] * 0.5,
                    @as(f64, sy) * size[1] * 0.5,
                    @as(f64, sz) * size[2] * 0.5,
                };
                const rotated = math.quaternionRotate(.{
                    @as(f64, quat[0]),
                    @as(f64, quat[1]),
                    @as(f64, quat[2]),
                    @as(f64, quat[3]),
                }, local);
                corners[n] = toRay(.{
                    pos[0] + @as(f32, @floatCast(rotated[0])),
                    pos[1] + @as(f32, @floatCast(rotated[1])),
                    pos[2] + @as(f32, @floatCast(rotated[2])),
                });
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

fn objectColor(cls: u8) rl.Color {
    return rl.colorFromHSV(@floatFromInt((@as(u16, cls) * 47) % 360), 0.75, 0.95);
}

fn axisAngle(axis: math.Vector3f, angle: f64) math.Quaternionf {
    const half = angle * 0.5;
    const sine = @sin(half);
    return .{ axis[0] * sine, axis[1] * sine, axis[2] * sine, @cos(half) };
}

fn narrow3(v: math.Vector3f) [3]f32 {
    return .{ @floatCast(v[0]), @floatCast(v[1]), @floatCast(v[2]) };
}

fn narrowQuat(q: math.Quaternionf) [4]f32 {
    return .{ @floatCast(q[0]), @floatCast(q[1]), @floatCast(q[2]), @floatCast(q[3]) };
}

fn normalizeQuaternion(quat: *math.Quaternionf) void {
    const length = @sqrt(@reduce(.Add, quat.* * quat.*));
    if (length > 1e-6)
        quat.* = quat.* / @as(math.Quaternionf, @splat(length));
}

fn normalizeTranslation(translation: *math.Vector3f) void {
    const length = @sqrt(@reduce(.Add, translation.* * translation.*));
    if (length > 1e-6)
        translation.* = translation.* / @as(math.Vector3f, @splat(length));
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

test {
    _ = ui;
}
