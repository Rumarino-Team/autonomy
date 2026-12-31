//! Embedded runtime visualizer: one raylib window drawn from `State` each tick.
//! Operator input (mission selection and requests, teleop, PID tuning, direct thrusters)
//! is written straight back into `State`. Only built with `-Dsimulator`, where raylib is linked.
const std = @import("std");
const simulator_enabled = @import("build_options").simulator;
const rl = if (simulator_enabled) @import("raylib") else struct {};
const context = @import("../Context.zig");
const math = @import("../math.zig");
const abi = @import("../sim/Abi.zig");
const sim = if (simulator_enabled) @import("../sim/SimulationWorld.zig") else struct {};
const sim_context = @import("../sim/Context.zig");
const controller = @import("../autonomy/controller/controller.zig");
const perception_mod = @import("../autonomy/perception/perception.zig");
const mission = @import("../autonomy/mission/missionv1.zig");
const Configuration = sim_context.Configuration;
const ControlContext = sim_context.ControlContext;
const World = if (simulator_enabled) sim.SimulationWorldContext else opaque {};

pub const VisualizerContext = struct {
    enabled: bool = false,
    /// The visualizer's window state; opaque so raylib types stay out of Context.
    gui: ?*anyopaque = null,
};
const runtime = abi.runtime;
const compile = abi.compile;

const teleop_step: f64 = 0.05;
const teleop_period: f64 = 0.05;
const mission_target_step: f64 = 0.25;
const mission_look_step: f32 = 0.1;
const tune_step: f64 = 0.1;
const tune_period: f64 = 0.1;

// ---------------------------------------------------------------------------
// Runtime stage
// ---------------------------------------------------------------------------

/// Opens the window and builds the scene meshes when `config.visualizer` is set.
pub fn init(visualizer: *VisualizerContext, world: *World, allocator: std.mem.Allocator) !void {
    visualizer.* = .{};
    if (!Configuration.visualizer) return;
    if (!simulator_enabled) return error.VisualizerNotBuilt;
    const gui = try allocator.create(Gui);
    errdefer allocator.destroy(gui);
    gui.* = try Gui.init(allocator, world);
    visualizer.* = .{ .enabled = true, .gui = gui };
}

pub fn deinit(visualizer: *VisualizerContext) void {
    if (!simulator_enabled) return;
    const gui = guiOf(visualizer) orelse return;
    const allocator = gui.allocator;
    gui.deinit();
    allocator.destroy(gui);
    visualizer.* = .{};
}

/// One GUI frame. Returns `error.VisualizerClosed` once the window is closed.
pub fn Visualize(
    visualizer: *VisualizerContext,
    world: *World,
    control_ctx: *ControlContext,
    perception: *perception_mod.PerceptionContext,
    mission_ctx: *mission.MissionContext,
) !void {
    if (!simulator_enabled) return;
    if (visualizer.enabled) {
        const gui = guiOf(visualizer) orelse return;
        if (rl.windowShouldClose()) return error.VisualizerClosed;
        try gui.tick(world, control_ctx, perception, mission_ctx);
    }
}

fn guiOf(visualizer: *VisualizerContext) ?*Gui {
    const ptr = visualizer.gui orelse return null;
    return @ptrCast(@alignCast(ptr));
}

// ---------------------------------------------------------------------------
// Window state and input
// ---------------------------------------------------------------------------

const Gui = struct {
    allocator: std.mem.Allocator,
    meshes: VisualizerMeshCache,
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
    mission_kind: mission.MissionKind = .point,
    mission_maneuver: mission.MissionManeuver = .move,
    mission_position: math.Vector3f = @splat(0),
    mission_look_direction: math.Vector3f = .{ 0, 1, 0 },
    mission_look_yaw: f32 = 0,
    mission_look_pitch: f32 = 0,
    mission_object_class: u8 = 0,
    command_mission: bool = false,
    chosen_mission: mission.MissionId = .teleop,
    follow_mission: bool = true,
    pending_mission: ?mission.MissionId = null,
    dropdown_open: bool = false,
    font_percent: u8 = default_font_percent,
    mission_sent: bool = false,
    tune_sent: bool = false,
    tune_selection: usize = 0,
    last_tune_adjust: f64 = -1,
    pid_drag: ?usize = null,
    direct_thruster_drag: ?usize = null,
    last_thruster_adjust: f64 = -1,
    odometry: controller.OdometryPid = .{
        .rotation_gate = 0,
        .kp = @splat(0),
        .ki = @splat(0),
        .kd = @splat(0),
    },
    direct_values: [Configuration.robot.thruster_count]f64 = @splat(0),
    saw_state: bool = false,

    fn init(allocator: std.mem.Allocator, world: *const World) !Gui {
        rl.setConfigFlags(.{ .window_resizable = true });
        rl.initWindow(1280, 1000, "Autonomy Simulator");
        if (!rl.isWindowReady()) return error.WindowInitializationFailed;
        errdefer rl.closeWindow();

        rl.setWindowMinSize(1000, 700);
        const embedded_font = @embedFile("assets/IBMPlexSans-Regular.ttf");
        const loaded_font = rl.loadFontFromMemory(".ttf", embedded_font, 32, null) catch null;
        errdefer if (loaded_font) |font| rl.unloadFont(font);
        const font = loaded_font orelse try rl.getFontDefault();
        if (loaded_font != null) rl.setTextureFilter(font.texture, .bilinear);

        const scene = try rl.loadRenderTexture(900, 470);
        errdefer rl.unloadRenderTexture(scene);
        return .{
            .allocator = allocator,
            .meshes = try VisualizerMeshCache.init(allocator, world),
            .font = font,
            .owns_font = loaded_font != null,
            .scene = scene,
        };
    }

    fn deinit(self: *Gui) void {
        self.meshes.deinit();
        rl.unloadRenderTexture(self.scene);
        if (self.owns_font) rl.unloadFont(self.font);
        rl.closeWindow();
    }

    fn tick(
        self: *Gui,
        world: *World,
        control: *ControlContext,
        perception: *perception_mod.PerceptionContext,
        mission_ctx: *mission.MissionContext,
    ) !void {
        const now = rl.getTime();
        const active_mission = mission_ctx.mission_id;
        const thrusters = control.thrusters[0..thrusterCount(control)];

        if (!self.saw_state) {
            self.chosen_mission = active_mission;
            self.command_mission = active_mission == .mission_control;
            self.odometry = control.odometry;
            self.saw_state = true;
        }
        if (self.pending_mission) |id| {
            if (active_mission == id) {
                self.pending_mission = null;
                self.follow_mission = true;
            }
        } else if (self.follow_mission and !self.dropdown_open) {
            self.chosen_mission = active_mission;
            self.command_mission = active_mission == .mission_control;
        }
        const tuning = self.pid_drag != null or rl.isKeyDown(.z) or rl.isKeyDown(.x);
        if (!tuning) self.odometry = control.odometry;
        if (self.direct_thruster_drag == null) {
            const n = @min(self.direct_values.len, thrusters.len);
            @memcpy(self.direct_values[0..n], control.commanded_thrusters[0..n]);
        }

        const layout = Layout.init(@floatFromInt(rl.getScreenWidth()), @floatFromInt(rl.getScreenHeight()), false);
        if (rl.isKeyPressed(.equal) or rl.isKeyPressed(.kp_add)) self.font_percent = adjustFontPercent(self.font_percent, 5);
        if (rl.isKeyPressed(.minus) or rl.isKeyPressed(.kp_subtract)) self.font_percent = adjustFontPercent(self.font_percent, -5);
        if (rl.isKeyPressed(.zero)) self.font_percent = default_font_percent;
        const menu_was_open = self.dropdown_open;
        if (rl.isMouseButtonPressed(.left)) {
            const mouse = rl.getMousePosition();
            if (rl.checkCollisionPointRec(mouse, layout.fontButton(false))) self.font_percent = adjustFontPercent(self.font_percent, -5);
            if (rl.checkCollisionPointRec(mouse, layout.fontButton(true))) self.font_percent = adjustFontPercent(self.font_percent, 5);
            if (self.dropdown_open) {
                const modes = @typeInfo(mission.MissionId).@"enum".field_names;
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
            } else if (rl.checkCollisionPointRec(mouse, layout.activateRect())) {
                self.pending_mission = self.chosen_mission;
                self.command_mission = self.chosen_mission == .mission_control;
                mission_ctx.mission_id = self.chosen_mission;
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

        if (self.command_mission and !self.mission_target_initialized) {
            self.mission_position = perception.estimated_position + math.Vector3f{ 0, 2, 0 };
            self.mission_target_initialized = true;
        }

        if (focused and rl.isKeyPressed(.t)) {
            if (!self.command_mission) {
                control.direct_controlled_translation = null;
                self.translation = @splat(0);
            }
            const next: mission.MissionId = if (self.command_mission) .teleop else .mission_control;
            self.command_mission = next == .mission_control;
            self.chosen_mission = next;
            self.pending_mission = next;
            self.follow_mission = false;
            if (self.command_mission) self.mission_target_initialized = false;
            mission_ctx.mission_id = next;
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
            if ((rl.isKeyPressed(.enter) or clicked_send) and (self.mission_kind != .point or self.mission_target_initialized)) {
                mission_ctx.request = switch (self.mission_kind) {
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
        } else if (!self.command_mission and active_mission == .teleop and now - self.last_teleop >= teleop_period) {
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
            control.direct_controlled_translation = if (held) self.translation else null;
            control.target_orientation = self.orientation;
        }

        if (!self.command_mission and focused) {
            if (rl.isKeyPressed(.q)) self.tune_selection = (self.tune_selection + 17) % 18;
            if (rl.isKeyPressed(.e)) self.tune_selection = (self.tune_selection + 1) % 18;
        }

        var tune_changed = false;
        if (focused and rl.isMouseButtonPressed(.left) and rl.checkCollisionPointRec(rl.getMousePosition(), layout.resetPidRect())) {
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
                const value = pidSliderValue(index, rl.getMousePosition().x, layout);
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
        if (tune_changed) {
            control.odometry = self.odometry;
            self.tune_sent = true;
        }

        const direct_thrusters = active_mission == .thruster_control or self.chosen_mission == .thruster_control and self.pending_mission != null;
        const direct_count: usize = @min(thrusters.len, self.direct_values.len);
        if (direct_thrusters and focused) {
            if (rl.isMouseButtonPressed(.left)) {
                const mouse = rl.getMousePosition();
                if (rl.checkCollisionPointRec(mouse, layout.directThrusterZeroRect())) {
                    self.direct_values = @splat(0);
                    control.commanded_thrusters = self.direct_values;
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
                    const value: f64 = thrusterSliderValue(rl.getMousePosition().x, track);
                    if (@abs(self.direct_values[index] - value) > 1e-4 and
                        (now - self.last_thruster_adjust >= tune_period or !rl.isMouseButtonDown(.left)))
                    {
                        self.direct_values[index] = value;
                        control.commanded_thrusters = self.direct_values;
                        self.last_thruster_adjust = now;
                    }
                }
            }
        }
        if (!focused or !rl.isMouseButtonDown(.left)) self.direct_thruster_drag = null;

        if (focused and rl.checkCollisionPointRec(rl.getMousePosition(), view3d)) {
            if (rl.isMouseButtonDown(.right)) {
                const delta = rl.getMouseDelta();
                self.orbit_yaw -= delta.x * 0.01;
                self.orbit_pitch = @min(1.35, @max(0.15, self.orbit_pitch - delta.y * 0.01));
            }
            self.orbit_dist = @max(1.5, self.orbit_dist - rl.getMouseWheelMove());
        }

        self.drawScene(world, control, perception, mission_ctx);
        const pose: math.Pose = .{ .pos = perception.estimated_position, .quat = perception.estimated_attitude };
        const euler = math.quaternionToEuler(pose.quat) * @as(math.Vector3f, @splat(180.0 / std.math.pi));
        const attitude = math.quaternionToRotationVector(math.quaternionMul(math.quaternionConjugate(pose.quat), control.target_orientation));
        draw(.{
            .font = self.font,
            .font_percent = self.font_percent,
            .layout = layout,
            .live = true,
            .video_status = .disabled,
            .video = std.mem.zeroes(rl.Texture2D),
            .video_w = 0,
            .video_h = 0,
            .scene = self.scene,
            .chosen_mission = self.chosen_mission,
            .active_mission = active_mission,
            .dropdown_open = self.dropdown_open,
            .mission_pending = self.pending_mission != null,
            .control_ready = true,
            .send_error = false,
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
            .observed = gainsOf(control.odometry),
            .position_error = picture3(control.force_error),
            .attitude_error = picture3(attitude),
            .depth = perception.estimated_depth,
            .depth_ok = perception.position_ok[2],
            .step = mission_ctx.step(),
            .position = picture3(pose.pos),
            .euler_deg = picture3(euler),
            .pose_valid = @reduce(.And, perception.position_ok) and @reduce(.And, perception.attitude_ok),
            .thrusters = thrusters,
            .direct_thruster_count = direct_count,
            .direct_thruster_values = self.direct_values[0..direct_count],
            .direct_thruster_drag = self.direct_thruster_drag,
            .boxes = perception.persistent_yolo_objects_array[0..perception.seen_objects_len],
        });
        rl.endDrawing();
    }

    fn drawScene(
        self: *Gui,
        world: *const World,
        control: *const ControlContext,
        perception: *const perception_mod.PerceptionContext,
        mission_ctx: *const mission.MissionContext,
    ) void {
        const pos = perception.estimated_position;
        const quat = perception.estimated_attitude;
        const sub = toRay(narrow3(pos));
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
        self.meshes.draw(world.states);
        rl.drawLine3D(sub, .{ .x = sub.x, .y = 0, .z = sub.z }, rl.fade(rl.Color.sky_blue, 0.45));
        drawBox(narrow3(pos), narrowQuat(quat), .{ 0.35, 0.8, 0.22 }, rl.Color.sky_blue);
        const nose = math.quaternionRotate(quat, .{ 0, 1, 0 });
        rl.drawLine3D(sub, toRay(narrow3(pos + nose)), rl.Color.orange);
        const command_forward = math.quaternionRotate(self.orientation, .{ 0, 2, 0 });
        drawArrow(narrow3(pos), narrow3(command_forward), 0.02, rl.Color.green);
        const command_move = math.quaternionRotate(self.orientation, self.translation);
        if (@reduce(.Add, command_move * command_move) > 1e-6)
            drawArrow(narrow3(pos), narrow3(command_move * @as(math.Vector3f, @splat(1.2))), 0.045, rl.Color.magenta);
        if (self.command_mission and self.mission_target_initialized) {
            rl.drawSphere(toRay(narrow3(self.mission_position)), 0.18, rl.Color.yellow);
            drawArrow(narrow3(self.mission_position), narrow3(self.mission_look_direction), 0.035, rl.Color.yellow);
        }
        const force_error = math.quaternionRotate(quat, control.force_error);
        if (@reduce(.Add, force_error * force_error) > 1e-6)
            drawArrow(narrow3(pos), narrow3(force_error), 0.03, rl.Color.yellow);

        const objects = perception.persistent_yolo_objects_array[0..perception.seen_objects_len];
        for (objects, 0..) |object, i| {
            if (i == 0) rl.drawLine3D(sub, toRay(narrow3(object.bbox.pose.pos)), rl.fade(rl.Color.ray_white, 0.45));
            var size = narrow3(object.bbox.size);
            for (&size) |*axis| if (axis.* < 0.05) {
                axis.* = 0.3;
            };
            drawBox(narrow3(object.bbox.pose.pos), narrowQuat(object.bbox.pose.quat), size, objectColor(object.cls));
        }
        const goals = mission_ctx.goals[0..@min(mission_ctx.goals_len, mission_ctx.goals.len)];
        for (goals, 0..) |goal, i| {
            const at = toRay(narrow3(goal.position));
            const color_goal = if (i == 0) rl.Color.white else rl.Color.lime;
            if (i + 1 < goals.len)
                rl.drawLine3D(at, toRay(narrow3(goals[i + 1].position)), rl.Color.lime);
            drawArrow(narrow3(goal.position), narrow3(math.quaternionRotate(goal.look_at, control.camera_forward)), 0.015, rl.fade(color_goal, 0.65));
            rl.drawSphere(at, if (i == 0) 0.18 else 0.1, color_goal);
        }
        rl.endMode3D();
        rl.endTextureMode();
        rl.beginDrawing();
    }
};

/// Rows of the TAM in use; the rest of `ControlContext.tam` is zero padding.
fn thrusterCount(control: *const ControlContext) usize {
    var count: usize = 0;
    for (control.tam, 0..) |row, i| {
        if (@reduce(.Or, row != @as(context.Vector6, @splat(0)))) count = i + 1;
    }
    return count;
}

fn readGain(odometry: controller.OdometryPid, index: usize) f64 {
    const values: [6]f64 = switch (index / 6) {
        0 => odometry.kp,
        1 => odometry.ki,
        else => odometry.kd,
    };
    return values[index % 6];
}

fn writeGain(odometry: *controller.OdometryPid, index: usize, value: f64) void {
    const slot = switch (index / 6) {
        0 => &odometry.kp,
        1 => &odometry.ki,
        else => &odometry.kd,
    };
    var values: [6]f64 = slot.*;
    values[index % 6] = value;
    slot.* = values;
}

fn gainsOf(odometry: controller.OdometryPid) [18]f64 {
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

// ---------------------------------------------------------------------------
// 3D scene
// ---------------------------------------------------------------------------

fn toRay(v: [3]f32) rl.Vector3 {
    return .{ .x = v[0], .y = -v[2], .z = -v[1] };
}

fn drawArrow(origin: [3]f32, vector: [3]f32, radius: f32, color_arrow: rl.Color) void {
    const from = toRay(origin);
    const to = toRay(.{ origin[0] + vector[0], origin[1] + vector[1], origin[2] + vector[2] });
    rl.drawCylinderEx(from, to, radius, radius, 8, color_arrow);
    rl.drawSphere(to, radius * 2.5, color_arrow);
}

fn drawBox(pos: [3]f32, quat: [4]f32, size: [3]f32, color_box: rl.Color) void {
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
    for (edges) |edge| rl.drawLine3D(corners[edge[0]], corners[edge[1]], color_box);
}

fn objectColor(cls: u8) rl.Color {
    return rl.colorFromHSV(@floatFromInt((@as(u16, cls) * 47) % 360), 0.75, 0.95);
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

// ---------------------------------------------------------------------------
// Simulator meshes
// ---------------------------------------------------------------------------

const max_index_vertices = std.math.maxInt(u16);

/// Raylib mesh cache and draw path for the simulator scene.
pub const VisualizerMeshCache = struct {
    allocator: std.mem.Allocator,
    entries: []Entry,

    pub fn init(allocator: std.mem.Allocator, scene: *const World) !VisualizerMeshCache {
        var list: std.ArrayList(Entry) = .empty;
        errdefer deinitEntries(allocator, list.items);

        for (scene.objects, 0..) |slot, body_index| {
            const entity = slot.body();
            const collider_head = slot.body().collider_children;
            const collider_count: usize = @intCast(collider_head.count);
            for (0..collider_count) |ki| {
                const collider = compile.childAt(compile.Collider, slot.colliders, slot.link_head_references, collider_head, ki);
                const shape: runtime.Shape = switch (collider.shape) {
                    .box => .box,
                    .sphere => .sphere,
                    .cylinder => .cylinder,
                    .mesh => .{ .mesh = .{
                        .positions = compile.rna.vec3s(slot.positions, collider.vertex_start, collider.vertex_count),
                        .triangles = compile.rna.triangles(slot.triangle_indices, collider.triangle_start, collider.triangle_count),
                    } },
                };
                const entry = makeEntry(allocator, shape, collider, entity.cls, body_index) catch |err| switch (err) {
                    error.MeshTooLarge => {
                        std.log.warn("embedded visualizer skipped a collider mesh ({s})", .{@errorName(err)});
                        continue;
                    },
                    else => return err,
                };
                errdefer entry.deinit(allocator);
                try list.append(allocator, entry);
            }
        }
        return .{ .allocator = allocator, .entries = try list.toOwnedSlice(allocator) };
    }

    pub fn deinit(self: *VisualizerMeshCache) void {
        deinitEntries(self.allocator, self.entries);
        self.allocator.free(self.entries);
        self.* = undefined;
    }

    pub fn draw(self: *const VisualizerMeshCache, bodies: []const runtime.BodyState) void {
        if (bodies.len == 0) return;
        for (self.entries) |entry| {
            if (entry.body_index >= bodies.len) continue;
            const body = bodies[entry.body_index];
            const collider_pose: runtime.Pose = .{ .pos = sim.fromAbi3(entry.collider_pos), .quat = sim.fromAbi4(entry.collider_quat) };
            const world = sim.poseCompose(sim.bodyPose(body), collider_pose);
            const transform = poseMatrix(world);
            rl.drawMesh(entry.mesh, entry.material, transform);
        }
    }
};

const cpu_allocator = std.heap.c_allocator;

const Entry = struct {
    mesh: rl.Mesh,
    material: rl.Material,
    body_index: usize,
    collider_pos: [3]f32,
    collider_quat: [4]f32,

    fn deinit(self: *const Entry, allocator: std.mem.Allocator) void {
        _ = allocator;
        // UnloadMesh frees CPU vertex/index buffers with the C heap (genMesh* and uploadMesh).
        rl.unloadMesh(self.mesh);
        rl.unloadMaterial(self.material);
    }
};

fn deinitEntries(allocator: std.mem.Allocator, entries: []Entry) void {
    for (entries) |*entry| entry.deinit(allocator);
}

fn makeEntry(
    _: std.mem.Allocator,
    shape: runtime.Shape,
    collider: *const compile.Collider,
    cls: u32,
    body_index: usize,
) !Entry {
    var mesh: rl.Mesh = switch (shape) {
        .mesh => |data| try uploadTriangleMesh(data.positions, data.triangles),
        .box => rl.genMeshCube(collider.size[0], collider.size[1], collider.size[2]),
        .sphere => rl.genMeshSphere(collider.size[0], 24, 24),
        .cylinder => rl.genMeshCylinder(collider.size[0], collider.size[2] * 2, 24),
    };
    rl.uploadMesh(&mesh, false);
    errdefer rl.unloadMesh(mesh);

    var material = try rl.loadMaterialDefault();
    material.maps[@intFromEnum(rl.MaterialMapIndex.albedo)].color = entityColor(body_index, @intCast(cls));

    return .{
        .mesh = mesh,
        .material = material,
        .body_index = body_index,
        .collider_pos = collider.pos,
        .collider_quat = collider.quat,
    };
}

fn uploadTriangleMesh(
    positions: []const compile.Vec3f,
    triangles: []const compile.Triangle,
) !rl.Mesh {
    if (positions.len > max_index_vertices) return error.MeshTooLarge;
    const verts = try cpu_allocator.alloc(f32, positions.len * 3);
    errdefer cpu_allocator.free(verts);
    for (positions, 0..) |p, i| {
        verts[i * 3] = p[0];
        verts[i * 3 + 1] = p[1];
        verts[i * 3 + 2] = p[2];
    }

    const indices = try cpu_allocator.alloc(u16, triangles.len * 3);
    errdefer cpu_allocator.free(indices);
    for (triangles, 0..) |tri, fi| {
        if (tri.a >= positions.len or tri.b >= positions.len or tri.c >= positions.len) return error.MeshTooLarge;
        indices[fi * 3] = @intCast(tri.a);
        indices[fi * 3 + 1] = @intCast(tri.b);
        indices[fi * 3 + 2] = @intCast(tri.c);
    }

    var mesh = std.mem.zeroes(rl.Mesh);
    mesh.vertexCount = @intCast(positions.len);
    mesh.triangleCount = @intCast(triangles.len);
    mesh.vertices = verts.ptr;
    mesh.indices = indices.ptr;
    return mesh;
}

fn entityColor(body_index: usize, cls: u8) rl.Color {
    if (body_index == 0) return rl.Color.sky_blue;
    return rl.colorFromHSV(@floatFromInt((@as(u16, cls) * 47) % 360), 0.75, 0.95);
}

fn abiToRay(v: runtime.Vec3) rl.Vector3 {
    return .{ .x = @floatCast(v[0]), .y = @floatCast(-v[2]), .z = @floatCast(-v[1]) };
}

fn poseMatrix(pose: runtime.Pose) rl.Matrix {
    const t = abiToRay(pose.pos);
    const x = abiToRay(math.quaternionRotate(pose.quat, .{ 1, 0, 0 }));
    const y = abiToRay(math.quaternionRotate(pose.quat, .{ 0, 1, 0 }));
    const z = abiToRay(math.quaternionRotate(pose.quat, .{ 0, 0, 1 }));
    return .{
        .m0 = x.x,
        .m4 = y.x,
        .m8 = z.x,
        .m12 = t.x,
        .m1 = x.y,
        .m5 = y.y,
        .m9 = z.y,
        .m13 = t.y,
        .m2 = x.z,
        .m6 = y.z,
        .m10 = z.z,
        .m14 = t.z,
        .m3 = 0,
        .m7 = 0,
        .m11 = 0,
        .m15 = 1,
    };
}

// ---------------------------------------------------------------------------
// Panels
// ---------------------------------------------------------------------------

pub const Status = enum { disabled, connecting, live, ready, stale, unavailable };
pub const Rect = rl.Rectangle;
const bg = color(3, 5, 4, 255);
const sidebar = color(8, 13, 11, 255);
const glass = color(17, 23, 21, 245);
const surface = color(11, 17, 15, 255);
const border = color(63, 101, 107, 180);
const white = color(235, 245, 242, 255);
const muted = color(157, 180, 183, 255);
const teal = color(0, 226, 200, 255);
const blue = color(0, 226, 200, 255);
const amber = color(244, 187, 113, 255);
const red = color(242, 123, 120, 255);
const axis_names = [_][:0]const u8{ "X", "Y", "Z", "ROLL", "PITCH", "YAW" };
const groups = [_][:0]const u8{ "P", "I", "D" };
const gain_max = [_]f64{ 10, 2, 10 };
pub const min_font_percent: u8 = 80;
pub const default_font_percent: u8 = 175;
pub const max_font_percent: u8 = 200;
var font_scale: f32 = @as(f32, @floatFromInt(default_font_percent)) / 100.0;

pub fn adjustFontPercent(current: u8, delta: i16) u8 {
    return @intCast(std.math.clamp(@as(i16, current) + delta, min_font_percent, max_font_percent));
}

fn color(r: u8, g: u8, b: u8, a: u8) rl.Color {
    return .{ .r = r, .g = g, .b = b, .a = a };
}
fn rect(x: f32, y: f32, w: f32, h: f32) Rect {
    return .{ .x = x, .y = y, .width = w, .height = h };
}
fn box(r: Rect, c: rl.Color) void {
    rl.drawRectangleRec(r, c);
}
fn panel(r: Rect) void {
    rl.drawRectangleRounded(r, 0.035, 8, glass);
    rl.drawRectangleRoundedLinesEx(r, 0.035, 8, 1, border);
}
fn text(font: rl.Font, s: [:0]const u8, x: f32, y: f32, size: f32, c: rl.Color) void {
    rl.drawTextEx(font, s, .{ .x = x, .y = y }, size * font_scale, 0.15 * font_scale, c);
}
fn title(font: rl.Font, s: [:0]const u8, r: Rect) void {
    text(font, s, r.x + 14, r.y + 12, 13, muted);
}
fn line(x: f32, y: f32, w: f32) void {
    box(rect(x, y, w, 1), border);
}
fn statusText(s: Status) [:0]const u8 {
    return switch (s) {
        .disabled => "OFF",
        .connecting => "CONNECTING",
        .live => "LIVE",
        .ready => "READY",
        .stale => "STALE",
        .unavailable => "UNAVAILABLE",
    };
}
fn statusColor(s: Status) rl.Color {
    return switch (s) {
        .live, .ready => teal,
        .connecting, .stale => amber,
        .disabled => muted,
        .unavailable => red,
    };
}
fn pill(font: rl.Font, r: Rect, label: [:0]const u8, s: Status) void {
    rl.drawRectangleRounded(r, 0.25, 6, surface);
    rl.drawRectangleRoundedLinesEx(r, 0.25, 6, 1, border);
    rl.drawCircleV(.{ .x = r.x + 10, .y = r.y + r.height / 2 }, 3, statusColor(s));
    const label_text = rl.textFormat("%s %s", .{ label.ptr, statusText(s).ptr });
    const wanted_size = 11 * font_scale;
    const measured = rl.measureTextEx(font, label_text, wanted_size, 0.15 * font_scale);
    const fit = @min(@as(f32, 1), (r.width - 25) / @max(1, measured.x));
    rl.drawTextEx(font, label_text, .{ .x = r.x + 19, .y = r.y + 7 }, wanted_size * fit, 0.15 * font_scale * fit, statusColor(s));
}

pub const Layout = struct {
    video_enabled: bool,
    sidebar: Rect,
    top: Rect,
    content: Rect,
    video: Rect,
    scene: Rect,
    state: Rect,
    thrusters: Rect,
    controls: Rect,
    objects: Rect,
    goals: Rect,
    editor: Rect,
    gains: Rect,
    observed: Rect,
    update: Rect,
    pub fn init(w: f32, h: f32, video_enabled: bool) Layout {
        const gap: f32 = if (w < 1200) 8 else 14;
        const margin: f32 = if (w < 1200) 12 else 20;
        const y: f32 = if (w < 1200) 60 else 70;
        const cw = w - 2 * margin;
        const ch = h - y - margin;
        const lw = @floor((cw - 2 * gap) * 0.40);
        const mw = @floor((cw - 2 * gap) * 0.18);
        const rw = cw - 2 * gap - lw - mw;
        const mx = margin + lw + gap;
        const rx = mx + mw + gap;
        const scene_h = @floor((ch - gap) * 0.49);
        const control_h = @floor((ch - gap) * 0.39);
        const empty = rect(margin, y, 1, 1);
        return .{
            .video_enabled = video_enabled,
            .sidebar = rect(0, 0, 0, h),
            .top = rect(0, 0, w, y - 8),
            .content = rect(margin, y, cw, ch),
            .scene = rect(margin, y, lw, scene_h),
            .video = rect(margin, y + scene_h + gap, lw, ch - scene_h - gap),
            .state = rect(mx, y, mw, ch),
            .thrusters = empty,
            .controls = rect(rx, y, rw, control_h),
            .editor = rect(rx, y, rw, control_h),
            .gains = rect(rx, y + control_h + gap, rw, ch - control_h - gap),
            .objects = empty,
            .goals = empty,
            .observed = empty,
            .update = empty,
        };
    }
    pub fn sceneContent(self: Layout, _: void) Rect {
        const r = self.scene;
        return rect(r.x + 8, r.y + 38, r.width - 16, r.height - 46);
    }

    pub fn pidRect(self: Layout, index: usize) Rect {
        const a = self.gains;
        const left: f32 = 30;
        const gap: f32 = 5;
        const cell = (a.width - left - 12 - 5 * gap) / 6;
        const row = @min(@as(f32, 58), (a.height - 145) / 3);
        return rect(a.x + left + @as(f32, @floatFromInt(index % 6)) * (cell + gap), a.y + 82 + @as(f32, @floatFromInt(index / 6)) * row, cell, 23);
    }
    pub fn resetPidRect(self: Layout) Rect {
        return rect(self.gains.x + self.gains.width - 132, self.gains.y + 8, 120, 25);
    }
    pub fn dropdownRect(self: Layout) Rect {
        return rect(self.controls.x + 12, self.controls.y + 38, self.controls.width - 108, 30);
    }
    pub fn activateRect(self: Layout) Rect {
        return rect(self.controls.x + self.controls.width - 88, self.controls.y + 38, 76, 30);
    }
    pub fn dropdownOption(self: Layout, i: usize) Rect {
        const r = self.dropdownRect();
        return rect(r.x, r.y + r.height + @as(f32, @floatFromInt(i)) * 28, r.width, 28);
    }

    pub fn navRect(self: Layout, i: usize) Rect {
        _ = self;
        return rect(215 + @as(f32, @floatFromInt(i)) * 100, 14, 90, 28);
    }
    pub fn fontButton(self: Layout, increase: bool) Rect {
        return rect(self.top.width - (if (increase) @as(f32, 34) else 104), 15, 25, 27);
    }
    pub fn missionButton(self: Layout, i: usize) Rect {
        return rect(self.editor.x + 12 + @as(f32, @floatFromInt(i)) * 80, self.editor.y + 112, 75, 27);
    }
    pub fn sendButton(self: Layout) Rect {
        return rect(self.editor.x + 12, self.editor.y + self.editor.height - 42, 150, 28);
    }
    pub fn directThrusterSliderRect(self: Layout, index: usize, count: usize) Rect {
        const p = self.controls;
        const label_w: f32 = 30;
        const value_w: f32 = 48;
        const track_x = p.x + 12 + label_w;
        const track_w = @max(40, p.width - 24 - label_w - value_w);
        const top = p.y + 112;
        const row_h = @min(@as(f32, 30), (p.height - 150) / @as(f32, @floatFromInt(@max(count, 1))));
        return rect(track_x, top + @as(f32, @floatFromInt(index)) * row_h + 8, track_w, 14);
    }
    pub fn directThrusterZeroRect(self: Layout) Rect {
        return rect(self.controls.x + 12, self.controls.y + self.controls.height - 38, 108, 26);
    }
};

pub fn thrusterSliderValue(mouse_x: f32, track: Rect) f32 {
    const ratio = std.math.clamp((mouse_x - track.x) / track.width, 0, 1);
    return ratio * 2 - 1;
}

pub const Data = struct {
    font: rl.Font,
    font_percent: u8,
    layout: Layout,
    live: bool,
    video_status: Status,
    video: rl.Texture2D,
    video_w: i32,
    video_h: i32,
    scene: rl.RenderTexture2D,
    chosen_mission: mission.MissionId,
    active_mission: mission.MissionId,
    dropdown_open: bool,
    mission_pending: bool,
    control_ready: bool,
    send_error: bool,
    command_mission: bool,
    direct_thrusters: bool,
    mission_kind: mission.MissionKind,
    mission_maneuver: mission.MissionManeuver,
    mission_position: [3]f64,
    mission_look: [3]f64,
    mission_class: u8,
    target_initialized: bool,
    mission_sent: bool,
    tune_sent: bool,
    tune_selection: usize,
    requested: [18]f64,
    observed: [18]f64,
    position_error: [3]f64,
    attitude_error: [3]f64,
    depth: f64,
    depth_ok: bool,
    step: []const u8,
    position: [3]f64,
    euler_deg: [3]f64,
    pose_valid: bool,
    thrusters: []const f64,
    direct_thruster_count: usize,
    direct_thruster_values: []const f64,
    direct_thruster_drag: ?usize,
    boxes: []const context.Object,
};

fn runtimeName(mission_id: mission.MissionId) [:0]const u8 {
    return switch (mission_id) {
        .prequalify_coco => "Coco",
        .prequalify_robosub => "RoboSub PQ",
        .teleop => "Teleop",
        .mission_control => "Command Mission",
        .thruster_control => "Direct Thrusters",
    };
}

fn button(font: rl.Font, r: Rect, label: [:0]const u8, active: bool) void {
    rl.drawRectangleRounded(r, 0.18, 6, if (active) teal else surface);
    rl.drawRectangleRoundedLinesEx(r, 0.18, 6, 1, border);
    text(font, label, r.x + 10, r.y + 9, 12, if (active) bg else white);
}
fn frameContent(d: Data, r: Rect) void {
    const src = rect(0, 0, @floatFromInt(d.scene.texture.width), -@as(f32, @floatFromInt(d.scene.texture.height)));
    rl.drawTexturePro(d.scene.texture, src, r, .{ .x = 0, .y = 0 }, 0, rl.Color.white);
}
fn scenePanel(d: Data, r: Rect) void {
    const panelrect = rect(r.x - 8, r.y - 38, r.width + 16, r.height + 46);
    panel(panelrect);
    title(d.font, "3D SCENE", panelrect);
    if (d.live) {
        frameContent(d, r);
        box(rect(r.x + 4, r.y + 4, @min(r.width - 8, 285), 55), color(9, 17, 24, 210));
        text(d.font, "Right drag: orbit  |  Wheel: zoom", r.x + 8, r.y + 8, 11, muted);
        text(d.font, "Blue: vehicle  Orange: nose  Green: command", r.x + 8, r.y + 24, 11, muted);
        text(d.font, "Pink: movement  Yellow: error  Lime: goals", r.x + 8, r.y + 40, 11, muted);
    } else {
        box(r, color(10, 25, 33, 255));
        text(d.font, "Telemetry unavailable", r.x + 16, r.y + r.height / 2 - 12, 16, amber);
    }
}
fn videoPanel(d: Data, p: Rect) void {
    panel(p);
    title(d.font, "FORWARD CAMERA", p);
    const r = rect(p.x + 8, p.y + 38, p.width - 16, p.height - 46);
    box(r, color(10, 25, 33, 255));
    if (d.video_status != .live or d.video_w <= 0 or d.video_h <= 0) {
        text(d.font, if (d.video_status == .disabled) "Video disabled" else if (d.video_status == .stale) "Video frames are stale" else if (d.video_status == .unavailable) "Video unavailable" else "Waiting for video", r.x + 16, r.y + r.height / 2 - 12, 16, amber);
        return;
    }
    const vw: f32 = @floatFromInt(d.video_w);
    const vh: f32 = @floatFromInt(d.video_h);
    const scale = @min(r.width / vw, r.height / vh);
    const dest = rect(r.x + (r.width - vw * scale) / 2, r.y + (r.height - vh * scale) / 2, vw * scale, vh * scale);
    rl.drawTexturePro(d.video, rect(0, 0, vw, vh), dest, .{ .x = 0, .y = 0 }, 0, rl.Color.white);
    if (d.live) for (d.boxes) |b| {
        if (b.bottom_right.x < b.top_left.x or b.bottom_right.y < b.top_left.y) continue;
        const x0 = @min(@as(f32, @floatFromInt(b.top_left.x)), vw);
        const y0 = @min(@as(f32, @floatFromInt(b.top_left.y)), vh);
        const x1 = @min(@as(f32, @floatFromInt(b.bottom_right.x)), vw);
        const y1 = @min(@as(f32, @floatFromInt(b.bottom_right.y)), vh);
        rl.drawRectangleLinesEx(rect(dest.x + x0 * scale, dest.y + y0 * scale, (x1 - x0) * scale, (y1 - y0) * scale), 2, teal);
    };
}
fn drawThrusterBars(d: Data, p: Rect, top_y: f32) void {
    if (!d.live) return;
    if (d.thrusters.len == 0) {
        text(d.font, "No thruster data", p.x + 10, top_y, 11, muted);
        return;
    }
    const count = d.thrusters.len;
    const usable = @max(0, p.y + p.height - top_y - 16);
    const step = @min(@as(f32, 24), usable / @as(f32, @floatFromInt(@max(count, 1))));
    for (d.thrusters, 0..) |v, i| {
        const yy = top_y + 4 + @as(f32, @floatFromInt(i)) * step;
        const start = p.x + 37;
        const end = p.x + p.width - 45;
        const mid = (start + end) / 2;
        text(d.font, rl.textFormat("T%d", .{@as(c_int, @intCast(i))}), p.x + 12, yy, 11, muted);
        box(rect(start, yy + 7, @max(1, end - start), 1), border);
        box(rect(mid, yy + 2, 1, 12), muted);
        const width = @min(@as(f32, 1), @as(f32, @floatCast(@abs(v)))) * (end - start) / 2;
        box(rect(if (v < 0) mid - width else mid, yy + 3, @max(1, width), 8), blue);
        text(d.font, rl.textFormat("%+.2f", .{v}), end + 4, yy, 10, white);
    }
}
fn statePanel(d: Data, p: Rect) void {
    panel(p);
    title(d.font, "VEHICLE MEASUREMENTS", p);
    if (!d.live) {
        text(d.font, "Telemetry unavailable", p.x + 10, p.y + 40, 12, amber);
        return;
    }
    var buf: [mission.step_text_len + 1]u8 = undefined;
    const n = @min(d.step.len, mission.step_text_len);
    @memcpy(buf[0..n], d.step[0..n]);
    buf[n] = 0;
    text(d.font, "DEPTH", p.x + 10, p.y + 36, 10, muted);
    text(d.font, if (d.depth_ok) rl.textFormat("%.2f m", .{d.depth}) else "--", p.x + 10, p.y + 51, 18, white);
    text(d.font, "MISSION STEP", p.x + 10, p.y + 76, 10, muted);
    text(d.font, if (n > 0) buf[0..n :0] else "--", p.x + 10, p.y + 91, 11, white);
    text(d.font, "POSITION X / Y / Z (m)", p.x + 10, p.y + 116, 10, muted);
    text(d.font, rl.textFormat("%.2f  %.2f  %.2f", .{ d.position[0], d.position[1], d.position[2] }), p.x + 10, p.y + 132, 11, white);
    text(d.font, "ROLL / PITCH / YAW (deg)", p.x + 10, p.y + 157, 10, muted);
    text(d.font, rl.textFormat("%.1f  %.1f  %.1f", .{ d.euler_deg[0], d.euler_deg[1], d.euler_deg[2] }), p.x + 10, p.y + 173, 11, white);
    const pose_y: f32 = 198;
    if (p.height > pose_y + 14) text(d.font, if (d.pose_valid) "Pose valid" else "Pose validity incomplete", p.x + 10, p.y + pose_y, 10, teal);
    const thrusters_top = p.y + 222;
    if (p.height > thrusters_top - p.y + 24) {
        line(p.x + 10, thrusters_top - 10, p.width - 20);
        text(d.font, "THRUSTERS", p.x + 10, thrusters_top, 10, muted);
        drawThrusterBars(d, p, thrusters_top + 14);
    }
}
fn drawDirectThrusterSliders(d: Data, p: Rect) void {
    const count = d.direct_thruster_count;
    if (count == 0) {
        text(d.font, "No thrusters configured", p.x + 12, p.y + 120, 11, muted);
        return;
    }
    text(d.font, "Drag sliders (-1 to 1)", p.x + 12, p.y + 116, 10, muted);
    for (0..count) |i| {
        const track = d.layout.directThrusterSliderRect(i, count);
        const value: f64 = if (i < d.direct_thruster_values.len) d.direct_thruster_values[i] else 0;
        const label_y = track.y - 2;
        text(d.font, rl.textFormat("T%d", .{@as(c_int, @intCast(i + 1))}), p.x + 12, label_y, 11, muted);
        box(track, surface);
        rl.drawRectangleLinesEx(track, 1, if (d.direct_thruster_drag == i) teal else border);
        const mid = track.x + track.width / 2;
        box(rect(mid - 0.5, track.y - 1, 1, track.height + 2), muted);
        const half = track.width / 2;
        const fill = @min(half, @as(f32, @floatCast(@abs(value))) * half);
        if (fill > 0.5) {
            box(rect(if (value < 0) mid - fill else mid, track.y + 2, fill, track.height - 4), teal);
        }
        const knob_x = mid + @as(f32, @floatCast(value)) * half - 4;
        rl.drawCircleV(.{ .x = knob_x, .y = track.y + track.height / 2 }, 5, if (d.direct_thruster_drag == i) white else teal);
        const value_x = track.x + track.width + 6;
        text(d.font, rl.textFormat("%+.2f", .{value}), value_x, label_y, 10, white);
        if (d.live and i < d.thrusters.len) {
            text(d.font, rl.textFormat("O%+.2f", .{d.thrusters[i]}), value_x, label_y + 14, 9, muted);
        }
    }
    button(d.font, d.layout.directThrusterZeroRect(), "All zero", d.live);
}
fn topbar(d: Data) void {
    const l = d.layout;
    box(l.top, sidebar);
    text(d.font, "A", 16, 13, 20, teal);
    text(d.font, "AUTONOMY VIEWER", 42, 14, 15, white);
    button(d.font, l.navRect(0), "Runtime", true);
    const sx = @max(@as(f32, 545), l.top.width - 470);
    pill(d.font, rect(sx, 14, 108, 28), "TLM", if (d.live) .live else .connecting);
    pill(d.font, rect(sx + 113, 14, 120, 28), "VIDEO", d.video_status);
    pill(d.font, rect(sx + 238, 14, 112, 28), "SEND", if (!d.control_ready or d.send_error) .unavailable else .ready);
    button(d.font, l.fontButton(false), "-", false);
    button(d.font, l.fontButton(true), "+", false);
    text(d.font, rl.textFormat("%d%%", .{@as(c_int, d.font_percent)}), l.top.width - 75, 22, 10, white);
}

fn dashboard(d: Data) void {
    const l = d.layout;
    scenePanel(d, l.sceneContent({}));
    videoPanel(d, l.video);
    statePanel(d, l.state);
    const p = l.controls;
    panel(p);
    title(d.font, "CONTROL MODE", p);
    button(d.font, l.dropdownRect(), runtimeName(d.chosen_mission), false);
    text(d.font, "v", l.dropdownRect().x + l.dropdownRect().width - 18, l.dropdownRect().y + 8, 12, muted);
    button(d.font, l.activateRect(), "Activate", true);
    text(d.font, if (!d.live) "Confirmed: unavailable" else rl.textFormat("Confirmed: %s", .{runtimeName(d.active_mission).ptr}), p.x + 12, p.y + 77, 11, if (d.live and !d.mission_pending) teal else amber);
    if (d.mission_pending) text(d.font, "Request sent; awaiting telemetry", p.x + 12, p.y + 94, 10, amber);
    if (d.command_mission) {
        button(d.font, l.missionButton(0), "Point P", d.mission_kind == .point);
        button(d.font, l.missionButton(1), "Object O", d.mission_kind == .object);
        text(d.font, if (d.mission_kind == .point) (if (d.target_initialized) rl.textFormat("Target: %.2f  %.2f  %.2f m", .{ d.mission_position[0], d.mission_position[1], d.mission_position[2] }) else "Target: waiting for telemetry") else rl.textFormat("Class %d  %s", .{ @as(c_uint, d.mission_class), @tagName(d.mission_maneuver).ptr }), p.x + 12, p.y + 147, 11, white);
        text(d.font, if (d.mission_kind == .point) "WASD / RF target  |  Arrows look" else "Q / E class  |  M / B / C maneuver", p.x + 12, p.y + 166, 10, muted);
        button(d.font, l.sendButton(), "Send command", false);
        text(d.font, if (d.mission_sent) "Sent locally; receipt unconfirmed" else "Enter to send; receipt unconfirmed", p.x + 168, p.y + p.height - 34, 10, muted);
    } else if (d.direct_thrusters) {
        if (!d.live) {
            text(d.font, "Direct thrusters need live telemetry", p.x + 12, p.y + 116, 11, amber);
        } else {
            drawDirectThrusterSliders(d, p);
        }
    } else if (d.active_mission == .teleop) {
        text(d.font, "TELEOPERATION", p.x + 12, p.y + 116, 11, teal);
        text(d.font, "W / S forward / back     A / D left / right", p.x + 12, p.y + 137, 11, white);
        text(d.font, "R / F down / up           Arrows yaw / pitch", p.x + 12, p.y + 158, 11, white);
        text(d.font, "I / K roll", p.x + 12, p.y + 179, 11, white);
    } else {
        text(d.font, "Configured mission running", p.x + 12, p.y + 120, 12, white);
        text(d.font, "Mission step is shown in measurements", p.x + 12, p.y + 142, 10, muted);
    }
    const g = l.gains;
    panel(g);
    title(d.font, "ODOMETRY PID TUNING", g);
    text(d.font, "Immediate updates  |  drag or Z / X", g.x + 12, g.y + 34, 10, amber);
    button(d.font, l.resetPidRect(), "RESET ALL TO ZERO", d.live);
    for (0..6) |axis| {
        const r = l.pidRect(axis);
        text(d.font, axis_names[axis], r.x + 2, r.y - 18, 10, muted);
    }
    for (0..18) |i| {
        const r = l.pidRect(i);
        if (i % 6 == 0) text(d.font, groups[i / 6], g.x + 10, r.y + 4, 12, teal);
        box(r, surface);
        rl.drawRectangleLinesEx(r, 1, if (i == d.tune_selection) teal else border);
        text(d.font, if (d.live) rl.textFormat("%.2f", .{d.requested[i]}) else "--", r.x + 4, r.y + 5, 11, white);
        box(rect(r.x, r.y + r.height - 2, r.width * if (d.live) @as(f32, @floatCast(std.math.clamp(d.requested[i] / gain_max[i / 6], 0, 1))) else 0, 2), teal);
    }
    if (d.live) {
        text(d.font, rl.textFormat("Position error (m): %+.2f  %+.2f  %+.2f", .{ d.position_error[0], d.position_error[1], d.position_error[2] }), g.x + 12, g.y + g.height - 90, 10, muted);
        text(d.font, rl.textFormat("Attitude error: %+.2f  %+.2f  %+.2f", .{ d.attitude_error[0], d.attitude_error[1], d.attitude_error[2] }), g.x + 12, g.y + g.height - 72, 10, muted);
    }
    const footer_y = g.y + g.height - 46;
    text(d.font, if (d.live) rl.textFormat("Selected %s / %s   Requested %.2f", .{ groups[d.tune_selection / 6].ptr, axis_names[d.tune_selection % 6].ptr, d.requested[d.tune_selection] }) else "Requested gains unavailable", g.x + 12, footer_y, 10, white);
    text(d.font, if (d.live) rl.textFormat("Observed %.2f  |  receipt unconfirmed  |  Runtime: direct control", .{d.observed[d.tune_selection]}) else "Telemetry unavailable; tuning disabled", g.x + 12, footer_y + 18, 10, muted);
    if (d.dropdown_open) {
        const modes = @typeInfo(mission.MissionId).@"enum".field_names;
        for (modes, 0..) |_, i| {
            const mode: mission.MissionId = @enumFromInt(i);
            button(d.font, l.dropdownOption(i), runtimeName(mode), d.chosen_mission == mode);
        }
    }
}
pub fn draw(d: Data) void {
    font_scale = @as(f32, @floatFromInt(d.font_percent)) / 100.0;
    rl.clearBackground(bg);
    topbar(d);
    dashboard(d);
}

pub fn pidSliderValue(index: usize, mouse_x: f32, layout: Layout) f64 {
    const cell = layout.pidRect(index);
    const ratio = std.math.clamp((mouse_x - cell.x) / cell.width, 0, 1);
    return ratio * gain_max[index / 6];
}

test "workspace layouts stay within supported window sizes" {
    if (!simulator_enabled) return error.SkipZigTest;
    for ([_][2]f32{ .{ 1000, 700 }, .{ 1280, 1000 }, .{ 1920, 1080 } }) |size| {
        const l = Layout.init(size[0], size[1], true);
        const panels = [_]Rect{ l.video, l.scene, l.state, l.thrusters, l.controls, l.objects, l.goals, l.editor, l.gains, l.observed, l.update, l.sceneContent({}) };
        for (panels) |p| {
            try std.testing.expect(p.width > 0 and p.height > 0);
            try std.testing.expect(p.x >= 0 and p.y >= 0);
            try std.testing.expect(p.x + p.width <= size[0] and p.y + p.height <= size[1]);
        }
        for (0..18) |i| {
            const r = l.pidRect(i);
            try std.testing.expect(r.x >= l.gains.x and r.y >= l.gains.y);
            try std.testing.expect(r.x + r.width <= l.gains.x + l.gains.width);
            try std.testing.expect(r.y + r.height + 16 <= l.gains.y + l.gains.height);
            if (i % 6 != 0) try std.testing.expect(l.pidRect(i - 1).x + l.pidRect(i - 1).width <= r.x);
        }
    }
}
