//! Bottom-strip manual drive UI for unified rover-viewer.
const std = @import("std");
const rl = @import("raylib");
const Rover = @import("mobile/MobileRobot.zig");
const Ui = @import("RoverViewerTheme.zig");
const Theme = Ui.Theme;
const Layout = Ui.Layout;

const names = [_][:0]const u8{ "Left", "Right", "Steer" };

pub const State = struct {
    mode: Rover.ManualMode = .actuators,
    enabled: bool = false,
    values: [3]f32 = @splat(0),
    drag: ?usize = null,
};

pub fn input(state: *State, layout: Layout, typing: bool, connected: bool, focus: bool) void {
    if (typing or !focus) return;
    const mouse = rl.getMousePosition();
    const pressed = rl.isMouseButtonPressed(.left);
    if (!typing and rl.isKeyPressed(.one)) {
        state.mode = .actuators;
        state.drag = null;
    }
    if (!typing and rl.isKeyPressed(.two)) {
        state.mode = .teleop;
        state.drag = null;
    }
    if (pressed) {
        if (rl.checkCollisionPointRec(mouse, layout.mode_actuators)) {
            state.mode = .actuators;
            state.drag = null;
        } else if (rl.checkCollisionPointRec(mouse, layout.mode_teleop)) {
            state.mode = .teleop;
            state.drag = null;
        }
    }
    if (!connected) {
        state.enabled = false;
        state.values = .{ 0, 0, 0 };
        return;
    }
    if (!typing and rl.isKeyPressed(.e)) state.enabled = !state.enabled;
    if (!state.enabled) state.values = .{ 0, 0, 0 };
    if (state.mode == .actuators and state.enabled and pressed) {
        for (0..3) |i| {
            if (rl.checkCollisionPointRec(mouse, layout.manualSlider(i))) state.drag = i;
        }
    }
    if (!rl.isMouseButtonDown(.left)) state.drag = null;
    if (state.drag) |i| {
        if (state.enabled and state.mode == .actuators) {
            const rect = layout.manualSlider(i);
            state.values[i] = std.math.clamp((mouse.x - rect.x) / rect.width * 2 - 1, -1, 1);
        }
    }
}

pub fn directionInput(mouse: rl.Vector2, layout: Layout) Rover.TeleopCommand {
    const pad = layout.direction_pad;
    if (rl.isMouseButtonDown(.left) and rl.checkCollisionPointRec(mouse, pad)) {
        const x = (mouse.x - pad.x) / pad.width;
        const y = (mouse.y - pad.y) / pad.height;
        const forward = 1 - 2 * y;
        return .{
            .forward = if (@abs(forward) < 0.1) 0 else forward,
            .left = 1 - 2 * x,
        };
    }
    return .{
        .forward = keyAxis(.up, .down),
        .left = keyAxis(.left, .right),
    };
}

fn keyAxis(positive: rl.KeyboardKey, negative: rl.KeyboardKey) f32 {
    return @as(f32, if (rl.isKeyDown(positive)) 1 else 0) - @as(f32, if (rl.isKeyDown(negative)) 1 else 0);
}

pub fn draw(state: *const State, layout: Layout, rover: Rover.RoverTelemetryRow, direction: Rover.TeleopCommand, connected: bool, driving: bool) void {
    Theme.panel(layout.manual);
    rl.drawText("Manual drive", @intFromFloat(layout.manual.x + 14), @intFromFloat(layout.manual.y + 12), 16, Theme.text);
    drawModeButton(layout.mode_actuators, "Actuators (1)", state.mode == .actuators);
    drawModeButton(layout.mode_teleop, "Teleop (2)", state.mode == .teleop);
    const st = layout.manual_status;
    rl.drawText(if (driving) "Driving" else if (state.enabled) "Enabled — press E to disable" else "Disabled — press E to enable", @intFromFloat(st.x), @intFromFloat(st.y), 15, if (state.enabled) Theme.teal else Theme.muted);
    rl.drawText("Hold Space while enabled to send commands", @intFromFloat(st.x), @intFromFloat(st.y + 24), 14, Theme.muted);

    const actual = rover.direct;
    const reporting = connected and rover.direct_active;
    const sliders_active = state.mode == .actuators;
    const pad_active = state.mode == .teleop;

    for (0..3) |i| {
        const rect = layout.manualSlider(i);
        const y: i32 = @intFromFloat(rect.y);
        rl.drawText(names[i], @intFromFloat(layout.manual.x + 32), y + 2, 15, if (sliders_active) Theme.text else Theme.muted);
        Theme.surfaceBox(rect);
        const knob = if (sliders_active and state.enabled) Theme.accent else Theme.muted;
        rl.drawCircle(@intFromFloat(rect.x + (state.values[i] + 1) * rect.width / 2), y + 8, 8, knob);
        const val_x = rect.x + rect.width + 20;
        rl.drawText(rl.textFormat("%+.2f", .{@as(f64, state.values[i])}), @intFromFloat(val_x), y + 1, 15, Theme.muted);
        if (sliders_active and reporting) {
            const out = switch (i) {
                0 => actual.left,
                1 => actual.right,
                else => actual.steering,
            };
            rl.drawText(rl.textFormat("sent %+.2f", .{@as(f64, out)}), @intFromFloat(val_x + 72), y + 1, 14, Theme.muted);
        }
    }

    drawDirectionPad(layout.direction_pad, direction, driving and pad_active, pad_active and state.enabled);

    const status_text: [:0]const u8 = if (!connected) "No live rover status" else switch (rover.manual_mode) {
        .none => "No manual command active",
        .actuators => "Rover: independent motor commands",
        .teleop => "Rover: direction pad commands",
    };
    rl.drawText(status_text, @intFromFloat(st.x), @intFromFloat(st.y + 56), 15, Theme.muted);
    if (pad_active and reporting) {
        rl.drawText(rl.textFormat("Wheels L %+.2f  R %+.2f", .{ @as(f64, actual.left), @as(f64, actual.right) }), @intFromFloat(st.x), @intFromFloat(st.y + 80), 15, Theme.text);
        rl.drawText(rl.textFormat("Speed %.2f m/s", .{rover.speed_mps}), @intFromFloat(st.x), @intFromFloat(st.y + 102), 14, Theme.muted);
    }
}

fn drawModeButton(rect: rl.Rectangle, label: [:0]const u8, active: bool) void {
    Theme.button(rect, label, true, active);
}

fn drawDirectionPad(pad: rl.Rectangle, direction: Rover.TeleopCommand, driving: bool, enabled: bool) void {
    Theme.surfaceBox(pad);
    const center: rl.Vector2 = .{ .x = pad.x + pad.width / 2, .y = pad.y + pad.height / 2 };
    const target: rl.Vector2 = .{
        .x = center.x - direction.left * (pad.width / 2 - 10),
        .y = center.y - direction.forward * (pad.height / 2 - 10),
    };
    const color = if (driving) Theme.accent else if (enabled) Theme.muted else Theme.border;
    rl.drawLineV(.{ .x = center.x, .y = pad.y }, .{ .x = center.x, .y = pad.y + pad.height }, Theme.border);
    rl.drawLineV(.{ .x = pad.x, .y = center.y }, .{ .x = pad.x + pad.width, .y = center.y }, Theme.border);
    if (enabled or driving) {
        rl.drawLineV(center, target, color);
        rl.drawCircleV(target, 6, color);
    }
}