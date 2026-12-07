//! Laptop-side preview reader and renderer. The stream carries no control.
const std = @import("std");
const rl = @import("raylib");
const Io = std.Io;
const Rover = @import("mobile/MobileRobot.zig");
const PreviewWire = @import("rover_vision/Preview.zig");
const Ui = @import("RoverViewerTheme.zig");
const Theme = Ui.Theme;
const Layout = Ui.Layout;

const max_datagram = PreviewWire.max_datagram;
const preview_width = PreviewWire.preview_width;
const preview_height = PreviewWire.preview_height;
const allocator = std.heap.page_allocator;

const Header = struct {
    session: u64,
    seq: u64,
    jpeg_len: usize,

    fn decode(packet: []const u8) !Header {
        if (packet.len < PreviewWire.header_size) return error.InvalidPreview;
        if (!std.mem.eql(u8, packet[0..4], "RVP2")) return error.InvalidPreview;
        const jpeg_len = std.mem.readInt(u32, packet[20..24], .little);
        const result: Header = .{
            .session = std.mem.readInt(u64, packet[4..12], .little),
            .seq = std.mem.readInt(u64, packet[12..20], .little),
            .jpeg_len = jpeg_len,
        };
        if (result.session == 0 or result.seq == 0 or jpeg_len < 4 or jpeg_len > PreviewWire.max_jpeg) return error.InvalidPreview;
        if (packet.len < PreviewWire.header_size + jpeg_len) return error.InvalidPreview;
        return result;
    }
};

const Frame = struct {
    header: Header,
    rgb: rl.Image,

    fn destroy(self: *Frame) void {
        rl.unloadImage(self.rgb);
        allocator.destroy(self);
    }
};

pub const Preview = struct {
    pending: std.atomic.Value(?*Frame) = .init(null),
    stopping: std.atomic.Value(bool) = .init(false),
    thread: ?std.Thread = null,

    pub fn start(self: *Preview, io: Io, bind: Io.net.IpAddress, filter_rover: ?Io.net.Ip4Address) !void {
        if (bind != .ip4) return error.UnsupportedAddressFamily;
        self.thread = try std.Thread.spawn(.{}, run, .{ self, io, bind, filter_rover });
    }

    pub fn close(self: *Preview) void {
        self.stopping.store(true, .release);
        if (self.thread) |thread| thread.join();
        if (self.pending.swap(null, .acq_rel)) |frame| frame.destroy();
    }

    fn run(self: *Preview, io: Io, bind: Io.net.IpAddress, filter_rover: ?Io.net.Ip4Address) void {
        const socket = bind.bind(io, .{ .mode = .dgram, .protocol = .udp }) catch return;
        defer socket.close(io);
        var buf: [max_datagram]u8 = undefined;
        const timeout: Io.Timeout = .{ .duration = .{ .clock = .awake, .raw = .fromMilliseconds(250) } };
        while (!self.stopping.load(.acquire)) {
            const message = socket.receiveTimeout(io, &buf, timeout) catch continue;
            if (message.from != .ip4) continue;
            if (filter_rover) |want| {
                if (!std.mem.eql(u8, &message.from.ip4.bytes, &want.bytes)) continue;
            }
            const packet = message.data;
            const header = Header.decode(packet) catch continue;
            const jpeg = packet[PreviewWire.header_size .. PreviewWire.header_size + header.jpeg_len];
            const rgb = rl.loadImageFromMemory(".jpg", jpeg) catch continue;
            if (rgb.width != preview_width or rgb.height != preview_height) {
                rl.unloadImage(rgb);
                continue;
            }
            const frame = allocator.create(Frame) catch {
                rl.unloadImage(rgb);
                continue;
            };
            frame.* = .{ .header = header, .rgb = rgb };
            if (self.pending.swap(frame, .acq_rel)) |old| old.destroy();
        }
    }
};

const Overlay = struct {
    detections: Rover.MobileFrame.DetectionFrame = .{},
    target_locked: bool = false,
};

pub const Action = union(enum) {
    none,
    follow,
    cancel,
    propose,
    filters: Rover.VisionFilters,
    follow_tune: Rover.Follow.FollowTune,
};

pub const prompt_max = 160;

const filter_count: usize = 5;
const filter_specs = [_]struct { label: [:0]const u8, min: f32, max: f32 }{
    .{ .label = "Brightness", .min = -1, .max = 1 },
    .{ .label = "Contrast", .min = 0.5, .max = 1.5 },
    .{ .label = "Saturation", .min = 0, .max = 2 },
    .{ .label = "Hue", .min = -30, .max = 30 },
    .{ .label = "Gamma", .min = 0.6, .max = 1.6 },
};

const follow_count: usize = 11;
const follow_specs = [_]struct { label: [:0]const u8, min: f32, max: f32 }{
    .{ .label = "Steer Kp", .min = 0, .max = 8 },
    .{ .label = "Steer Ki", .min = -3, .max = 3 },
    .{ .label = "Steer Kd", .min = -3, .max = 3 },
    .{ .label = "Left Kp", .min = -2, .max = 2 },
    .{ .label = "Left Ki", .min = -2, .max = 2 },
    .{ .label = "Left Kd", .min = -2, .max = 2 },
    .{ .label = "Right Kp", .min = -2, .max = 2 },
    .{ .label = "Right Ki", .min = -2, .max = 2 },
    .{ .label = "Right Kd", .min = -2, .max = 2 },
    .{ .label = "Speed m/s", .min = 0.02, .max = 0.2 },
    .{ .label = "Max turn", .min = 0.3, .max = 3 },
};

pub const SideTab = enum { plan, tune, pid };

pub const Panel = struct {
    tab: SideTab = .plan,
    filters: Rover.VisionFilters = .{},
    follow_tune: Rover.Follow.FollowTune = .{},
    filter_drag: ?usize = null,
    follow_drag: ?usize = null,
    received: f64 = -10,
    header: ?Header = null,
    rgb: ?rl.Texture2D = null,
    cache: [8]Overlay = @splat(.{}),
    next: usize = 0,
    prompt: [prompt_max]u8 = @splat(0),
    prompt_len: usize = 0,
    prompt_focus: bool = false,

    pub fn editing(self: *const Panel) bool {
        return self.prompt_focus;
    }

    pub fn promptText(self: *const Panel) []const u8 {
        return self.prompt[0..self.prompt_len];
    }

    pub fn clear(self: *Panel) void {
        if (self.rgb) |texture| rl.unloadTexture(texture);
        self.rgb = null;
        self.header = null;
    }

    pub fn observe(self: *Panel, preview: *Preview, status: Rover.RoverTelemetryRow, now: f64) void {
        if (status.detections.session != 0) {
            const item = Overlay{ .detections = status.detections, .target_locked = status.follow.target_valid };
            for (&self.cache) |*old| {
                if (old.detections.session == item.detections.session and old.detections.seq == item.detections.seq) {
                    old.* = item;
                    break;
                }
            } else {
                self.cache[self.next] = item;
                self.next = (self.next + 1) % self.cache.len;
            }
        }
        if (preview.pending.swap(null, .acq_rel)) |frame| {
            defer frame.destroy();
            self.clear();
            self.rgb = rl.loadTextureFromImage(frame.rgb) catch null;
            self.header = frame.header;
            self.received = now;
        }
        if (self.filter_drag == null and !Rover.VisionFilters.eql(self.filters, status.vision_filters)) {
            self.filters = status.vision_filters;
        }
        if (self.follow_drag == null and !Rover.Follow.FollowTune.eql(self.follow_tune, status.follow_tune)) {
            self.follow_tune = status.follow_tune;
        }
    }

    pub fn input(self: *Panel, status: Rover.RoverTelemetryRow, connected: bool, layout: Layout) Action {
        const pressed = rl.isMouseButtonPressed(.left);
        const mouse = rl.getMousePosition();
        if (pressed) self.prompt_focus = rl.checkCollisionPointRec(mouse, layout.prompt);
        if (self.prompt_focus) self.editPrompt();
        if (pressed) {
            const tab_hit = rl.checkCollisionPointRec(mouse, layout.tabs[0]) or rl.checkCollisionPointRec(mouse, layout.tabs[1]) or rl.checkCollisionPointRec(mouse, layout.tabs[2]);
            if (rl.checkCollisionPointRec(mouse, layout.tabs[0])) self.tab = .plan;
            if (rl.checkCollisionPointRec(mouse, layout.tabs[1])) self.tab = .tune;
            if (rl.checkCollisionPointRec(mouse, layout.tabs[2])) self.tab = .pid;
            if (tab_hit) self.prompt_focus = false;
        }
        if (!self.prompt_focus and rl.isKeyPressed(.t)) self.tab = .tune;
        if (!self.prompt_focus and rl.isKeyPressed(.p)) self.tab = .pid;
        if (self.tab == .pid and connected and !self.prompt_focus) {
            if (pressed) {
                if (rl.checkCollisionPointRec(mouse, layout.resetFollow())) {
                    self.follow_tune = .{};
                    return .{ .follow_tune = self.follow_tune };
                }
                for (0..follow_count) |i| {
                    if (rl.checkCollisionPointRec(mouse, layout.followSlider(i))) self.follow_drag = i;
                }
            }
            if (!rl.isMouseButtonDown(.left)) self.follow_drag = null;
            if (self.follow_drag) |i| {
                setFollowFromMouse(&self.follow_tune, layout.followSlider(i), i, mouse.x);
                return .{ .follow_tune = self.follow_tune.clamp() };
            }
        }
        if (self.tab == .tune and connected and !self.prompt_focus) {
            if (pressed) {
                if (rl.checkCollisionPointRec(mouse, layout.resetFilters())) {
                    self.filters = .{};
                    return .{ .filters = self.filters };
                }
                for (0..filter_count) |i| {
                    if (rl.checkCollisionPointRec(mouse, layout.filterSlider(i))) self.filter_drag = i;
                }
            }
            if (!rl.isMouseButtonDown(.left)) self.filter_drag = null;
            if (self.filter_drag) |i| {
                setFilterFromMouse(&self.filters, layout.filterSlider(i), i, mouse.x);
                return .{ .filters = self.filters.clamp() };
            }
        }
        if (pressed and connected and rl.checkCollisionPointRec(mouse, layout.propose) and self.prompt_len != 0) return .propose;
        if (pressed and connected and rl.checkCollisionPointRec(mouse, layout.track)) {
            if (status.follow.active) return .cancel;
            if (trackable(status) and !status.direct_active) return .follow;
        }
        return .none;
    }

    fn editPrompt(self: *Panel) void {
        if (rl.isKeyPressed(.backspace) and self.prompt_len != 0) self.prompt_len -= 1;
        while (true) {
            const code = rl.getCharPressed();
            if (code < 32 or code > 126) break;
            if (self.prompt_len == prompt_max) continue;
            self.prompt[self.prompt_len] = @intCast(code);
            self.prompt_len += 1;
        }
    }

    pub fn draw(self: *const Panel, status: Rover.RoverTelemetryRow, now: f64, live: bool, preview_configured: bool, layout: Layout) void {
        const connected = live and status.runtime_state == .running;
        const camera = innerVideo(layout.video);
        Theme.panel(layout.video);
        rl.drawText("Live", @intFromFloat(layout.video.x + 12), @intFromFloat(layout.video.y + 10), 14, Theme.muted);
        rl.drawRectangleRec(camera, Theme.video_void);
        if (self.rgb != null and now - self.received < 1) {
            rl.drawTexturePro(self.rgb.?, .{ .x = 0, .y = 0, .width = preview_width, .height = preview_height }, camera, .{ .x = 0, .y = 0 }, 0, rl.Color.white);
            if (live) {
                const header = self.header.?;
                const target = status.detections.items[0];
                const following = status.follow.active;
                const hist = histPipeline(status, true);
                const locked = Rover.MobileFrame.DetectionFrame.validNormBox(status.detections.vlm_box);
                const hit = target.validBox() and target.confidence >= Rover.Follow.color_min_confidence;
                if (!following and locked) {
                    const lock_color = if (hit) rl.Color.sky_blue else Theme.amber;
                    const lock_tag: [:0]const u8 = if (hit) "VLM" else "LOCK";
                    drawNormBox(camera, status.detections.vlm_box, lock_color, lock_tag);
                    if (!hit) drawVideoHint(camera, "Histogram locked — no match in frame");
                }
                if (hit) {
                    const color = if (following) rl.Color.green else rl.Color.violet;
                    drawTrackedBox(camera, target.box, color, target.confidence);
                }
                drawHistBadge(camera, hist);
                const remembered = status.follow;
                if (remembered.active and remembered.remembered and !remembered.target_valid and
                    remembered.target_session == header.session and remembered.target.validBox())
                {
                    const b = remembered.target.box;
                    const rect: rl.Rectangle = .{ .x = camera.x + b[0] * camera.width, .y = camera.y + b[1] * camera.height, .width = (b[2] - b[0]) * camera.width, .height = (b[3] - b[1]) * camera.height };
                    rl.drawRectangleLinesEx(rect, 2, rl.Color.orange);
                    rl.drawText("Last seen", @intFromFloat(rect.x), @intFromFloat(@max(camera.y, rect.y - 18)), 16, rl.Color.orange);
                }
            }
        } else {
            const title: [:0]const u8 = if (!preview_configured) "Camera preview is off" else if (self.header == null)
                "Waiting for camera frames"
            else
                "Camera preview stale";
            rl.drawText(title, @intFromFloat(camera.x + 16), @intFromFloat(camera.y + camera.height * 0.45), 18, Theme.amber);
            rl.drawText(if (preview_configured) "Check USB and launcher output." else "Relaunch with --preview for camera.", @intFromFloat(camera.x + 16), @intFromFloat(camera.y + camera.height * 0.45 + 24), 15, Theme.muted);
        }

        Theme.panel(layout.side);
        rl.drawText("Vision & follow", @intFromFloat(layout.side.x + 16), @intFromFloat(layout.side.y + 14), 16, Theme.muted);
        const follow_label = if (status.follow.active) "Stop following" else "Start tracking";
        const track_ok = connected and (status.follow.active or (trackable(status) and !status.direct_active));
        Theme.button(layout.track, follow_label, track_ok, status.follow.active);
        rl.drawText("Describe target", @intFromFloat(layout.prompt.x), @intFromFloat(layout.prompt.y - 18), 14, Theme.muted);
        Theme.surfaceBox(layout.prompt);
        if (self.prompt_focus) rl.drawRectangleRoundedLinesEx(layout.prompt, 0.03, 6, 2, Theme.accent);
        if (self.prompt_len == 0) {
            rl.drawText("purple spray bottle", @intFromFloat(layout.prompt.x + 10), @intFromFloat(layout.prompt.y + 8), 15, Theme.muted);
        } else {
            var shown: [prompt_max:0]u8 = @splat(0);
            @memcpy(shown[0..self.prompt_len], self.prompt[0..self.prompt_len]);
            rl.drawText(shown[0..self.prompt_len :0], @intFromFloat(layout.prompt.x + 10), @intFromFloat(layout.prompt.y + 8), 15, Theme.text);
        }
        Theme.button(layout.propose, "Propose", connected and self.prompt_len != 0, false);
        drawVlmReply(status.detections.vlm, layout);
        drawHistPipelineStrip(status, live, connected, layout);
        Theme.panel(layout.side_body);
        drawSideTabs(self.tab, layout);
        switch (self.tab) {
            .pid => drawFollowPid(self, live, connected, layout),
            .tune => drawTune(self, live, connected, layout),
            .plan => drawPlan(status, live, connected, layout),
        }
    }
};

fn innerVideo(outer: rl.Rectangle) rl.Rectangle {
    return .{
        .x = outer.x + 12,
        .y = outer.y + 36,
        .width = outer.width - 24,
        .height = outer.height - 48,
    };
}

fn filterField(filters: *Rover.VisionFilters, index: usize) *f32 {
    return switch (index) {
        0 => &filters.brightness,
        1 => &filters.contrast,
        2 => &filters.saturation,
        3 => &filters.hue,
        4 => &filters.gamma,
        else => unreachable,
    };
}

fn setFilterFromMouse(filters: *Rover.VisionFilters, rect: rl.Rectangle, index: usize, mouse_x: f32) void {
    const spec = filter_specs[index];
    const t = std.math.clamp((mouse_x - rect.x) / rect.width, 0, 1);
    filterField(filters, index).* = spec.min + t * (spec.max - spec.min);
}

fn drawTune(self: *const Panel, live: bool, connected: bool, layout: Layout) void {
    _ = live;
    Theme.button(layout.resetFilters(), "Reset", connected, false);
    for (0..filter_count) |i| {
        const spec = filter_specs[i];
        const rect = layout.filterSlider(i);
        const y: i32 = @intFromFloat(rect.y - 16);
        rl.drawText(spec.label, @intFromFloat(layout.content.x), y, 14, if (connected) Theme.muted else Theme.border);
        const val = filterField(@constCast(&self.filters), i).*;
        const t = (val - spec.min) / (spec.max - spec.min);
        Theme.surfaceBox(rect);
        const knob_x = rect.x + std.math.clamp(t, 0, 1) * (rect.width - 10);
        rl.drawRectangle(@intFromFloat(knob_x), @intFromFloat(rect.y - 1), 10, @intFromFloat(rect.height + 2), if (connected) Theme.accent else Theme.muted);
        rl.drawText(rl.textFormat("%.2f", .{val}), @intFromFloat(rect.x + rect.width + 8), y, 13, Theme.muted);
    }
}

fn followField(tune: *Rover.Follow.FollowTune, index: usize) *f32 {
    return switch (index) {
        0 => &tune.steering.kp,
        1 => &tune.steering.ki,
        2 => &tune.steering.kd,
        3 => &tune.left.kp,
        4 => &tune.left.ki,
        5 => &tune.left.kd,
        6 => &tune.right.kp,
        7 => &tune.right.ki,
        8 => &tune.right.kd,
        9 => &tune.speed_mps,
        10 => &tune.max_curvature,
        else => unreachable,
    };
}

fn setFollowFromMouse(tune: *Rover.Follow.FollowTune, rect: rl.Rectangle, index: usize, mouse_x: f32) void {
    const spec = follow_specs[index];
    const t = std.math.clamp((mouse_x - rect.x) / rect.width, 0, 1);
    followField(tune, index).* = spec.min + t * (spec.max - spec.min);
}

fn drawFollowPid(self: *const Panel, live: bool, connected: bool, layout: Layout) void {
    _ = live;
    Theme.button(layout.resetFollow(), "Reset", connected, false);
    for (0..follow_count) |i| {
        const spec = follow_specs[i];
        const rect = layout.followSlider(i);
        rl.drawText(spec.label, @intFromFloat(layout.content.x), @intFromFloat(rect.y - 1), 12, if (connected) Theme.muted else Theme.border);
        const val = followField(@constCast(&self.follow_tune), i).*;
        const t = (val - spec.min) / (spec.max - spec.min);
        Theme.surfaceBox(rect);
        const knob_x = rect.x + std.math.clamp(t, 0, 1) * (rect.width - 8);
        rl.drawRectangle(@intFromFloat(knob_x), @intFromFloat(rect.y - 1), 8, @intFromFloat(rect.height + 2), if (connected) Theme.teal else Theme.muted);
        rl.drawText(rl.textFormat("%.2f", .{val}), @intFromFloat(rect.x + rect.width + 8), @intFromFloat(rect.y - 1), 12, Theme.muted);
    }
}

fn drawSideTabs(active: SideTab, layout: Layout) void {
    const labels = [_][:0]const u8{ "Plan", "Tune", "PID" };
    const which = [_]SideTab{ .plan, .tune, .pid };
    for (labels, which, 0..) |label, tab, i| {
        Theme.button(layout.tabs[i], label, true, active == tab);
    }
}

fn drawVlmReply(reply: Rover.MobileFrame.VlmReply, layout: Layout) void {
    Theme.surfaceBox(layout.vlm);
    if (reply.seq == 0) {
        rl.drawText("VLM replies appear here after Propose.", @intFromFloat(layout.vlm.x + 10), @intFromFloat(layout.vlm.y + 8), 14, Theme.muted);
        return;
    }
    var label: [49:0]u8 = @splat(0);
    const ln = @min(reply.label_len, label.len);
    @memcpy(label[0..ln], reply.label[0..ln]);
    rl.drawText(label[0..ln :0], @intFromFloat(layout.vlm.x + 10), @intFromFloat(layout.vlm.y + 6), 15, Theme.accent);
    drawWrapped(reply.text[0..reply.text_len], @intFromFloat(layout.vlm.x + 10), @intFromFloat(layout.vlm.y + 24), @intFromFloat(layout.vlm.width - 20), 14, Theme.muted);
}

fn drawWrapped(text: []const u8, x: i32, y: i32, max_w: i32, size: i32, color: rl.Color) void {
    var start: usize = 0;
    var row: i32 = 0;
    while (start < text.len and row < 3) : (row += 1) {
        var fit = start;
        var end = start;
        while (end < text.len) {
            end += 1;
            var probe: [181:0]u8 = @splat(0);
            const n = end - start;
            if (n >= probe.len) break;
            @memcpy(probe[0..n], text[start..end]);
            if (rl.measureText(probe[0..n :0], size) > max_w) break;
            fit = end;
        }
        if (fit > start + 1) {
            if (std.mem.lastIndexOfScalar(u8, text[start..fit], ' ')) |rel| {
                if (rel != 0) fit = start + rel;
            }
        }
        if (fit == start) fit = @min(start + 1, text.len);
        var shown: [181:0]u8 = @splat(0);
        const n = fit - start;
        @memcpy(shown[0..n], text[start..fit]);
        rl.drawText(shown[0..n :0], x, y + row * (size + 3), size, color);
        start = fit;
        while (start < text.len and text[start] == ' ') start += 1;
    }
}

fn insetPlot(body: rl.Rectangle) rl.Rectangle {
    const top: f32 = 36;
    const bottom: f32 = 40;
    return .{ .x = body.x, .y = body.y + top, .width = body.width, .height = @max(40, body.height - top - bottom) };
}

fn trackable(status: Rover.RoverTelemetryRow) bool {
    const target = status.detections.items[0];
    return target.validBox() and target.confidence >= Rover.Follow.color_min_confidence;
}

const HistPipeline = struct {
    title: [:0]const u8,
    detail: [:0]const u8,
    color: rl.Color,
    level: f32,
    computing: bool,
    fault: bool = false,
};

fn vlmWorking(vlm: Rover.MobileFrame.VlmReply) bool {
    if (vlm.seq == 0) return false;
    const label = vlm.label[0..vlm.label_len];
    return std.mem.eql(u8, label, "Working");
}

fn histPipeline(status: Rover.RoverTelemetryRow, connected: bool) HistPipeline {
    const off: HistPipeline = .{ .title = "Hist off", .detail = "Waiting for rover", .color = Theme.muted, .level = 0, .computing = false };
    if (!connected) return off;
    const det = status.detections;
    if (vlmWorking(det.vlm)) return .{
        .title = "VLM working",
        .detail = "Building histogram from model square…",
        .color = Theme.amber,
        .level = 0,
        .computing = false,
    };
    if (!status.vision_ready) return .{
        .title = "Hist stalled",
        .detail = "Camera or vision pipeline stale on Pi — check run.log",
        .color = Theme.red,
        .level = 0,
        .computing = false,
        .fault = true,
    };
    const locked = Rover.MobileFrame.DetectionFrame.validNormBox(det.vlm_box);
    const target = det.items[0];
    const hit = target.validBox() and target.confidence >= Rover.Follow.color_min_confidence;
    if (!locked) return .{
        .title = "Hist idle",
        .detail = "Propose color — no histogram lock yet",
        .color = Theme.muted,
        .level = 0,
        .computing = false,
    };
    if (hit) return .{
        .title = "Hist computing",
        .detail = "Mean-shift tracking active",
        .color = Theme.teal,
        .level = target.confidence,
        .computing = true,
    };
    const detail: [:0]const u8 = if (filtersTuned(status.vision_filters))
        "Camera tune changed hues — Reset (T) then Propose again, or re-tune slowly"
    else
        "Lock held but colors in LOCK box no longer match the histogram (light, glare, target moved)";
    return .{
        .title = "Hist not computing",
        .detail = detail,
        .color = Theme.red,
        .level = 0,
        .computing = false,
        .fault = true,
    };
}

fn filtersTuned(filters: Rover.VisionFilters) bool {
    return !Rover.VisionFilters.eql(filters, .{});
}

fn drawHistPipelineStrip(status: Rover.RoverTelemetryRow, live: bool, connected: bool, layout: Layout) void {
    const hist = histPipeline(status, live and connected);
    const strip = layout.hist;
    rl.drawCircle(@intFromFloat(strip.x + 10), @intFromFloat(strip.y + strip.height * 0.5), 5, hist.color);
    if (hist.computing) rl.drawCircleLines(@intFromFloat(strip.x + 10), @intFromFloat(strip.y + strip.height * 0.5), 7, Theme.teal);
    rl.drawText(hist.title, @intFromFloat(strip.x + 22), @intFromFloat(strip.y + 3), 14, hist.color);
    const detail_x: i32 = @intFromFloat(strip.x + 168);
    const bars_x: i32 = @intFromFloat(strip.x + strip.width - 56);
    rl.beginScissorMode(detail_x, @intFromFloat(strip.y), @max(0, bars_x - detail_x - 8), @intFromFloat(strip.height));
    rl.drawText(hist.detail, detail_x, @intFromFloat(strip.y + 4), 13, Theme.muted);
    rl.endScissorMode();
    drawHistBars(.{ .x = strip.x + strip.width - 52, .y = strip.y + 4, .width = 48, .height = 12 }, hist);
}

fn drawHistBars(rect: rl.Rectangle, hist: HistPipeline) void {
    const bars: u32 = 8;
    const gap: f32 = 2;
    const w = (rect.width - gap * @as(f32, @floatFromInt(bars - 1))) / @as(f32, @floatFromInt(bars));
    for (0..bars) |i| {
        const x = rect.x + @as(f32, @floatFromInt(i)) * (w + gap);
        const h = if (hist.computing) rect.height * (0.25 + 0.75 * std.math.clamp(hist.level * @as(f32, @floatFromInt(i + 3)) / 10, 0.2, 1)) else 3;
        const fill = if (hist.computing) Theme.teal else if (hist.fault) Theme.red else Theme.border;
        rl.drawRectangle(@intFromFloat(x), @intFromFloat(rect.y + rect.height - h), @intFromFloat(w), @intFromFloat(h), fill);
    }
}

fn drawHistBadge(camera: rl.Rectangle, hist: HistPipeline) void {
    const pad: f32 = 8;
    const title_w: f32 = @floatFromInt(rl.measureText(hist.title, 14));
    const w = title_w + 76;
    const badge: rl.Rectangle = .{
        .x = camera.x + camera.width - w - pad,
        .y = camera.y + pad,
        .width = w,
        .height = 28,
    };
    rl.drawRectangleRounded(badge, 0.2, 4, .{ .r = 0, .g = 0, .b = 0, .a = 170 });
    rl.drawRectangleRoundedLinesEx(badge, 0.2, 4, 1, hist.color);
    rl.drawCircle(@intFromFloat(badge.x + 14), @intFromFloat(badge.y + 14), 5, hist.color);
    rl.drawText(hist.title, @intFromFloat(badge.x + 24), @intFromFloat(badge.y + 7), 14, hist.color);
    drawHistBars(.{ .x = badge.x + title_w + 28, .y = badge.y + 8, .width = 44, .height = 12 }, hist);
}

fn drawVideoHint(camera: rl.Rectangle, text: [:0]const u8) void {
    const tw = rl.measureText(text, 15);
    const x: i32 = @intFromFloat(camera.x + (camera.width - @as(f32, @floatFromInt(tw))) * 0.5 - 8);
    const y: i32 = @intFromFloat(camera.y + camera.height - 32);
    rl.drawRectangle(x - 4, y - 2, tw + 16, 22, .{ .r = 0, .g = 0, .b = 0, .a = 180 });
    rl.drawText(text, x + 4, y, 15, Theme.amber);
}

fn drawPlan(status: Rover.RoverTelemetryRow, live: bool, connected: bool, layout: Layout) void {
    const follow = status.follow;
    const hist = histPipeline(status, live and connected);
    const name: [:0]const u8 = if (!live) "No live rover status" else if (!connected)
        "Rover connecting."
    else if (follow.state == .idle and !hist.computing) hist.title
    else switch (follow.state) {
        .idle => "Ready — histogram OK",
        .acquiring => "Acquiring color target",
        .following => "Following color",
        .holding => "Close enough; holding",
        .target_lost => "Target lost; last box shown",
        .stale => "Camera or track data stale",
        .failed => "Target unavailable: mission ended",
        .canceled => "Follow canceled",
    };
    const title_color = if (connected and follow.state == .following) Theme.teal else if (hist.fault) Theme.red else if (hist.computing) Theme.teal else Theme.muted;
    const body = layout.content;
    rl.drawText(name, @intFromFloat(body.x), @intFromFloat(body.y), 16, title_color);
    rl.beginScissorMode(@intFromFloat(body.x), @intFromFloat(body.y + 18), @intFromFloat(body.width), 16);
    rl.drawText(hist.detail, @intFromFloat(body.x), @intFromFloat(body.y + 18), 13, if (hist.computing) Theme.muted else hist.color);
    rl.endScissorMode();
    const plot = insetPlot(body);
    Theme.surfaceBox(plot);
    const far: f64 = 1.3;
    const scale = @min(180.0, plot.height * 0.72 / far);
    const origin: rl.Vector2 = .{ .x = plot.x + plot.width / 2, .y = plot.y + plot.height - 18 };
    const width = @as(f64, status.footprint[1]);
    const wheelbase = @as(f64, status.footprint[0]);
    for (0..4) |i| {
        const p = point(origin, scale, @as(f64, @floatFromInt(i)) * far / 3, 0);
        rl.drawLineV(.{ .x = plot.x, .y = p.y }, .{ .x = plot.x + plot.width, .y = p.y }, Theme.border);
    }
    rl.beginScissorMode(@intFromFloat(plot.x), @intFromFloat(plot.y), @intFromFloat(plot.width), @intFromFloat(plot.height));
    const clearance = status.vision_clearance;
    const rear, const front, const half = clearance.body;
    const valid_body = std.math.isFinite(rear) and std.math.isFinite(front) and std.math.isFinite(half) and rear < 0 and front > 0 and half > 0;
    const body_half = if (valid_body) @as(f64, half) else @max(0.08, width / 2);
    const tl = point(origin, scale, if (valid_body) front else @max(wheelbase, 0.15), body_half);
    const br = point(origin, scale, if (valid_body) rear else -0.05, -body_half);
    rl.drawRectangleRec(.{ .x = tl.x, .y = tl.y, .width = br.x - tl.x, .height = br.y - tl.y }, Theme.muted);
    if (connected and follow.state == .following and std.math.isFinite(follow.curvature)) {
        var arc: [25]rl.Vector2 = undefined;
        const k = follow.curvature;
        for (&arc, 0..) |*p, i| {
            const s = @as(f64, @floatFromInt(i)) * 0.60 / 24;
            const x = if (@abs(k) < 1e-6) s else @sin(k * s) / k;
            const y = if (@abs(k) < 1e-6) 0 else (1 - @cos(k * s)) / k;
            p.* = point(origin, scale, x, y);
        }
        rl.drawLineStrip(&arc, Theme.accent);
    }
    rl.endScissorMode();
    if (connected and follow.active) {
        rl.drawText(rl.textFormat("%.2f m/s  %+.0f°", .{ status.speed_mps, status.steering_rad * (180.0 / std.math.pi) }), @intFromFloat(body.x), @intFromFloat(body.y + body.height - 32), 15, Theme.text);
        rl.drawText(rl.textFormat("L %+.2f  R %+.2f rps", .{ @as(f64, follow.wheel_rps[0]), @as(f64, follow.wheel_rps[1]) }), @intFromFloat(body.x), @intFromFloat(body.y + body.height - 16), 14, Theme.muted);
    }
}

fn point(origin: rl.Vector2, scale: f64, forward: f64, left: f64) rl.Vector2 {
    return .{ .x = origin.x - @as(f32, @floatCast(left * scale)), .y = origin.y - @as(f32, @floatCast(forward * scale)) };
}

fn normRect(camera: rl.Rectangle, box: [4]f32) rl.Rectangle {
    return .{
        .x = camera.x + box[0] * camera.width,
        .y = camera.y + box[1] * camera.height,
        .width = (box[2] - box[0]) * camera.width,
        .height = (box[3] - box[1]) * camera.height,
    };
}

fn drawNormBox(camera: rl.Rectangle, box: [4]f32, color: rl.Color, tag: [:0]const u8) void {
    const rect = normRect(camera, box);
    rl.drawRectangleLinesEx(rect, 2, color);
    const label_x = @min(@as(i32, @intFromFloat(rect.x)), 590 - rl.measureText(tag, 14) - 8);
    const label_y: i32 = @intFromFloat(@max(camera.y, rect.y - 17));
    rl.drawRectangle(label_x, label_y, rl.measureText(tag, 14) + 8, 18, rl.Color.black);
    rl.drawText(tag, label_x + 4, label_y + 2, 14, color);
}

fn drawTrackedBox(camera: rl.Rectangle, box: [4]f32, color: rl.Color, confidence: f32) void {
    const rect = normRect(camera, box);
    rl.drawRectangleLinesEx(rect, 2, color);
    const label = rl.textFormat("track %.0f%%", .{@as(f64, confidence) * 100});
    const label_x = @min(@as(i32, @intFromFloat(rect.x)), 590 - rl.measureText(label, 14) - 8);
    const label_y: i32 = @intFromFloat(@max(camera.y, rect.y - 17));
    rl.drawRectangle(label_x, label_y, rl.measureText(label, 14) + 8, 18, rl.Color.black);
    rl.drawText(label, label_x + 4, label_y + 2, 14, color);
}