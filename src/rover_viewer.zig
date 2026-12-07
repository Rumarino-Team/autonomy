const std = @import("std");
const rl = @import("raylib");
const Io = std.Io;
const MissionIO = @import("MissionIO.zig");
const Rover = @import("mobile/MobileRobot.zig");
const VisionView = @import("VisionView.zig");
const ManualView = @import("ManualView.zig");
const Ui = @import("RoverViewerTheme.zig");

const window_w = Ui.window_w;
const window_h = Ui.window_h;

pub fn main(init: std.process.Init) !void {
    const io = init.io;
    const args = try init.minimal.args.toSlice(init.arena.allocator());
    if (args.len != 2 and !(args.len == 4 and std.mem.eql(u8, args[2], "--preview"))) {
        std.debug.print("Usage: rover-viewer ROVER_IP:8080 [--preview 0.0.0.0:5601]\n", .{});
        return error.InvalidArguments;
    }
    const destination = try Io.net.IpAddress.parseLiteral(args[1]);
    if (destination != .ip4) return error.UnsupportedAddressFamily;
    const local: Io.net.IpAddress = .{ .ip4 = .unspecified(0) };
    const socket = try local.bind(io, .{ .mode = .dgram, .protocol = .udp });
    defer socket.close(io);
    const telemetry_addr: Io.net.IpAddress = .{ .ip4 = .unspecified(5600) };
    const telemetry = try telemetry_addr.bind(io, .{ .mode = .dgram, .protocol = .udp });
    defer telemetry.close(io);

    rl.initWindow(window_w, window_h, "Rover control");
    defer rl.closeWindow();
    centerWindow(window_w, window_h);

    var preview: VisionView.Preview = .{};
    defer preview.close();
    var panel: VisionView.Panel = .{};
    defer panel.clear();
    const preview_configured = args.len == 4;
    if (preview_configured) {
        const bind = try Io.net.IpAddress.parseLiteral(args[3]);
        const filter: ?Io.net.Ip4Address = destination.ip4;
        try preview.start(io, bind, filter);
    }

    rl.setTargetFPS(60);
    var client_id: u64 = undefined;
    Io.random(io, std.mem.asBytes(&client_id));
    client_id |= 1;
    var last_send: f64 = -1;
    var last_filter_send: f64 = -1;
    var last_follow_tune_send: f64 = -1;
    var last_frame: f64 = -10;
    var manual: ManualView.State = .{};
    var reported = Rover.TelemetryDoc{};
    var was_driving = false;
    var run_id: u64 = 0;
    var buf: [65536]u8 align(8) = undefined;
    const nonblocking: Io.Timeout = .{ .duration = .{ .clock = .awake, .raw = .zero } };
    const layout = Ui.Layout.window();
    while (!rl.windowShouldClose()) {
        const now = rl.getTime();
        for (0..32) |_| {
            const message = telemetry.receiveTimeout(io, &buf, nonblocking) catch break;
            if (message.from != .ip4 or !std.mem.eql(u8, &message.from.ip4.bytes, &destination.ip4.bytes)) continue;
            const doc = MissionIO.decodeTelemetryFrame(Rover.TelemetryDoc, message.data) catch continue;
            if (run_id != doc.rover.run_id) {
                manual.enabled = false;
                manual.values = .{ 0, 0, 0 };
                manual.drag = null;
                run_id = doc.rover.run_id;
            }
            reported = doc;
            last_frame = now;
        }
        const live = now - last_frame < 1;
        const connected = live and reported.rover.runtime_state == .running;
        const typing = panel.editing();
        const focused = rl.isWindowFocused();

        panel.observe(&preview, reported.rover, now);
        switch (panel.input(reported.rover, connected, layout)) {
            .none => {},
            .propose => sendVlmPrompt(io, socket, &destination, panel.promptText()),
            .follow => send(io, socket, &destination, Rover.Follow.StartDoc{}),
            .cancel => send(io, socket, &destination, Rover.Follow.CancelDoc{}),
            .filters => |filters| {
                if (now - last_filter_send >= 0.1) {
                    last_filter_send = now;
                    send(io, socket, &destination, Rover.VisionFilterDoc{ .filters = filters });
                }
            },
            .follow_tune => |tune| {
                if (now - last_follow_tune_send >= 0.1) {
                    last_follow_tune_send = now;
                    send(io, socket, &destination, Rover.FollowTuneDoc{ .tune = tune });
                }
            },
        }

        ManualView.input(&manual, layout, typing, connected, focused);

        const direction = ManualView.directionInput(rl.getMousePosition(), layout);
        const driving = !typing and manual.enabled and connected and focused and rl.isKeyDown(.space) and
            (was_driving or rl.isKeyPressed(.space));
        if (was_driving and !driving) {
            send(io, socket, &destination, Rover.ManualStopDoc{});
            manual.values = .{ 0, 0, 0 };
            manual.drag = null;
        }
        if (driving and (!was_driving or now - last_send >= 0.1)) {
            last_send = now;
            switch (manual.mode) {
                .actuators => send(io, socket, &destination, Rover.DirectDoc{ .command = .{
                    .left = manual.values[0],
                    .right = manual.values[1],
                    .steering = manual.values[2],
                } }),
                .teleop => send(io, socket, &destination, Rover.TeleopDoc{ .direction = direction }),
                .none => unreachable,
            }
        }
        was_driving = driving;

        rl.beginDrawing();
        rl.clearBackground(Ui.Theme.bg);
        const status_text_top: [:0]const u8 = if (!live) "Waiting for telemetry" else if (connected) "RUNNING" else "CONNECTING";
        const battery_fresh = live and Rover.Follow.fresh(reported.rover.battery_timestamp_ns, reported.rover.timestamp_ns, 5 * std.time.ns_per_s);
        const battery_text: [:0]const u8 = if (battery_fresh)
            rl.textFormat("Battery %.2f V", .{@as(f64, @floatFromInt(reported.rover.battery_mv)) / 1000.0})
        else
            "Battery —";
        Ui.drawTopBar(status_text_top, connected, battery_text);
        panel.draw(reported.rover, now, live, preview_configured, layout);
        ManualView.draw(&manual, layout, reported.rover, direction, connected, driving);
        rl.endDrawing();
    }
    if (was_driving) send(io, socket, &destination, Rover.ManualStopDoc{});
}

fn centerWindow(width: i32, height: i32) void {
    const monitor = rl.getCurrentMonitor();
    const origin = rl.getMonitorPosition(monitor);
    const x: i32 = @intFromFloat(origin.x);
    const y: i32 = @intFromFloat(origin.y);
    rl.setWindowPosition(x + @max(0, @divTrunc(rl.getMonitorWidth(monitor) - width, 2)), y + @max(0, @divTrunc(rl.getMonitorHeight(monitor) - height, 2)));
}

fn sendVlmPrompt(io: Io, socket: Io.net.Socket, destination: *const Io.net.IpAddress, prompt: []const u8) void {
    if (prompt.len == 0) return;
    var doc: Rover.VlmPromptDoc = .{};
    const n = @min(prompt.len, doc.bytes.len);
    @memcpy(doc.bytes[0..n], prompt[0..n]);
    doc.len = @intCast(n);
    send(io, socket, destination, doc);
}

fn send(io: Io, socket: Io.net.Socket, destination: *const Io.net.IpAddress, value: anytype) void {
    var buffer: [8192]u8 align(8) = undefined;
    const bytes = MissionIO.encodeControl(&buffer, value) catch return;
    socket.send(io, destination, bytes) catch {};
}