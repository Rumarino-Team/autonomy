const std = @import("std");
const rl = @import("raylib");
const Io = std.Io;
const MissionIO = @import("MissionIO.zig");
const Rover = @import("mobile/MobileRobot.zig");

pub fn main(init: std.process.Init) !void {
    const io = init.io;
    const args = try init.minimal.args.toSlice(init.arena.allocator());
    if (args.len != 2) {
        std.debug.print("Usage: rover-viewer ROVER_IP:8080\n", .{});
        return error.InvalidArguments;
    }
    const destination = try Io.net.IpAddress.parseLiteral(args[1]);
    const local: Io.net.IpAddress = .{ .ip4 = .unspecified(0) };
    const socket = try local.bind(io, .{ .mode = .dgram, .protocol = .udp });
    defer socket.close(io);
    const telemetry_addr: Io.net.IpAddress = .{ .ip4 = .unspecified(5600) };
    const telemetry = try telemetry_addr.bind(io, .{ .mode = .dgram, .protocol = .udp });
    defer telemetry.close(io);

    rl.initWindow(720, 460, "Rover actuator control");
    defer rl.closeWindow();
    rl.setTargetFPS(60);
    var client_id: u64 = undefined;
    Io.random(io, std.mem.asBytes(&client_id));
    client_id |= 1;
    var request_id: u64 = 0;
    var last_send: f64 = -1;
    var last_query: f64 = -1;
    var last_status: f64 = -10;
    var last_frame: f64 = -10;
    var running = false;
    var enabled = false;
    var values = [_]f32{ 0, 0, 0 };
    var reported = Rover.DirectCommand{ .left = 0, .right = 0, .steering = 0 };
    var reported_active = false;
    var drag: ?usize = null;
    var run_id: u64 = 0;
    const names = [_][:0]const u8{ "Left motor", "Right motor", "Steering" };
    var buf: [65536]u8 align(8) = undefined;
    const nonblocking: Io.Timeout = .{ .duration = .{ .clock = .awake, .raw = .zero } };
    while (!rl.windowShouldClose()) {
        const now = rl.getTime();
        for (0..32) |_| {
            const message = socket.receiveTimeout(io, &buf, nonblocking) catch break;
            const status = MissionIO.decodeRuntimeStatus(message.data) catch continue;
            if (status.accepted_client_id != client_id or status.active_config.runtime.mission_profile != .mentorpi_acker) continue;
            last_status = now;
            running = status.state == .running;
            if (run_id != status.run_id) {
                enabled = false;
                values = .{ 0, 0, 0 };
                run_id = status.run_id;
            }
        }
        for (0..32) |_| {
            const message = telemetry.receiveTimeout(io, &buf, nonblocking) catch break;
            const doc = MissionIO.decodeTelemetryFrame(Rover.TelemetryDoc, message.data) catch continue;
            if (doc.rover.run_id != run_id) continue;
            reported = doc.rover.direct;
            reported_active = doc.rover.direct_active;
            last_frame = now;
        }
        const connected = now - last_status < 1 and now - last_frame < 1 and running;
        if (!connected or !rl.isWindowFocused()) {
            enabled = false;
            values = .{ 0, 0, 0 };
        }
        if (now - last_query >= 0.25) {
            last_query = now;
            send(io, socket, &destination, MissionIO.RuntimeRequest{ .client_id = client_id, .request_id = 0, .action = .query });
        }
        if (rl.isKeyPressed(.s)) {
            request_id += 1;
            send(io, socket, &destination, MissionIO.RuntimeRequest{ .client_id = client_id, .request_id = request_id, .action = .start });
        }
        if (rl.isKeyPressed(.x)) {
            enabled = false;
            values = .{ 0, 0, 0 };
            request_id += 1;
            send(io, socket, &destination, MissionIO.RuntimeRequest{ .client_id = client_id, .request_id = request_id, .action = .stop });
        }
        if (connected and rl.isKeyPressed(.e)) enabled = !enabled;
        if (!enabled) values = .{ 0, 0, 0 };
        const mouse = rl.getMousePosition();
        if (enabled and rl.isMouseButtonPressed(.left)) {
            for (0..3) |i| {
                const rect = sliderRect(i);
                if (rl.checkCollisionPointRec(mouse, rect)) drag = i;
            }
        }
        if (!rl.isMouseButtonDown(.left)) drag = null;
        if (drag) |i| {
            if (enabled) {
                const rect = sliderRect(i);
                values[i] = std.math.clamp((mouse.x - rect.x) / rect.width * 2 - 1, -1, 1);
            }
        }
        if (enabled and connected and now - last_send >= 0.1) {
            last_send = now;
            send(io, socket, &destination, Rover.DirectDoc{ .command = .{ .left = values[0], .right = values[1], .steering = values[2] } });
        }
        rl.beginDrawing();
        rl.clearBackground(.{ .r = 18, .g = 24, .b = 32, .a = 255 });
        rl.drawText("Rover actuator control", 30, 24, 28, rl.Color.white);
        rl.drawText(if (connected) "Telemetry connected" else "Waiting for rover telemetry", 30, 67, 18, if (connected) rl.Color.green else rl.Color.orange);
        rl.drawText("S  Start    X  Stop    E  Enable / disable", 30, 100, 18, rl.Color.light_gray);
        rl.drawText(if (enabled) "Direct control enabled" else "Direct control disabled", 30, 130, 18, if (enabled) rl.Color.green else rl.Color.light_gray);
        const actual = [_]f32{ reported.left, reported.right, reported.steering };
        for (0..3) |i| {
            const rect = sliderRect(i);
            const y: i32 = @intFromFloat(rect.y);
            rl.drawText(names[i], 30, y - 5, 18, rl.Color.white);
            rl.drawRectangleRec(rect, rl.Color.dark_gray);
            rl.drawCircle(@intFromFloat(rect.x + (values[i] + 1) * rect.width / 2), y + 8, 8, if (enabled) rl.Color.sky_blue else rl.Color.gray);
            rl.drawText(rl.textFormat("%+.2f", .{@as(f64, values[i])}), 515, y - 4, 18, rl.Color.white);
            rl.drawText(rl.textFormat("sent %+.2f", .{@as(f64, actual[i])}), 590, y - 4, 15, rl.Color.light_gray);
        }
        rl.drawText(if (reported_active) "Rover reports direct control active" else "Rover reports motors stopped or mission mode", 30, 380, 16, rl.Color.light_gray);
        rl.endDrawing();
    }
    if (enabled) send(io, socket, &destination, Rover.DirectDoc{ .command = .{ .left = 0, .right = 0, .steering = 0 } });
}

fn sliderRect(i: usize) rl.Rectangle {
    return .{ .x = 190, .y = 190 + @as(f32, @floatFromInt(i)) * 55, .width = 300, .height = 16 };
}

fn send(io: Io, socket: Io.net.Socket, destination: *const Io.net.IpAddress, value: anytype) void {
    var buffer: [8192]u8 align(8) = undefined;
    const bytes = MissionIO.encodeControl(&buffer, value) catch return;
    socket.send(io, destination, bytes) catch {};
}
