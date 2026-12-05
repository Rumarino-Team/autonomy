const std = @import("std");
const rl = @import("raylib");
const IO = @import("IoInterface.zig");
const drivers = @import("LinuxDrivers.zig");
const runtime = @import("runtime.zig");

pub fn main(init: std.process.Init) !void {
    const args = try init.minimal.args.toSlice(init.arena.allocator());
    const host = parseHost(args) catch |err| switch (err) {
        error.HelpRequested => return,
        else => return err,
    };
    var channels = try Channels.open(init.io, host);
    defer channels.close(init.io);

    var control = runtime.PeerControlEndpoint.init(IO.AnyChannel.init(&channels.control));
    var mission = runtime.MissionEndpoint.init(IO.AnyChannel.init(&channels.mission));
    var perception = runtime.PerceptionEndpoint.init(IO.AnyChannel.init(&channels.perception));

    rl.setConfigFlags(.{ .window_resizable = true });
    rl.initWindow(960, 640, "Autonomy");
    if (!rl.isWindowReady()) return error.WindowInitializationFailed;
    defer rl.closeWindow();

    var published = std.mem.zeroes(runtime.PublishedControl);
    var seen = std.mem.zeroes(runtime.PerceptionContext);
    var command = std.mem.zeroes(runtime.ControlContext);
    var control_live = false;
    var objects_live = false;

    while (!rl.windowShouldClose()) {
        while (try control.receiveInto(init.io, &published)) {
            control_live = true;
            command.target_position = published.target_position;
            command.target_orientation = published.target_orientation;
            command.desired_2d_position = published.desired_2d_position;
            command.desired_2d_object_height = published.desired_2d_object_height;
            command.available_pose_axes = published.available_pose_axes;
            command.odometry = published.odometry;
            command.commanded_thrusters = published.commanded_thrusters;
        }
        while (try perception.receiveInto(init.io, &seen)) objects_live = true;

        if (rl.isKeyPressed(.t)) {
            var request = std.mem.zeroes(runtime.MissionContext);
            request.mission_id = .teleop;
            try mission.send(init.io, &request);
        }
        if (control_live) {
            command.translation = stick();
            try control.send(init.io, &command);
        }

        rl.beginDrawing();
        rl.clearBackground(.{ .r = 12, .g = 18, .b = 28, .a = 255 });
        rl.drawText(if (control_live) "control live" else "control waiting", 24, 24, 20, rl.Color.ray_white);
        rl.drawText("WASD surge/sway   R/F heave   T teleop   release keys to hand control back", 24, 52, 16, rl.Color.gray);
        var line: i32 = 96;
        for (published.thrusters, 0..) |value, index| {
            const text = rl.textFormat("thruster %d  %0.2f", .{ index, value });
            rl.drawText(text, 24, line, 18, rl.Color.sky_blue);
            line += 22;
        }
        line += 12;
        const count: usize = if (objects_live) seen.seen_objects_len else 0;
        rl.drawText(rl.textFormat("objects %d", .{count}), 24, line, 18, rl.Color.ray_white);
        line += 28;
        const shown = @min(count, 8);
        for (seen.persistent_objects_array[0..shown]) |object| {
            const pos = object.bbox.pose.pos;
            rl.drawText(rl.textFormat("cls %d   %0.2f %0.2f %0.2f", .{ object.cls, pos[0], pos[1], pos[2] }), 24, line, 18, rl.Color.orange);
            line += 22;
        }
        rl.endDrawing();
    }
}

fn parseHost(args: []const [:0]const u8) ![]const u8 {
    var host: []const u8 = "127.0.0.1";
    var index: usize = 1;
    while (index < args.len) : (index += 1) {
        const arg = args[index];
        if (std.mem.eql(u8, arg, "--host")) {
            index += 1;
            if (index >= args.len) return error.MissingHost;
            host = args[index];
        } else if (std.mem.eql(u8, arg, "--help") or std.mem.eql(u8, arg, "-h")) {
            std.debug.print("usage: viewer [--host IP]\n", .{});
            return error.HelpRequested;
        } else {
            std.debug.print("unknown argument: {s}\n", .{arg});
            return error.UnknownArgument;
        }
    }
    return host;
}

fn stick() ?runtime.Vector3 {
    var value = runtime.Vector3{ 0, 0, 0 };
    var held = false;
    if (rl.isKeyDown(.w)) { value[1] += 1; held = true; }
    if (rl.isKeyDown(.s)) { value[1] -= 1; held = true; }
    if (rl.isKeyDown(.d)) { value[0] += 1; held = true; }
    if (rl.isKeyDown(.a)) { value[0] -= 1; held = true; }
    if (rl.isKeyDown(.r)) { value[2] += 1; held = true; }
    if (rl.isKeyDown(.f)) { value[2] -= 1; held = true; }
    if (!held) return null;
    return value;
}

const Channels = struct {
    control: IO.UdpChannel,
    mission: IO.UdpChannel,
    perception: IO.UdpChannel,

    fn open(io: std.Io, host: []const u8) !Channels {
        return .{
            .control = try drivers.udpOpen(io, unspecified(runtime.PeerPorts.viewer_control), try address(host, runtime.PeerPorts.control)),
            .mission = try drivers.udpOpen(io, unspecified(runtime.PeerPorts.viewer_mission), try address(host, runtime.PeerPorts.mission)),
            .perception = try drivers.udpOpen(io, unspecified(runtime.PeerPorts.viewer_perception), try address(host, runtime.PeerPorts.perception)),
        };
    }

    fn close(self: *Channels, io: std.Io) void {
        self.control.socket.close(io);
        self.mission.socket.close(io);
        self.perception.socket.close(io);
    }
};

fn unspecified(port: u16) std.Io.net.IpAddress {
    return .{ .ip4 = .unspecified(port) };
}

fn address(host: []const u8, port: u16) !std.Io.net.IpAddress {
    var buffer: [128]u8 = undefined;
    const text = std.fmt.bufPrint(&buffer, "{s}:{d}", .{ host, port }) catch return error.InvalidHost;
    return std.Io.net.IpAddress.parseLiteral(text) catch error.InvalidHost;
}
