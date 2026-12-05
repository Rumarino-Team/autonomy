const std = @import("std");
const rl = @import("raylib");
const IO = @import("IoInterface.zig");
const drivers = @import("LinuxDrivers.zig");
const runtime = @import("runtime.zig");
const Visualizer = @import("Visualizer.zig");

pub fn main(init: std.process.Init) !void {
    const allocator = init.arena.allocator();
    const args = try init.minimal.args.toSlice(allocator);
    var host: ?[]const u8 = null;
    var index: usize = 1;
    while (index < args.len) : (index += 1) {
        const arg = args[index];
        if (std.mem.eql(u8, arg, "--host")) {
            index += 1;
            if (index >= args.len) return error.MissingHostAddress;
            host = args[index];
        } else {
            std.log.err("unknown argument: {s}", .{arg});
            return error.UnknownArgument;
        }
    }

    var viewer = try Visualizer.init(false);
    defer viewer.deinit();

    var channels: ?Channels = null;
    if (host) |ip| channels = try Channels.open(init.io, ip);
    defer if (channels) |*open| open.close(init.io);
    var control_endpoint: runtime.PeerControlEndpoint = undefined;
    var mission_endpoint: runtime.PeerMissionEndpoint = undefined;
    var perception_endpoint: runtime.PerceptionEndpoint = undefined;
    if (channels) |*open| {
        control_endpoint = .init(IO.AnyChannel.init(&open.control));
        mission_endpoint = .init(IO.AnyChannel.init(&open.mission));
        perception_endpoint = .init(IO.AnyChannel.init(&open.perception));
    }

    var control_view = std.mem.zeroes(runtime.PublishedControl);
    var mission_view = std.mem.zeroes(runtime.PublishedMission);
    var perception_view = std.mem.zeroes(runtime.PerceptionContext);
    var have_control = false;
    var have_mission = false;
    var have_perception = false;
    var last_rx: f64 = -1;
    var send_error = false;

    while (!Visualizer.shouldClose()) {
        if (channels != null) {
            if (drain(&control_endpoint, init.io, &control_view)) |got| {
                if (got) {
                    have_control = true;
                    last_rx = rl.getTime();
                }
            } else |_| send_error = true;
            if (drain(&mission_endpoint, init.io, &mission_view)) |got| {
                if (got) have_mission = true;
            } else |_| send_error = true;
            if (drain(&perception_endpoint, init.io, &perception_view)) |got| {
                if (got) have_perception = true;
            } else |_| send_error = true;
        }
        const live = have_control and last_rx >= 0 and rl.getTime() - last_rx < 1.0;
        const command = try viewer.tick(picture(&control_view, &mission_view, &perception_view, have_mission, have_perception, live, send_error), null);
        send_error = false;
        if (channels != null and live) {
            sendControl(&control_endpoint, init.io, control_view, command) catch {
                send_error = true;
            };
            sendMission(&mission_endpoint, init.io, mission_view, command) catch {
                send_error = true;
            };
        }
    }
}

fn picture(
    control: *const runtime.PublishedControl,
    mission: *const runtime.PublishedMission,
    perception: *const runtime.PerceptionContext,
    have_mission: bool,
    have_perception: bool,
    live: bool,
    send_error: bool,
) Visualizer.Picture {
    const thrusters: usize = @min(control.tam_len, control.thrusters.len);
    const objects: usize = if (have_perception) @min(perception.seen_objects_len, perception.persistent_objects_array.len) else 0;
    const boxes: usize = if (have_perception) @min(perception.seen_objects2d_len, perception.persistent_2d_objects_array.len) else 0;
    const goals: usize = if (have_mission) @min(mission.goals_len, mission.goals.len) else 0;
    const step_len: usize = if (have_mission) @min(mission.step_len, mission.step_text.len) else 0;
    return .{
        .live = live,
        .pose = control.camera_pose,
        .position_ok = control.position_ok,
        .attitude_ok = control.attitude_ok,
        .depth = control.depth,
        .depth_ok = control.depth_ok,
        .step = mission.step_text[0..step_len],
        .force_error = control.force_error,
        .target_orientation = control.target_orientation,
        .thrusters = control.thrusters[0..thrusters],
        .commanded_thrusters = control.commanded_thrusters[0..thrusters],
        .tam_len = control.tam_len,
        .goals = mission.goals[0..goals],
        .objects = perception.persistent_objects_array[0..objects],
        .boxes = perception.persistent_2d_objects_array[0..boxes],
        .mission_id = if (have_mission) mission.mission_id else .teleop,
        .odometry = control.odometry,
        .send_error = send_error,
    };
}

fn sendControl(
    endpoint: *runtime.PeerControlEndpoint,
    io: std.Io,
    published: runtime.PublishedControl,
    command: Visualizer.Command,
) !void {
    if (command.translation == null and !command.clear_translation and command.orientation == null and command.odometry == null and command.commanded_thrusters == null) return;
    var outgoing = std.mem.zeroes(runtime.ControlContext);
    outgoing.target_position = published.target_position;
    outgoing.target_orientation = command.orientation orelse published.target_orientation;
    outgoing.translation = if (command.clear_translation) null else command.translation orelse published.translation;
    outgoing.available_pose_axes = published.available_pose_axes;
    outgoing.desired_2d_position = published.desired_2d_position;
    outgoing.desired_2d_object_height = published.desired_2d_object_height;
    outgoing.odometry = command.odometry orelse published.odometry;
    outgoing.commanded_thrusters = command.commanded_thrusters orelse published.commanded_thrusters;
    try endpoint.send(io, &outgoing);
}

fn sendMission(
    endpoint: *runtime.PeerMissionEndpoint,
    io: std.Io,
    published: runtime.PublishedMission,
    command: Visualizer.Command,
) !void {
    if (command.mission_id == null and command.request == null) return;
    var outgoing = std.mem.zeroes(runtime.MissionContext);
    outgoing.mission_id = command.mission_id orelse published.mission_id;
    outgoing.request = command.request orelse published.request;
    if (command.request == null) outgoing.request.pending = false;
    try endpoint.send(io, &outgoing);
}

fn drain(endpoint: anytype, io: std.Io, destination: anytype) !bool {
    var got = false;
    while (try endpoint.receiveInto(io, destination)) got = true;
    return got;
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
    const text = std.fmt.bufPrint(&buffer, "{s}:{d}", .{ host, port }) catch return error.InvalidHostAddress;
    return std.Io.net.IpAddress.parseLiteral(text) catch error.InvalidHostAddress;
}
