const std = @import("std");
const rl = @import("raylib");
const IO = @import("IoInterface.zig");
const drivers = @import("networking/networking.zig");
const runtime = @import("runtime.zig");
const C = @import("Context.zig");
const Visualizer = @import("Visualizer.zig");

const Protocol = runtime.Protocol;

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

    const peers = if (host) |ip| try runtime.Peers.open(init.io, ip, .viewer) else null;
    defer if (peers) |*open| open.close(init.io);
    var buffers: Buffers = .{};

    var control_view = std.mem.zeroes(C.ControlContext);
    var mission_view = std.mem.zeroes(C.MissionContext);
    var perception_view = std.mem.zeroes(C.PerceptionContext);
    var have_control = false;
    var have_mission = false;
    var have_perception = false;
    var last_rx: f64 = -1;
    var send_error = false;

    while (!Visualizer.shouldClose()) {
        if (peers) |*open| {
            if (drain(init.io, &open.control, runtime.ControlPublish, &control_view, &buffers.control_rx)) |got| {
                if (got) {
                    have_control = true;
                    last_rx = rl.getTime();
                }
            } else |_| send_error = true;
            if (drain(init.io, &open.mission, runtime.MissionPublish, &mission_view, &buffers.mission_rx)) |got| {
                if (got) have_mission = true;
            } else |_| send_error = true;
            if (drain(init.io, &open.perception, runtime.Perception, &perception_view, &buffers.perception_rx)) |got| {
                if (got) have_perception = true;
            } else |_| send_error = true;
        }
        const live = have_control and last_rx >= 0 and rl.getTime() - last_rx < 1.0;
        const picture = Visualizer.Picture.fromContexts(
            &control_view,
            if (have_mission) &mission_view else null,
            if (have_perception) &perception_view else null,
            live,
            send_error,
        );
        const command = try viewer.tick(picture, null);
        send_error = false;
        if (peers) |*open| if (live) {
            sendControl(&open.control, &buffers.control_tx, &control_view, command) catch {
                send_error = true;
            };
            sendMission(&open.mission, &buffers.mission_tx, &mission_view, command) catch {
                send_error = true;
            };
        };
    }
}

fn sendControl(
    peer: *const drivers.UdpPeer,
    buffer: []u8,
    published: *const C.ControlContext,
    command: Visualizer.Command,
) !void {
    if (command.translation == null and !command.clear_translation and command.orientation == null and command.odometry == null and command.commanded_thrusters == null) return;
    var outgoing = std.mem.zeroes(C.ControlContext);
    outgoing.target_position = published.target_position;
    outgoing.target_orientation = command.orientation orelse published.target_orientation;
    outgoing.translation = if (command.clear_translation) null else command.translation orelse published.translation;
    outgoing.available_pose_axes = published.available_pose_axes;
    outgoing.desired_2d_position = published.desired_2d_position;
    outgoing.desired_2d_object_height = published.desired_2d_object_height;
    outgoing.odometry = command.odometry orelse published.odometry;
    outgoing.commanded_thrusters = command.commanded_thrusters orelse published.commanded_thrusters;
    try drivers.udpSend(peer.socket, &peer.destination, Protocol, runtime.ControlCommand, &outgoing, buffer);
}

fn sendMission(
    peer: *const drivers.UdpPeer,
    buffer: []u8,
    published: *const C.MissionContext,
    command: Visualizer.Command,
) !void {
    if (command.mission_id == null and command.request == null) return;
    var outgoing = std.mem.zeroes(C.MissionContext);
    outgoing.mission_id = command.mission_id orelse published.mission_id;
    outgoing.request = command.request orelse published.request;
    if (command.request == null) outgoing.request.pending = false;
    try drivers.udpSend(peer.socket, &peer.destination, Protocol, runtime.MissionCommand, &outgoing, buffer);
}

fn drain(io: std.Io, peer: *const drivers.UdpPeer, comptime S: type, destination: *S.Data, buffer: []u8) !bool {
    var got = false;
    while (try drivers.udpReceive(io, peer.socket, &peer.destination, Protocol, S, destination, buffer)) got = true;
    return got;
}

const Buffers = struct {
    control_rx: [IO.packetSize(Protocol, runtime.ControlPublish)]u8 = undefined,
    mission_rx: [IO.packetSize(Protocol, runtime.MissionPublish)]u8 = undefined,
    perception_rx: [IO.packetSize(Protocol, runtime.Perception)]u8 = undefined,
    control_tx: [drivers.udpBufferSize(Protocol, runtime.ControlCommand)]u8 = undefined,
    mission_tx: [drivers.udpBufferSize(Protocol, runtime.MissionCommand)]u8 = undefined,
};
