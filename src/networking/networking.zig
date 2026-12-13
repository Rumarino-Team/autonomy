const std = @import("std");
const context = @import("../Context.zig");
const State = context.State;
const Vector3 = context.Vector3;
const Vector4 = context.Vector4;
const thruster_count = context.thruster_count;

const no_wait: std.Io.Timeout = .{ .duration = .{ .clock = .awake, .raw = .zero } };

/// Every datagram is [u8 kind][payload, little-endian][u32 CRC32 of kind + payload].
/// Detects accidental corruption and wrong packet kinds, NOT malicious input.
pub const PacketKind = enum(u8) {
    telemetry = 1,
    control_command = 2,
    mission_command = 3,
};

const header_size = 1;
const trailer_size = 4;

/// Robot -> operator. Snapshot of what the operator needs to see each tick.
pub const Telemetry = struct {
    pub const size = header_size + (3 + 4 + 3 + 3 + 1 + thruster_count) * 8 + 1 + 1 + context.step_text_len + trailer_size;

    position: Vector3,
    attitude: Vector4,
    velocity: Vector3,
    angular_velocity: Vector3,
    depth: f64,
    thrusters: [thruster_count]f64,
    mission_id: context.MissionId,
    step_len: u8,
    step_text: [context.step_text_len]u8,

    pub fn fromState(state: *const State) Telemetry {
        return .{
            .position = state.perception.estimated_position,
            .attitude = state.perception.estimated_attitude,
            .velocity = state.perception.estimated_velocity,
            .angular_velocity = state.perception.estimated_angular_velocity,
            .depth = state.perception.estimated_depth,
            .thrusters = state.control.thrusters,
            .mission_id = state.mission.mission_id,
            .step_len = state.mission.step_len,
            .step_text = state.mission.step_text,
        };
    }

    pub fn encode(self: *const Telemetry, out: *[size]u8) void {
        var w: Writer = .{ .out = out };
        w.byte(@intFromEnum(PacketKind.telemetry));
        w.vector3(self.position);
        w.quaternion(self.attitude);
        w.vector3(self.velocity);
        w.vector3(self.angular_velocity);
        w.float(self.depth);
        for (self.thrusters) |t| w.float(t);
        w.byte(@intFromEnum(self.mission_id));
        w.byte(self.step_len);
        w.bytes(&self.step_text);
        w.seal();
    }

    pub fn decode(packet: []const u8) !Telemetry {
        var r = try Reader.open(packet, size, .telemetry);
        var t: Telemetry = undefined;
        t.position = r.vector3();
        t.attitude = r.quaternion();
        t.velocity = r.vector3();
        t.angular_velocity = r.vector3();
        t.depth = r.float();
        for (&t.thrusters) |*v| v.* = r.float();
        t.mission_id = std.enums.fromInt(context.MissionId, r.byte()) orelse return error.InvalidPacket;
        t.step_len = r.byte();
        @memcpy(&t.step_text, r.bytes(context.step_text_len));
        return t;
    }
};

/// Operator -> robot. Control targets plus direct thruster values for `thruster_control`.
pub const ControlCommand = struct {
    pub const size = header_size + (3 + 4 + thruster_count) * 8 + trailer_size;

    target_position: Vector3,
    target_orientation: Vector4,
    commanded_thrusters: [thruster_count]f64,

    pub fn encode(self: *const ControlCommand, out: *[size]u8) void {
        var w: Writer = .{ .out = out };
        w.byte(@intFromEnum(PacketKind.control_command));
        w.vector3(self.target_position);
        w.quaternion(self.target_orientation);
        for (self.commanded_thrusters) |t| w.float(t);
        w.seal();
    }

    /// Rejects non-finite values and orientations that are not unit quaternions.
    pub fn decode(packet: []const u8) !ControlCommand {
        var r = try Reader.open(packet, size, .control_command);
        var c: ControlCommand = undefined;
        c.target_position = r.vector3();
        c.target_orientation = r.quaternion();
        for (&c.commanded_thrusters) |*v| v.* = r.float();
        if (!finite3(c.target_position)) return error.InvalidPacket;
        const n2 = @reduce(.Add, c.target_orientation * c.target_orientation);
        if (!std.math.isFinite(n2) or @abs(n2 - 1) > 1e-3) return error.InvalidPacket;
        for (c.commanded_thrusters) |v| if (!std.math.isFinite(v)) return error.InvalidPacket;
        return c;
    }

    pub fn apply(self: *const ControlCommand, state: *State) void {
        state.control.target_position = self.target_position;
        state.control.target_orientation = self.target_orientation;
        state.control.commanded_thrusters = self.commanded_thrusters;
    }
};

/// Operator -> robot. Selects the mission and queues one request.
pub const MissionCommand = struct {
    pub const size = header_size + 1 + 1 + 1 + (3 + 3) * 8 + 1 + 1 + trailer_size;

    mission_id: context.MissionId,
    request: context.MissionRequest,

    pub fn encode(self: *const MissionCommand, out: *[size]u8) void {
        var w: Writer = .{ .out = out };
        w.byte(@intFromEnum(PacketKind.mission_command));
        w.byte(@intFromEnum(self.mission_id));
        w.byte(@intFromEnum(self.request.kind));
        w.byte(@intFromEnum(self.request.maneuver));
        w.vector3(self.request.position);
        w.vector3(self.request.look_direction);
        w.byte(self.request.object_class);
        w.byte(@intFromBool(self.request.pending));
        w.seal();
    }

    pub fn decode(packet: []const u8) !MissionCommand {
        var r = try Reader.open(packet, size, .mission_command);
        var m: MissionCommand = undefined;
        m.mission_id = std.enums.fromInt(context.MissionId, r.byte()) orelse return error.InvalidPacket;
        m.request.kind = std.enums.fromInt(context.MissionKind, r.byte()) orelse return error.InvalidPacket;
        m.request.maneuver = std.enums.fromInt(context.MissionManeuver, r.byte()) orelse return error.InvalidPacket;
        m.request.position = r.vector3();
        m.request.look_direction = r.vector3();
        m.request.object_class = r.byte();
        m.request.pending = switch (r.byte()) {
            0 => false,
            1 => true,
            else => return error.InvalidPacket,
        };
        if (!finite3(m.request.position) or !finite3(m.request.look_direction)) return error.InvalidPacket;
        return m;
    }

    pub fn apply(self: *const MissionCommand, state: *State) void {
        state.mission.mission_id = self.mission_id;
        state.mission.request = self.request;
    }
};

fn finite3(v: Vector3) bool {
    return std.math.isFinite(v[0]) and std.math.isFinite(v[1]) and std.math.isFinite(v[2]);
}

/// Writes fields in order; `seal` appends the CRC once everything else is written.
const Writer = struct {
    out: []u8,
    pos: usize = 0,

    fn byte(self: *Writer, b: u8) void {
        self.out[self.pos] = b;
        self.pos += 1;
    }
    fn bytes(self: *Writer, b: []const u8) void {
        @memcpy(self.out[self.pos..][0..b.len], b);
        self.pos += b.len;
    }
    fn float(self: *Writer, v: f64) void {
        std.mem.writeInt(u64, self.out[self.pos..][0..8], @bitCast(v), .little);
        self.pos += 8;
    }
    fn vector3(self: *Writer, v: Vector3) void {
        inline for (0..3) |i| self.float(v[i]);
    }
    fn quaternion(self: *Writer, q: Vector4) void {
        inline for (0..4) |i| self.float(q[i]);
    }
    fn seal(self: *Writer) void {
        std.debug.assert(self.pos + trailer_size == self.out.len);
        std.mem.writeInt(u32, self.out[self.pos..][0..4], std.hash.Crc32.hash(self.out[0..self.pos]), .little);
        self.pos += trailer_size;
    }
};

/// Reads fields in the same order `Writer` wrote them. `open` checks length, CRC and kind first.
const Reader = struct {
    in: []const u8,
    pos: usize = header_size,

    fn open(packet: []const u8, size: usize, kind: PacketKind) !Reader {
        if (packet.len != size) return error.InvalidLength;
        const end = size - trailer_size;
        if (std.mem.readInt(u32, packet[end..][0..4], .little) != std.hash.Crc32.hash(packet[0..end])) return error.BadChecksum;
        if (packet[0] != @intFromEnum(kind)) return error.WrongPacketKind;
        return .{ .in = packet };
    }
    fn byte(self: *Reader) u8 {
        defer self.pos += 1;
        return self.in[self.pos];
    }
    fn bytes(self: *Reader, n: usize) []const u8 {
        defer self.pos += n;
        return self.in[self.pos..][0..n];
    }
    fn float(self: *Reader) f64 {
        defer self.pos += 8;
        return @bitCast(std.mem.readInt(u64, self.in[self.pos..][0..8], .little));
    }
    fn vector3(self: *Reader) Vector3 {
        return .{ self.float(), self.float(), self.float() };
    }
    fn quaternion(self: *Reader) Vector4 {
        return .{ self.float(), self.float(), self.float(), self.float() };
    }
};

pub const UdpPeer = struct {
    socket: std.Io.net.Socket,
    destination: std.Io.net.IpAddress,
};

/// Binds `local_port` on the same address family as `host` and targets `host:peer_port`.
/// `host` is an IPv4 or IPv6 literal; a bare IPv6 address needs no brackets.
pub fn udpOpenPeer(io: std.Io, host: []const u8, local_port: u16, peer_port: u16) !UdpPeer {
    const destination = (if (host.len >= 2 and host[0] == '[' and host[host.len - 1] == ']')
        std.Io.net.IpAddress.parseIp6(host[1 .. host.len - 1], peer_port)
    else
        std.Io.net.IpAddress.parse(host, peer_port)) catch return error.InvalidPeerAddress;
    const local: std.Io.net.IpAddress = switch (destination) {
        .ip4 => .{ .ip4 = .unspecified(local_port) },
        .ip6 => .{ .ip6 = .unspecified(local_port) },
    };
    const socket = try local.bind(io, .{ .mode = .dgram, .protocol = .udp });
    return .{ .socket = socket, .destination = destination };
}

pub fn udpSend(io: std.Io, peer: *const UdpPeer, packet: []const u8) !void {
    try peer.socket.send(io, &peer.destination, packet);
}

/// The returned data aliases buffer; sender metadata is preserved for peer filtering.
pub fn udpTryReceive(io: std.Io, socket: std.Io.net.Socket, buffer: []u8) !?std.Io.net.IncomingMessage {
    const packet = socket.receiveTimeout(io, buffer, no_wait) catch |err| {
        if (@as(anyerror, err) == error.Timeout or @as(anyerror, err) == error.WouldBlock) return null;
        return err;
    };
    if (packet.flags.trunc) return error.BufferTooSmall;
    return packet;
}

/// The robot listens here; the visualizer sends commands to this port.
pub const robot_port: u16 = 7101;
/// The visualizer listens here; the robot sends telemetry to this port.
pub const visualizer_port: u16 = 7111;
/// Bounds the work one tick spends on incoming commands.
const max_packets_per_poll = 32;

/// Opens the visualizer link when `config.visualizer_host` is set.
pub fn init(state: *State, io: std.Io) !void {
    const net = &state.networking;
    net.io = io;
    const host = context.Configuration.visualizer_host orelse return;
    const peer = try udpOpenPeer(io, host, robot_port, visualizer_port);
    net.socket = peer.socket;
    net.visualizer = peer.destination;
}

pub fn deinit(state: *State) void {
    const net = &state.networking;
    if (net.socket) |socket| socket.close(net.io);
    net.socket = null;
}

/// Applies the visualizer's control and mission commands received since the last tick.
/// Corrupt packets and packets from other senders are counted and dropped, never fatal.
fn PollData(state: *State) void {
    const net = &state.networking;
    const socket = net.socket orelse return;
    // One extra byte so an oversized datagram shows up as truncated instead of fitting.
    var buffer: [@max(ControlCommand.size, MissionCommand.size) + 1]u8 = undefined;
    for (0..max_packets_per_poll) |_| {
        const message = udpTryReceive(net.io, socket, &buffer) catch {
            net.rejected_packets += 1;
            continue;
        } orelse return;
        if (!message.from.eql(&net.visualizer) or message.data.len == 0) {
            net.rejected_packets += 1;
            continue;
        }
        const kind = std.enums.fromInt(PacketKind, message.data[0]) orelse {
            net.rejected_packets += 1;
            continue;
        };
        switch (kind) {
            .control_command => if (ControlCommand.decode(message.data)) |command| command.apply(state) else |_| {
                net.rejected_packets += 1;
                continue;
            },
            .mission_command => if (MissionCommand.decode(message.data)) |command| command.apply(state) else |_| {
                net.rejected_packets += 1;
                continue;
            },
            .telemetry => {
                net.rejected_packets += 1;
                continue;
            },
        }
        net.received_packets += 1;
    }
}

/// Sends this tick's telemetry to the visualizer. A lost datagram is counted, not fatal.
fn SendData(state: *State) void {
    const net = &state.networking;
    const socket = net.socket orelse return;
    var packet: [Telemetry.size]u8 = undefined;
    Telemetry.fromState(state).encode(&packet);
    socket.send(net.io, &net.visualizer, &packet) catch {
        net.send_errors += 1;
    };
}

/// The simulated robot talks to the visualizer over the same UDP link as the real one.
fn SimulatedPollData(state: *State) void {
    PollData(state);
}
fn SimulatedSendData(state: *State) void {
    SendData(state);
}

pub fn Networking(state: *State) !void {
    switch (context.Configuration.platform) {
        .Linux => {
            PollData(state); // TODO: implement Networking IO system calls
            SendData(state);
        },
        .Simulation => {
            SimulatedPollData(state);
            SimulatedSendData(state);
        },
    }
}
