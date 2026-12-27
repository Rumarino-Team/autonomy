const std = @import("std");
const  context = @import("../../Context.zig");
const State =context.State;
const net = std.Io.net;
const linux = std.os.linux;


pub const NetworkingContext = struct {
    io: std.Io = undefined,
    socket: ?std.Io.net.Socket = null,
    ip_address: std.Io.net.IpAddress = undefined,
    received_packets: u32 = 0,
    send_errors: u32 = 0,
};


const TelemetrySendData = struct {
    position: *const context.Vector3,
    orientation: *const context.Vector4,

    fn borrow(state: *const State) TelemetrySendData {
        return .{
            .position = &state.perception.estimated_position,
            .orientation = &state.perception.estimated_attitude,
        };
    }
};
const CommandPacket = extern struct {
    pid_constants: extern struct {
        rotation_gate: f64,
        kp: [6]f64,
        ki: [6]f64,
        kd: [6]f64,
    },
};

pub fn pollData(state: *State) !void {
    const socket = state.networking.socket orelse return;
    var buffer: [@sizeOf(CommandPacket)]u8 = undefined;
    const size = while (true) {
        const result = linux.recvfrom(socket.handle, &buffer, buffer.len, linux.MSG.DONTWAIT | linux.MSG.TRUNC, null, null);
        switch (linux.errno(result)) {
            .SUCCESS => break result,
            .INTR => continue,
            .AGAIN => return,
            else => return error.ReceiveFailed,
        }
    };
    if (size != buffer.len) return error.Invalid;
    const packet = std.mem.bytesToValue(CommandPacket, &buffer);

    // x86_64 is little-endian, so the wire layout already matches.
    state.control.odometry.rotation_gate *= packet.pid_constants.rotation_gate;
    inline for (0..6) |i| {
        state.control.odometry.kp[i] *= packet.pid_constants.kp[i];
        state.control.odometry.ki[i] *= packet.pid_constants.ki[i];
        state.control.odometry.kd[i] *= packet.pid_constants.kd[i];
    }
    state.networking.received_packets +%= 1;
}

fn Iovecs(comptime T: type) type {
    return [@typeInfo(T).@"struct".field_names.len]std.posix.iovec_const;
}

fn collectIovecs(data: anytype) Iovecs(@TypeOf(data)) {
    var vectors: Iovecs(@TypeOf(data)) = undefined;

    inline for (@typeInfo(@TypeOf(data)).@"struct".field_names, 0..) |name, i| {
        const pointer = @field(data, name);
        const bytes = std.mem.asBytes(pointer);

        vectors[i] = .{
            .base = bytes.ptr,
            .len = bytes.len,
        };
    }
    return vectors;
}


pub fn sendData(state : *const State) !void{
    const socket = state.networking.socket orelse return;
    const data = TelemetrySendData.borrow(state);
    const vectors = collectIovecs(data);
    
    const message : linux.msghdr_const = .{
                .name = null,
                .namelen = 0,
                .iov = &vectors,
                .iovlen = vectors.len,
                .control = null,
                .controllen = 0,
                .flags = 0,
                };

    while(true){
        const result = linux.sendmsg(socket.handle, &message, 0);
        switch (linux.errno(result)) {
            .SUCCESS => return,
            .INTR => continue,
            else => return error.SendFailed,
        }
    }


}


pub const robot_port: u16 = 7101;
pub const visualizer_port: u16 = 7111;
pub fn init(state: *State, io: std.Io) !void {
    const net_ctx = &state.networking;
    net_ctx.* = .{ .io = io };

    const host = context.Configuration.visualizer_host orelse return;
    const destination = (if (host.len >= 2 and host[0] == '[' and host[host.len - 1] == ']')
        net.IpAddress.parseIp6(host[1 .. host.len - 1], visualizer_port)
    else
        net.IpAddress.parse(host, visualizer_port)) catch return error.InvalidPeerAddress;

    const local: net.IpAddress = switch (destination) {
        .ip4 => .{ .ip4 = .unspecified(robot_port) },
        .ip6 => .{ .ip6 = .unspecified(robot_port) },
    };
    net_ctx.socket = try local.bind(io, .{ .mode = .dgram, .protocol = .udp });
    net_ctx.ip_address = destination;
}

pub fn deinit(state: *State) void {
    const net_ctx = &state.networking;
    if (net_ctx.socket) |socket| socket.close(net_ctx.io);
    net_ctx.socket = null;
}

fn SimulationPollData(_: *State) !void {
}

fn SimulationSendData(_: *State) !void {    
}

pub fn Networking(state: *State) !void {
    switch (context.Configuration.platform) {
        .LinuxJetson, .LinuxLaptop => {
            try pollData(state);
            // UDP telemetry is submitted from `AsyncWaitQueue.flush` after the tick.
        },
        .LinuxSimulator, .SimFuzzing => {
            try SimulationPollData(state);
            try SimulationSendData(state);
        },
    }
}