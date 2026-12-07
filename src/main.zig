//! Vehicle entry point. `-Dvehicle=auv` builds the AUV. `-Dvehicle=mentorpi` builds the MentorPi.
const std = @import("std");
const Io = std.Io;

const vehicle = @import("build_options").vehicle;
const simulator_enabled = @import("build_options").simulator;
const Runtime = @import("runtime.zig").Runtime;

test {
    switch (vehicle) {
        .mentorpi => {
            _ = @import("mobile/MissionContext.zig");
            _ = @import("mobile/MobileRobot.zig");
            _ = @import("rover_vision/HistTrack.zig");
        },
        .auv => {
            _ = @import("auv/MissionContext.zig");
            _ = @import("auv/AuvRobot.zig");
            _ = @import("ReflectionWriter.zig");
            _ = @import("MissionIO.zig");
            _ = Runtime;
        },
    }
}

pub fn main(init: std.process.Init) !void {
    switch (vehicle) {
        .mentorpi => return runMentorPi(init),
        .auv => return runAuv(init),
    }
}

fn runAuv(init: std.process.Init) !void {
    const process_allocator = init.arena.allocator();
    const args = try init.minimal.args.toSlice(process_allocator);
    var windowed = simulator_enabled;
    for (args[1..]) |arg| {
        if (std.mem.eql(u8, arg, "--headless") and simulator_enabled) {
            windowed = false;
        } else {
            std.log.err("unknown argument: {s}", .{arg});
            return error.UnknownArgument;
        }
    }
    try Runtime.initApp(process_allocator, init.io, windowed, true);
    defer Runtime.deinitApp(process_allocator);

    var mission_arena = std.heap.ArenaAllocator.init(process_allocator);
    defer mission_arena.deinit();
    while (true) {
        defer _ = mission_arena.reset(.retain_capacity);
        runAuvMission(mission_arena.allocator()) catch |err| switch (@as(anyerror, err)) {
            error.WindowClosed => return,
            error.MissionRestart => {},
            error.MissionStopped => Runtime.telemetry.result = .stopped,
            else => {
                Runtime.telemetry.result = .failed;
                Runtime.telemetry.report(err);
            },
        };
    }
}

fn runAuvMission(allocator: std.mem.Allocator) !void {
    const missions = @import("auv/MissionContext.zig");
    const telemetry_ptr = Runtime.telemetry;
    std.Io.random(Runtime.io, std.mem.asBytes(&telemetry_ptr.run_id));
    telemetry_ptr.run_id |= 1;
    telemetry_ptr.state = .starting;
    telemetry_ptr.result = .none;
    telemetry_ptr.last_error = .{};
    telemetry_ptr.clearCommands();
    defer {
        telemetry_ptr.state = .idle;
        telemetry_ptr.clearCommands();
        Runtime.deinitMission();
    }
    if (!Runtime.mission_active) try Runtime.initApp(allocator, Runtime.io, Runtime.visualizer != null, false);

    missions.init();
    try missions.prime();
    telemetry_ptr.state = .running;
    try missions.run(Runtime.config.mission_id);
    telemetry_ptr.result = .completed;
}

fn runMentorPi(init: std.process.Init) !void {
    const MissionConfig = @import("MissionConfig.zig");
    const MobileRobot = @import("mobile/MobileRobot.zig");
    const shutdown_requested = &MobileRobot.shutdown_requested;

    const allocator = init.arena.allocator();
    const io = init.io;
    const args = try init.minimal.args.toSlice(allocator);
    if (args.len > 1 and std.mem.eql(u8, args[1], "control")) return control(io, args[2..]);
    var config = MissionConfig.mission_profiles.mentorpi_acker;
    var use_stdin_frames = false;
    var index: usize = 1;
    while (index < args.len) {
        const option = args[index];
        index += 1;
        if (std.mem.eql(u8, option, "--help")) {
            usage();
            return;
        }
        if (std.mem.eql(u8, option, "--stdin")) {
            use_stdin_frames = true;
            continue;
        }
        if (index == args.len) return usageError();
        const value = args[index];
        index += 1;
        if (std.mem.eql(u8, option, "--serial")) {
            config.runtime.serial_port = try MissionConfig.fixedTextFromSlice(MissionConfig.path_max, value);
        } else if (std.mem.eql(u8, option, "--telemetry")) {
            config.runtime.telemetry_addr = try MissionConfig.fixedTextFromSlice(MissionConfig.telemetry_addr_max, value);
        } else if (std.mem.eql(u8, option, "--camera")) {
            config.runtime.camera_device = try MissionConfig.fixedTextFromSlice(MissionConfig.path_max, value);
        } else if (std.mem.eql(u8, option, "--preview-dest")) {
            config.runtime.preview_dest = try MissionConfig.fixedTextFromSlice(MissionConfig.telemetry_addr_max, value);
        } else if (std.mem.eql(u8, option, "--width")) {
            config.runtime.camera_width = try std.fmt.parseInt(u32, value, 10);
        } else if (std.mem.eql(u8, option, "--height")) {
            config.runtime.camera_height = try std.fmt.parseInt(u32, value, 10);
        } else return usageError();
    }
    try config.validate();
    Runtime.robot.use_stdin_frames = use_stdin_frames;
    const shutdown_action: std.posix.Sigaction = .{
        .handler = .{ .handler = requestShutdown },
        .mask = std.posix.sigemptyset(),
        .flags = 0,
    };
    std.posix.sigaction(.INT, &shutdown_action, null);
    std.posix.sigaction(.TERM, &shutdown_action, null);
    Runtime.config = config;
    try Runtime.initApp(allocator, io, false, true);
    defer Runtime.deinitApp(allocator);
    std.log.info("MentorPi mission runtime listening on UDP {d}", .{config.runtime.teleop_port});
    while (!shutdown_requested.load(.monotonic)) {
        runMentorPiMission() catch |err| switch (err) {
            error.MissionRestart => {},
            error.MissionStopped => Runtime.telemetry.result = .stopped,
            else => {
                Runtime.telemetry.result = .failed;
                Runtime.telemetry.report(err);
            },
        };
    }
}

fn runMentorPiMission() !void {
    const missions = @import("mobile/MissionContext.zig");
    const telemetry_ptr = Runtime.telemetry;
    std.Io.random(Runtime.io, std.mem.asBytes(&telemetry_ptr.run_id));
    telemetry_ptr.run_id |= 1;
    telemetry_ptr.state = .starting;
    telemetry_ptr.result = .none;
    telemetry_ptr.last_error = .{};
    telemetry_ptr.clearCommands();
    Runtime.robot.run_id = telemetry_ptr.run_id;
    Runtime.robot.reset();
    defer {
        telemetry_ptr.state = .idle;
        telemetry_ptr.clearCommands();
        Runtime.robot.reset();
    }

    missions.init();
    try missions.prime();
    telemetry_ptr.state = .running;
    Runtime.robot.run_id = telemetry_ptr.run_id;
    try missions.run(Runtime.config.mission_id);
    telemetry_ptr.result = .completed;
}

fn requestShutdown(_: std.posix.SIG) callconv(.c) void {
    @import("mobile/MobileRobot.zig").shutdown_requested.store(true, .monotonic);
}

fn control(io: Io, args: []const [:0]const u8) !void {
    const MissionIO = @import("MissionIO.zig");
    if (args.len < 2) return usageError();
    const destination = try Io.net.IpAddress.parseLiteral(args[0]);
    const bind: Io.net.IpAddress = switch (destination) {
        .ip4 => .{ .ip4 = .unspecified(0) },
        .ip6 => .{ .ip6 = .unspecified(0) },
    };
    const socket = try bind.bind(io, .{ .mode = .dgram, .protocol = .udp });
    defer socket.close(io);
    var buf: [8192]u8 align(8) = undefined;
    if (std.mem.eql(u8, args[1], "point")) {
        if (args.len != 4) return usageError();
        const command: MissionIO.MissionCommand = .{
            .kind = .point,
            .maneuver = .move,
            .position = .{ try std.fmt.parseFloat(f64, args[2]), try std.fmt.parseFloat(f64, args[3]), 0 },
            .look_direction = .{ 1, 0, 0 },
        };
        try socket.send(io, &destination, try MissionIO.encodeControl(&buf, command));
        return;
    }
    if (std.mem.eql(u8, args[1], "object")) {
        if (args.len != 3) return usageError();
        const class_id = try std.fmt.parseInt(u8, args[2], 10);
        const command: MissionIO.MissionCommand = .{
            .kind = .object,
            .maneuver = .move,
            .object_class = class_id,
        };
        try socket.send(io, &destination, try MissionIO.encodeControl(&buf, command));
        return;
    }
    if (args.len != 2) return usageError();
    const action = if (std.mem.eql(u8, args[1], "status")) .query else std.meta.stringToEnum(MissionIO.RuntimeAction, args[1]) orelse return usageError();
    var client_id: u64 = undefined;
    Io.random(io, std.mem.asBytes(&client_id));
    client_id |= 1;
    const request: MissionIO.RuntimeRequest = .{ .client_id = client_id, .request_id = 1, .action = action };
    try socket.send(io, &destination, try MissionIO.encodeControl(&buf, request));
    const deadline: Io.Clock.Timestamp = .fromNow(io, .{ .clock = .awake, .raw = .fromSeconds(5) });
    var status = try receiveStatus(io, socket, &buf, client_id, deadline);
    const previous_run_id = status.run_id;
    if (action != .query) {
        if (status.accepted_request_id != request.request_id) return error.RuntimeRequestRejected;
        const query: MissionIO.RuntimeRequest = .{ .client_id = client_id, .request_id = 0, .action = .query };
        while (true) {
            try socket.send(io, &destination, try MissionIO.encodeControl(&buf, query));
            status = try receiveStatus(io, socket, &buf, client_id, deadline);
            if (status.state == .idle and status.result == .failed) {
                printStatus(status);
                return error.RoverRuntimeFailed;
            }
            if (switch (action) {
                .start => status.state == .running,
                .restart => status.state == .running and status.run_id != previous_run_id,
                .stop => status.state == .idle,
                .query => unreachable,
            }) break;
            if (deadline.durationFromNow(io).raw.nanoseconds <= 0) return error.Timeout;
            try Io.sleep(io, .fromMilliseconds(20), .awake);
        }
    }
    printStatus(status);
}

fn receiveStatus(io: Io, socket: Io.net.Socket, buf: []u8, client_id: u64, deadline: Io.Clock.Timestamp) !@import("MissionIO.zig").RuntimeStatus {
    const MissionIO = @import("MissionIO.zig");
    while (deadline.durationFromNow(io).raw.nanoseconds > 0) {
        const reply = try socket.receiveTimeout(io, buf, .{ .deadline = deadline });
        const status = MissionIO.decodeRuntimeStatus(reply.data) catch continue;
        if (status.accepted_client_id != client_id) continue;
        if (status.desired.runtime.mission_profile != .mentorpi_acker) return error.InvalidProfile;
        return status;
    }
    return error.Timeout;
}

fn printStatus(status: @import("MissionIO.zig").RuntimeStatus) void {
    std.debug.print("{s} {s} (run {d})\n", .{ @tagName(status.state), @tagName(status.result), status.run_id });
    const message = status.last_error.slice() catch return;
    if (message.len != 0) std.debug.print("{s}\n", .{message});
}

fn usage() void {
    std.debug.print(
        \\Usage: mobile-robot [--serial PATH] [--telemetry HOST:PORT]
        \\       [--camera PATH] [--preview-dest HOST:PORT] [--width N] [--height N] [--stdin]
        \\       mobile-robot control HOST:PORT start|stop|restart|status
        \\       mobile-robot control HOST:PORT point X Y
        \\       mobile-robot control HOST:PORT object CLASS_ID
        \\
    , .{});
}

fn usageError() error{InvalidArguments} {
    usage();
    return error.InvalidArguments;
}
