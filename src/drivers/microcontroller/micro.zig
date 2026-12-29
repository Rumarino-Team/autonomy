const std = @import("std");
const context = @import("../../Context.zig");
const State = context.State;
const Configuration = context.Configuration;
const protocol = @import("protocol.zig");
const serial = @import("../serial/serial.zig").backend;

/// Serial link with the thruster microcontroller. `serial` is null when no device is configured.
pub const MicroControllerContext = struct {
    io: std.Io = undefined,
    serial: ?serial.SerialDriver = null,
    tx_buffer: [ThrusterCommand.size]u8 = undefined,
    /// Partial firmware reply, accumulated across ticks.
    reply: [max_reply_size]u8 = undefined,
    reply_len: u8 = 0,
    /// Set once the firmware sends its ready packet after its startup delay.
    ready: bool = false,
    last_error: ?FirmwareError = null,
    debug_last_error_detail: u8 = 0,
    debug_sent_commands: u32 = 0,
    /// Ticks whose command was skipped because the previous one was still being written.
    debug_skipped_commands: u32 = 0,
    debug_bad_replies: u32 = 0,
};

pub const FirmwareError = protocol.ErrorCode;
pub const max_reply_size = protocol.max_reply_size;

/// Host side of `protocol.ThrusterCommand`: built from the controller output.
/// The firmware neutralizes every thruster if no valid command arrives for `protocol.command_timeout_ms`.
pub const ThrusterCommand = struct {
    pub const size = protocol.ThrusterCommand.size;

    bytes: [size]u8,

    pub fn encode(state: *const State) ThrusterCommand {
        //  Take the data from the state
        // and convert borrow the data  so that it can be trasnfered through serial
        return fromThrusters(state.control.thrusters[0..protocol.thruster_count]);
    }

    /// Non-finite values become 0 and the rest are clamped to [-1, 1], then scaled
    /// to signed PWM deltas so the firmware never rejects a host packet.
    pub fn fromThrusters(thrusters: *const [protocol.thruster_count]f64) ThrusterCommand {
        var packet: protocol.ThrusterCommand = undefined;
        const max_delta: f64 = @floatFromInt(protocol.pulse_max_delta_us);
        for (thrusters, &packet.delta_us) |value, *delta| {
            const thrust = if (std.math.isFinite(value)) std.math.clamp(value, -1.0, 1.0) else 0;
            delta.* = @intFromFloat(@round(thrust * max_delta));
        }
        var command: ThrusterCommand = undefined;
        packet.encode(&command.bytes);
        return command;
    }
};

/// Opens the serial link when `config.serial_device` is set.
/// Only Proteus has thruster firmware on the ATmega328P runtime.
pub fn init(state: *State, io: std.Io) !void {
    const mc = &state.micro;
    mc.io = io;
    if (comptime Configuration.serial_device == null) return;
    const path = comptime Configuration.serial_device.?;
    if (Configuration.robot != .proteus) return error.NoFirmwareForRobot;
    mc.serial = try serial.open(io, path, Configuration.serial_baud, &mc.tx_buffer, mc.reply[0..0]);
}

/// Commands neutral thrust before closing, so the robot does not wait for the firmware's timeout.
pub fn deinit(state: *State) void {
    const mc = &state.micro;
    const driver = if (mc.serial) |*open| open else return;
    if (!driver.busy() and !driver.tx_failed) {
        const neutral = ThrusterCommand.fromThrusters(&@splat(0));
        driver.sendRaw(mc.io, &neutral.bytes) catch {};
    }
    driver.close(mc.io);
    mc.serial = null;
}

/// Sends this tick's thruster command and reads any firmware replies.
/// If the previous command is still being written, this tick's command is skipped.
pub fn sendThrusters(state: *State) !void {
    const mc = &state.micro;
    const driver = if (mc.serial) |*open| open else return;
    try driver.progress(mc.io);
    if (driver.busy()) {
        mc.debug_skipped_commands += 1;
    } else {
        try driver.sendRaw(mc.io, &ThrusterCommand.encode(state).bytes);
        mc.debug_sent_commands += 1;
    }
    try readReplies(mc, driver);
}

fn readReplies(mc: *MicroControllerContext, driver: *serial.SerialDriver) !void {
    while (try readReplyBatch(mc, driver)) {}
}

pub fn pollReply(state: *State) !void {
    const mc = &state.micro;
    const driver = if (mc.serial) |*open| open else return;
    _ = try readReplyBatch(mc, driver);
}

pub fn pollHandle(state: *const State) ?std.os.linux.fd_t {
    const driver = if (state.micro.serial) |*open| open else return null;
    return driver.pollHandle();
}

pub fn txBusy(state: *const State) bool {
    const driver = if (state.micro.serial) |*open| open else return false;
    return driver.busy();
}

pub fn progressTx(state: *State) !void {
    const mc = &state.micro;
    const driver = if (mc.serial) |*open| open else return;
    try driver.progress(mc.io);
}

fn readReplyBatch(mc: *MicroControllerContext, driver: *serial.SerialDriver) !bool {
    var buf: [64]u8 = undefined;
    const n = try driver.read(mc.io, &buf);
    for (buf[0..n]) |byte| consumeReplyByte(mc, byte);
    return n != 0;
}

/// Same sync-byte state machine as the MCU runtime's consumeSerialByte.
fn consumeReplyByte(mc: *MicroControllerContext, byte: u8) void {
    switch (mc.reply_len) {
        0 => if (byte != protocol.sync_byte_0) return,
        1 => if (byte != protocol.sync_byte_1) {
            if (byte != protocol.sync_byte_0) mc.reply_len = 0;
            return;
        },
        2 => if (protocol.replySize(byte) == null) {
            mc.debug_bad_replies += 1;
            mc.reply_len = 0;
            return;
        },
        else => {},
    }
    mc.reply[mc.reply_len] = byte;
    mc.reply_len += 1;
    if (mc.reply_len < protocol.header_size) return;
    const size = protocol.replySize(mc.reply[2]).?;
    if (mc.reply_len < size) return;
    mc.reply_len = 0;

    switch (protocol.decodeReply(mc.reply[0..size]) orelse {
        mc.debug_bad_replies += 1;
        return;
    }) {
        .ready => mc.ready = true,
        .err => |reply| {
            mc.last_error = reply.code;
            mc.debug_last_error_detail = reply.detail;
            std.log.warn("thruster firmware error {d} (detail {d})", .{ @intFromEnum(reply.code), reply.detail });
        },
    }
}

pub fn MicroController(state: *State) !void {
    _ = state;
    // Linux serial TX is submitted from `AsyncWaitQueue.flush` after the tick.
    // SimulationWorldTick reads state.control.thrusters directly.
}
