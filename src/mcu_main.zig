//! ATmega328P firmware runtime: wait/flush, command decode, and the main loop.
//! Board drivers live in `drivers/McuDrivers.zig`. The packet layout stays in
//! `drivers/microcontroller/protocol.zig`, which the Linux runtime also compiles.
const protocol = @import("drivers/microcontroller/protocol.zig");
const drivers = @import("drivers/McuDrivers.zig");
const serial = drivers.serial;
const timer = drivers.timer;
const thrusters = drivers.thrusters;

const startup_delay_ms: u32 = 5000;

pub const PlatformType = enum {
    ATmega328P,
};

pub const Configuration = struct {
    pub const platform: PlatformType = .ATmega328P;
};

pub const PendingReply = union(enum) {
    ready,
    err: protocol.ErrorReply,
};

pub const State = struct {
    packet_buffer: [protocol.ThrusterCommand.size]u8 = undefined,
    packet_length: u8 = 0,
    command_ready: bool = false,
    last_valid_command_ms: u32 = 0,
    received_command: bool = false,
    watchdog_tripped: bool = false,
    pending_reply: ?PendingReply = null,
};

pub var board: State = .{};

pub fn wait(state: *State) void {
    while (!state.command_ready) {
        const byte = serial.readByte() orelse break;
        consumeSerialByte(state, byte);
    }
}

pub fn flush(state: *State) void {
    const reply = state.pending_reply orelse return;
    state.pending_reply = null;
    switch (reply) {
        .ready => {
            var packet: [protocol.ReadyReply.size]u8 = undefined;
            protocol.ReadyReply.encode(&packet);
            serial.write(&packet);
        },
        .err => |error_reply| {
            var packet: [protocol.ErrorReply.size]u8 = undefined;
            error_reply.encode(&packet);
            serial.write(&packet);
        },
    }
}

fn consumeSerialByte(state: *State, value: u8) void {
    if (state.packet_length == 0) {
        if (value == protocol.sync_byte_0) {
            state.packet_buffer[state.packet_length] = value;
            state.packet_length += 1;
        }
        return;
    }

    if (state.packet_length == 1) {
        if (value == protocol.sync_byte_1) {
            state.packet_buffer[state.packet_length] = value;
            state.packet_length += 1;
        } else if (value != protocol.sync_byte_0) {
            state.packet_length = 0;
        }
        return;
    }

    state.packet_buffer[state.packet_length] = value;
    state.packet_length += 1;
    if (state.packet_length == protocol.ThrusterCommand.size) {
        state.command_ready = true;
        state.packet_length = 0;
    }
}

pub fn init() void {
    board = .{};
    timer.start();
    timer.sei();
    serial.begin();
    thrusters.start();
    timer.delayMs(startup_delay_ms);
    board.pending_reply = .ready;
    flush(&board);
}

pub fn ComputeTick(state: *State) void {
    if (state.command_ready) {
        state.command_ready = false;
        switch (protocol.ThrusterCommand.decode(&state.packet_buffer)) {
            .command => |command| {
                thrusters.apply(command);
                state.last_valid_command_ms = timer.millis();
                state.received_command = true;
                state.watchdog_tripped = false;
            },
            .invalid_crc => {
                thrusters.neutralize();
                state.pending_reply = .{ .err = .{ .code = .invalid_crc, .detail = 0 } };
            },
            .invalid_value => |index| {
                thrusters.neutralize();
                state.pending_reply = .{ .err = .{ .code = .invalid_value, .detail = index } };
            },
        }
    }
    if (state.received_command and !state.watchdog_tripped and
        timer.millis() -% state.last_valid_command_ms >= protocol.command_timeout_ms)
    {
        thrusters.neutralize();
        state.packet_length = 0;
        state.watchdog_tripped = true;
        state.pending_reply = .{ .err = .{ .code = .command_timeout, .detail = 0 } };
    }
}

pub fn run() void {
    wait(&board);
    ComputeTick(&board);
    flush(&board);
}

export fn main() callconv(.avr_gnu) noreturn {
    init();
    while (true) run();
}
