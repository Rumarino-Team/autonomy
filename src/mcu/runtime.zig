//! ATmega328P firmware runtime: command decode and the main loop.
//! Board drivers live in `io.zig`. The packet layout stays in `src/protocol.zig`.
const protocol = @import("proteus_protocol");
const mcu_context = @import("Context.zig");
const drivers = @import("io.zig");
const WaitQueue = @import("WaitQueue.zig");
const timer = drivers.timer;
const thrusters = drivers.thrusters;
const serial = drivers.serial;

pub const State = mcu_context.State;
pub const Configuration = mcu_context.Configuration;

const startup_delay_ms: u32 = 5000;

pub fn init() !void {
    mcu_context.board = .{};
    timer.start();
    timer.sei();
    serial.begin();
    thrusters.start();
    timer.delayMs(startup_delay_ms);
    try WaitQueue.init(&mcu_context.board);
    mcu_context.board.pending_reply = .ready;
    try WaitQueue.flush(&mcu_context.board);
}

pub fn deinit() void {
    WaitQueue.deinit(&mcu_context.board);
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

pub fn run() !void {
    try WaitQueue.wait(&mcu_context.board);
    ComputeTick(&mcu_context.board);
    try WaitQueue.flush(&mcu_context.board);
}
