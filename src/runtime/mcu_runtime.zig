//! ATmega328P runtime: wait for UART, apply thruster commands, send replies.
const protocol = @import("../drivers/microcontroller/protocol.zig");
const serial = @import("../drivers/serial/serial.zig").backend;
const timer = @import("../drivers/timer/atmega328p.zig");
const thrusters = @import("../drivers/thrusters/atmega328p.zig");
const mcu_context = @import("mcu_context.zig");
const wait_queue = @import("McuAsyncWaitQueue.zig");

const startup_delay_ms: u32 = 5000;

pub const State = mcu_context.State;
pub const Configuration = mcu_context.Configuration;
pub const AsyncWaitQueue = wait_queue;

pub var board: State = .{};

pub fn init() void {
    board = .{};
    timer.start();
    timer.sei();
    serial.begin();
    thrusters.start();
    timer.delayMs(startup_delay_ms);
    board.pending_reply = .ready;
    wait_queue.flush(&board);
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
    wait_queue.wait(&board);
    ComputeTick(&board);
    wait_queue.flush(&board);
}
