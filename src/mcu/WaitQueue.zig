//! MCU WaitQueue: poll USART in `wait`, write the pending reply in `flush`.
const protocol = @import("proteus_protocol");
const mcu_context = @import("Context.zig");
const drivers = @import("io.zig");
const serial = drivers.serial;
const State = mcu_context.State;

pub fn init(_: *State) !void {}

pub fn deinit(_: *State) void {}

pub fn wait(state: *State) !void {
    while (!state.command_ready) {
        const byte = serial.readByte() orelse break;
        consumeSerialByte(state, byte);
    }
}

pub fn flush(state: *State) !void {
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
