//! ATmega328P firmware State. The MCU does not run autonomy.
const protocol = @import("proteus_protocol");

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
