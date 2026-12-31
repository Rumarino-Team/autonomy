pub const std = @import("std");


pub const BlockState = enum{
    free,
    filling,
    compressing,
    ready,
    writing
};

pub const RecordingBlock = struct {
    data: [256 * 1024]u8 = undefined,

    len: usize = 0,
    state: BlockState = .free,

    first_frame: u64 = 0,
    last_frame: u64 = 0,

    file_offset: u64 = 0,
};
pub const RecorderContext = struct{

    fd : ?std.posix.fd_t = null,
    file_offset: u64 = 0,
    blocks : [3]RecordingBlock = .{.{}} ** 3,
    current_block : usize = 0,
    recorder_events: u64 = 0,
    dropped_events : u64 = 0,
    bytes_written: u64 = 0,

};

fn serializeEvent(
    block: *RecordingBlock,
    events: *const EventContext,
    event: Event,
) void {
    writeInt(block, event.id);
    writeInt(block, event.timestamp_ns);
    writeInt(block, event.frame);
    writeInt(block, @backingInt(event.kind));

    switch (event.payload) {
        .none => {
            writeInt(block, @backingInt(PayloadKind.none));
            writeInt(block, @as(u32, 0));
        },

        .inline_data => |range| {
            writeInt(
                block,
                @backingInt(PayloadKind.inline_data),
            );

            writeInt(block, range.size);

            const bytes =
                events.data[range.offset..][0..range.size];

            writeBytes(block, bytes);
        },

        .reference => |id| {
            writeInt(
                block,
                @backingInt(PayloadKind.reference),
            );

            writeInt(block, @as(u32, 8));
            writeInt(block, id);
        },
    }
}
pub fn record(ctx: *RecorderContext, events: *const EventContext) void {
    for (events.events[0..events.count]) |event| {
        serializeEvent(ctx, events, event);
    }
}

fn acquireWritableBlock(
    ctx: *RecorderContext,
    required: usize,
) ?*RecordingBlock {
    if (required > ctx.blocks[0].data.len)
        return null;

    if (ctx.current_block) |index| {
        const block = &ctx.blocks[index];

        const remaining = block.data.len - block.len;

        if (remaining >= required)
            return block;

        block.state = .ready;
        ctx.current_block = null;
    }

    for (&ctx.blocks, 0..) |*block, index| {
        if (block.state != .free)
            continue;

        block.state = .filling;
        block.len = 0;

        ctx.current_block = index;

        return block;
    }

    return null;
}