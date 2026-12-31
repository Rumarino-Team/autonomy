
pub const EventKind = enum(u8){
    //Runtime Events
    runtime_start,
    runtime_stop,
    tick_begin,
    tick_end,
    deadline_missed,

    frame_begin,
    frame_end,

    //Sensors Events
    camera_received,
    imu_received,
};

pub const PayloadID = u64;

pub const DataRange = packed struct(u64) {
    offset: u32,
    size: u32,
};

pub const Payload = union(enum) {
    none,
    range: DataRange,
    reference: PayloadID,
};


pub const Event = extern struct {
    id: u64,
    timestamp_ns: u64,

    value: u64,

    kind: EventKind,
    tag: Tag,

    reserved: [6]u8 = @splat(0),
};

pub const EventContext = struct {
    events: [256]Event = undefined,
    count: usize = 0,

    data: [16 * 1024]u8 = undefined,
    data_count: usize = 0,

    next_event_id: u64 = 0,
    frame: u64 = 0,

    dropped: u64 = 0,
};


pub fn append(ctx: *EventContext, timestamp_ns: u64, kind: EventKind, payload: Payload) void {
    const id = ctx.next_event_id;
    ctx.next_event_id += 1;

    if (ctx.count == ctx.events.len) {
        ctx.dropped += 1;
        return;
    }

    ctx.events[ctx.count] = .{
        .id = id,
        .timestamp_ns = timestamp_ns,
        .frame = ctx.frame,
        .kind = kind,
        .payload = payload,
    };

    ctx.count += 1;
}

pub fn reset(ctx: *EventContext) void {
    ctx.count = 0;
    ctx.data_count = 0;
}

pub fn items(ctx: *const EventContext) []const Event {
    return ctx.events[0..ctx.count];
}