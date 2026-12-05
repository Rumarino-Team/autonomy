//! Portable device and typed endpoint infrastructure, targeting Zig 0.16/0.17 std.Io.
//! No allocation, runtime reflection, message wrappers, codec selection or scalar casts.
//! One canonical binary format: declaration order, little endian, no native padding.
//! Channel contract: send accepts an entire packet or fails without accepting it;
//! successful return permits immediate reuse of the caller's buffer. receive returns
//! one whole packet or null. Streams must reassemble packets before returning them.
const std = @import("std");

pub const Access = enum { controllable, runtime, private };
pub const Selection = union(enum) {
    all,
    published,
    controllable,
    runtime,
    fields: []const []const u8,
};
pub const MessageConfig = struct {
    Data: type,
    selection: Selection = .all,
};
pub const Direction = enum { tx, rx };

const StructField = struct {
    name: [:0]const u8,
    type: type,
    is_comptime: bool,
};

fn structFields(comptime T: type) [@typeInfo(T).@"struct".field_names.len]StructField {
    const info = @typeInfo(T).@"struct";
    var out: [@typeInfo(T).@"struct".field_names.len]StructField = undefined;
    for (info.field_names, info.field_types, info.field_attrs, 0..) |name, field_type, attrs, i| {
        out[i] = .{
            .name = name,
            .type = field_type,
            .is_comptime = attrs.@"comptime",
        };
    }
    return out;
}

fn unsignedBits(comptime bits: u16) type {
    return switch (bits) {
        16 => u16,
        32 => u32,
        64 => u64,
        128 => u128,
        else => @compileError("Unsupported float width"),
    };
}

fn accessOf(comptime T: type, comptime name: []const u8) Access {
    if (comptime @hasDecl(T, "io")) {
        if (comptime @hasField(@TypeOf(T.io), name)) return @field(T.io, name);
    }
    return .private;
}
fn selected(comptime cfg: MessageConfig, comptime name: []const u8) bool {
    const a = accessOf(cfg.Data, name);
    return switch (cfg.selection) {
        .all => true,
        .published => a != .private,
        .controllable => a == .controllable,
        .runtime => a == .runtime,
        .fields => |names| blk: {
            for (names) |n| if (std.mem.eql(u8, n, name)) break :blk true;
            break :blk false;
        },
    };
}
fn checkConfig(comptime cfg: MessageConfig, comptime direction: Direction) void {
    const T = cfg.Data;
    if (@typeInfo(T) != .@"struct") @compileError("Endpoint data must be a struct");
    const annotated = @hasDecl(T, "io");
    if (annotated) {
        for (structFields(@TypeOf(T.io))) |f| {
            if (!@hasField(T, f.name)) @compileError("Unknown io field: " ++ f.name);
            if (f.type != Access) @compileError("io metadata must use Access");
        }
        if (cfg.selection == .all) @compileError("Annotated contexts require an explicit selection");
    }
    if (cfg.selection == .fields) {
        const names = cfg.selection.fields;
        for (names, 0..) |name, i| {
            if (!@hasField(T, name)) @compileError("Unknown selected field: " ++ name);
            for (names[0..i]) |previous| {
                if (std.mem.eql(u8, name, previous)) @compileError("Duplicate field: " ++ name);
            }
        }
    }
    for (structFields(T)) |f| {
        if (!selected(cfg, f.name)) continue;
        if (f.is_comptime) @compileError("Cannot transmit comptime field: " ++ f.name);
        if (annotated) {
            const a = accessOf(T, f.name);
            if (a == .private) @compileError("Cannot expose private field: " ++ f.name);
            if (direction == .rx) {
                // Runtime input is an explicit device binding (e.g. IMU input).
                // Ordinary control endpoints may only write controllable fields.
                if (cfg.selection == .runtime) {
                    if (a != .runtime) @compileError("Invalid runtime input");
                } else if (a != .controllable) {
                    @compileError("Receive selection includes read-only field: " ++ f.name);
                }
            }
        }
        _ = Binary.size(f.type);
    }
}

/// Fixed-size binary encoding. Optional values reserve their full payload size;
/// null uses a zero tag and zero-filled payload. Pointers, slices, untagged unions,
/// and target-dependent integer types are not transmitted. Use bounded arrays
/// plus an explicit length for variable data. Use device buffer handles for images.
pub const Binary = struct {
    pub fn size(comptime T: type) usize {
        return switch (@typeInfo(T)) {
            .int => blk: {
                if (T == usize or T == isize) @compileError("Use a fixed-width integer");
                if (@bitSizeOf(T) == 0 or @bitSizeOf(T) % 8 != 0)
                    @compileError("Only nonzero byte-width integers are supported");
                break :blk @bitSizeOf(T) / 8;
            },
            .float => blk: {
                if (T != f16 and T != f32 and T != f64 and T != f128)
                    @compileError("Unsupported floating-point width");
                break :blk @bitSizeOf(T) / 8;
            },
            .bool => 1,
            .@"enum" => |e| size(e.tag_type),
            .array => |a| a.len * size(a.child),
            .vector => |v| v.len * size(v.child),
            .optional => |o| 1 + size(o.child),
            .@"struct" => blk: {
                // Nested access-controlled contexts must be projected separately.
                if (@hasDecl(T, "io")) @compileError("Project nested annotated contexts separately");
                comptime var n: usize = 0;
                inline for (structFields(T)) |f| {
                    if (f.is_comptime) @compileError("Comptime fields are not binary values");
                    n += size(f.type);
                }
                break :blk n;
            },
            else => @compileError("Unsupported binary type: " ++ @typeName(T)),
        };
    }

    /// Internal unchecked capacity: callers supply exactly size(T) bytes.
    fn put(comptime T: type, value: T, out: []u8) void {
        switch (@typeInfo(T)) {
            .int => std.mem.writeInt(T, out[0..(comptime size(T))], value, .little),
            .float => {
                const U = comptime unsignedBits(@bitSizeOf(T));
                std.mem.writeInt(U, out[0..(comptime size(T))], @bitCast(value), .little);
            },
            .bool => out[0] = @intFromBool(value),
            .@"enum" => |e| put(e.tag_type, @intFromEnum(value), out),
            .array => |a| {
                const n = comptime size(a.child);
                for (0..a.len) |i| put(a.child, value[i], out[i*n..][0..n]);
            },
            .vector => |v| {
                const n = comptime size(v.child);
                inline for (0..v.len) |i| put(v.child, value[i], out[i*n..][0..n]);
            },
            .optional => |o| {
                if (value) |v| {
                    out[0] = 1;
                    put(o.child, v, out[1..]);
                } else @memset(out, 0);
            },
            .@"struct" => {
                comptime var offset: usize = 0;
                inline for (structFields(T)) |f| {
                    const n = comptime size(f.type);
                    put(f.type, @field(value, f.name), out[offset..][0..n]);
                    offset += n;
                }
            },
            else => @compileError("Unsupported binary type"),
        }
    }
    fn get(comptime T: type, in: []const u8) error{InvalidEncoding}!T {
        switch (@typeInfo(T)) {
            .int => return std.mem.readInt(T, in[0..(comptime size(T))], .little),
            .float => {
                const U = comptime unsignedBits(@bitSizeOf(T));
                return @bitCast(std.mem.readInt(U, in[0..(comptime size(T))], .little));
            },
            .bool => return switch (in[0]) { 0 => false, 1 => true, else => error.InvalidEncoding },
            .@"enum" => |e| {
                const tag = try get(e.tag_type, in);
                if (comptime e.mode != .exhaustive) return @enumFromInt(tag);
                inline for (e.field_values) |field_value| {
                    if (tag == field_value) return @enumFromInt(tag);
                }
                return error.InvalidEncoding;
            },
            .array => |a| {
                var result: T = undefined;
                const n = comptime size(a.child);
                for (0..a.len) |i| result[i] = try get(a.child, in[i*n..][0..n]);
                return result;
            },
            .vector => |v| {
                var result: T = undefined;
                const n = comptime size(v.child);
                inline for (0..v.len) |i| result[i] = try get(v.child, in[i*n..][0..n]);
                return result;
            },
            .optional => |o| {
                switch (in[0]) {
                    0 => {
                        for (in[1..]) |byte| if (byte != 0) return error.InvalidEncoding;
                        return null;
                    },
                    1 => return try get(o.child, in[1..]),
                    else => return error.InvalidEncoding,
                }
            },
            .@"struct" => {
                var result: T = undefined;
                comptime var offset: usize = 0;
                inline for (structFields(T)) |f| {
                    const n = comptime size(f.type);
                    @field(result, f.name) = try get(f.type, in[offset..][0..n]);
                    offset += n;
                }
                return result;
            },
            else => @compileError("Unsupported binary type"),
        }
    }
    pub fn encode(comptime T: type, value: *const T, out: []u8) !void {
        if (out.len != size(T)) return error.InvalidLength;
        put(T, value.*, out);
    }
    pub fn decode(comptime T: type, in: []const u8) !T {
        if (in.len != size(T)) return error.InvalidLength;
        return get(T, in);
    }
};

// FNV-1a over canonical schema tokens; not a security/authentication primitive.
fn hashBytes(h: u64, bytes: []const u8) u64 {
    var result = h;
    for (bytes) |b| result = (result ^ b) *% 1099511628211;
    return result;
}
fn hashNumber(h: u64, n: u64) u64 {
    var bytes: [8]u8 = undefined;
    std.mem.writeInt(u64, &bytes, n, .little);
    return hashBytes(h, &bytes);
}
fn hashName(h: u64, name: []const u8) u64 {
    return hashBytes(hashNumber(h, name.len), name);
}
fn hashType(comptime T: type, seed: u64) u64 {
    var h = seed;
    switch (@typeInfo(T)) {
        .int, .float, .bool => return hashName(h, @typeName(T)),
        .array => |a| return hashType(a.child, hashNumber(hashName(h, "array"), a.len)),
        .vector => |v| return hashType(v.child, hashNumber(hashName(h, "vector"), v.len)),
        .optional => |o| return hashType(o.child, hashName(h, "optional")),
        .@"enum" => |e| {
            h = hashType(e.tag_type, hashName(h, "enum"));
            h = hashNumber(h, @intFromBool(e.mode == .exhaustive));
            h = hashNumber(h, e.field_names.len);
            inline for (e.field_names, e.field_values) |name, field_value| {
                h = hashName(h, name);
                // Format at compile time, including negative or wide tags.
                h = hashName(h, std.fmt.comptimePrint("{d}", .{field_value}));
            }
            return h;
        },
        .@"struct" => {
            const fields = structFields(T);
            h = hashNumber(hashName(h, "struct"), fields.len);
            inline for (fields) |f| h = hashType(f.type, hashName(h, f.name));
            return h;
        },
        else => @compileError("Unsupported schema type"),
    }
}

/// Internal compile-time specialization. Selected fields retain declaration order.
/// No runtime field table or offsets need to be stored. Validation checks the
/// entire immutable input before commit; only selected fields are overwritten.
pub fn Schema(comptime cfg: MessageConfig, comptime direction: Direction) type {
    @setEvalBranchQuota(100000);
    comptime checkConfig(cfg, direction);
    const T = cfg.Data;
    const fields = structFields(T);
    const payload_size = comptime blk: {
        var n: usize = 0;
        for (fields) |f| {
            if (selected(cfg, f.name)) n += Binary.size(f.type);
        }
        break :blk n;
    };
    const fingerprint = comptime blk: {
        var h = hashName(14695981039346656037, "robotics-binary-v1-le");
        for (fields) |f| {
            if (selected(cfg, f.name)) h = hashType(f.type, hashName(h, f.name));
        }
        break :blk h;
    };
    return struct {
        pub const Data = T;
        pub const encoded_size = payload_size;
        pub const hash = fingerprint;

        pub fn encode(source: *const T, out: []u8) !void {
            if (out.len != encoded_size) return error.InvalidLength;
            comptime var offset: usize = 0;
            inline for (fields) |f| {
                if (comptime selected(cfg, f.name)) {
                    const n = comptime Binary.size(f.type);
                    Binary.put(f.type, @field(source.*, f.name), out[offset..][0..n]);
                    offset += n;
                }
            }
        }
        /// Checks structural encoding, not physical safety or authentication.
        pub fn validate(payload: []const u8) !void {
            if (payload.len != encoded_size) return error.InvalidLength;
            comptime var offset: usize = 0;
            inline for (fields) |f| {
                if (comptime selected(cfg, f.name)) {
                    const n = comptime Binary.size(f.type);
                    _ = try Binary.get(f.type, payload[offset..][0..n]);
                    offset += n;
                }
            }
        }
        /// Precondition: validate succeeded on these same immutable bytes.
        fn commit(destination: *T, payload: []const u8) void {
            if (comptime direction != .rx) @compileError("Cannot commit a transmit schema");
            comptime var offset: usize = 0;
            inline for (fields) |f| {
                if (comptime selected(cfg, f.name)) {
                    const n = comptime Binary.size(f.type);
                    @field(destination.*, f.name) = Binary.get(f.type, payload[offset..][0..n]) catch unreachable;
                    offset += n;
                }
            }
        }
        /// Use to inspect candidate fields during application validation.
        pub fn readField(comptime name: []const u8, payload: []const u8) !@FieldType(T, name) {
            if (comptime !@hasField(T, name) or !selected(cfg, name)) @compileError("Field not in message: " ++ name);
            if (payload.len != encoded_size) return error.InvalidLength;
            const offset = comptime blk: {
                var n: usize = 0;
                for (fields) |f| {
                    if (!selected(cfg, f.name)) continue;
                    if (std.mem.eql(u8, f.name, name)) break :blk n;
                    n += Binary.size(f.type);
                }
                unreachable;
            };
            const n = comptime Binary.size(@FieldType(T, name));
            return Binary.get(@FieldType(T, name), payload[offset..][0..n]);
        }
    };
}

/// Protocols operate on complete packets. The endpoint writes the payload
/// directly into the final packet buffer, with no intermediate message buffer.
pub const RawProtocol = struct {
    pub const header_size = 0;
    pub const trailer_size = 0;
    pub fn seal(packet: []u8, schema_hash: u64) void { _ = packet; _ = schema_hash; }
    pub fn open(packet: []const u8, schema_hash: u64) ![]const u8 { _ = schema_hash; return packet; }
};
/// [8-byte schema hash][payload][4-byte CRC32 of header + payload].
/// Detects accidental corruption and incompatible types, NOT malicious input.
pub const RoboticsProtocol = struct {
    pub const header_size = 8;
    pub const trailer_size = 4;
    pub fn seal(packet: []u8, schema_hash: u64) void {
        std.mem.writeInt(u64, packet[0..8], schema_hash, .little);
        const end = packet.len - 4;
        std.mem.writeInt(u32, packet[end..][0..4], std.hash.Crc32.hash(packet[0..end]), .little);
    }
    pub fn open(packet: []const u8, schema_hash: u64) ![]const u8 {
        if (packet.len < header_size + trailer_size) return error.InvalidLength;
        const end = packet.len - 4;
        if (std.mem.readInt(u32, packet[end..][0..4], .little) != std.hash.Crc32.hash(packet[0..end])) return error.BadChecksum;
        if (std.mem.readInt(u64, packet[0..8], .little) != schema_hash) return error.SchemaMismatch;
        return packet[8..end];
    }
};

pub fn Endpoint(comptime Channel: type, comptime Protocol: type,
    comptime Tx: MessageConfig, comptime Rx: MessageConfig) type {
    const TX = Schema(Tx, .tx);
    const RX = Schema(Rx, .rx);
    return struct {
        const Self = @This();
        pub const TxSchema = TX;
        pub const RxSchema = RX;
        pub const tx_size = Protocol.header_size + TX.encoded_size + Protocol.trailer_size;
        pub const rx_size = Protocol.header_size + RX.encoded_size + Protocol.trailer_size;
        channel: Channel,
        tx_buffer: [tx_size]u8 = undefined,
        rx_buffer: [rx_size]u8 = undefined,

        pub fn init(channel: Channel) Self { return .{ .channel = channel }; }
        pub fn send(self: *Self, io: std.Io, source: *const Tx.Data) !void {
            try TX.encode(source, self.tx_buffer[Protocol.header_size..][0..TX.encoded_size]);
            Protocol.seal(&self.tx_buffer, TX.hash);
            try self.channel.send(io, &self.tx_buffer);
        }
        fn receivePayload(self: *Self, io: std.Io) !?[]const u8 {
            const n = (try self.channel.receive(io, &self.rx_buffer)) orelse return null;
            if (n != rx_size) return error.InvalidLength;
            const payload = try Protocol.open(self.rx_buffer[0..n], RX.hash);
            try RX.validate(payload);
            return payload;
        }
        pub fn receiveInto(self: *Self, io: std.Io, destination: *Rx.Data) !bool {
            const payload = (try self.receivePayload(io)) orelse return false;
            RX.commit(destination, payload);
            return true;
        }
        /// Validator signature: fn(*const Rx.Data, []const u8) !void.
        /// Use RxSchema.readField to inspect incoming values before commit.
        /// Must not mutate destination or packet. For actual actuators, use
        /// this method or an equivalent application-level safety check.
        pub fn receiveIntoChecked(self: *Self, io: std.Io, destination: *Rx.Data, comptime validate: anytype) !bool {
            const payload = (try self.receivePayload(io)) orelse return false;
            try validate(destination, payload);
            RX.commit(destination, payload);
            return true;
        }
        pub fn receive(self: *Self, io: std.Io) !?Rx.Data {
            if (comptime Rx.selection != .all) @compileError("Partial messages require receiveInto");
            var value: Rx.Data = undefined;
            if (!try self.receiveInto(io, &value)) return null;
            return value;
        }
        /// Optional channel progress hook (e.g. buffered serial transmission).
        pub fn poll(self: *Self, io: std.Io) !void {
            if (comptime @hasDecl(Channel, "poll")) try self.channel.poll(io);
        }
    };
}

/// In-process, single-threaded packet transport; one slot per direction.
/// Useful for deterministic simulation and tests. No implicit overwrite.
pub fn PacketSlot(comptime capacity: usize) type {
    return struct { bytes: [capacity]u8 = undefined, len: ?usize = null };
}
pub fn LocalChannel(comptime capacity: usize) type {
    const Slot = PacketSlot(capacity);
    return struct {
        const Self = @This();
        tx: *Slot,
        rx: *Slot,
        pub fn send(self: *Self, io: std.Io, bytes: []const u8) !void {
            _ = io;
            if (bytes.len > capacity) return error.MessageTooLarge;
            if (self.tx.len != null) return error.WouldBlock;
            @memcpy(self.tx.bytes[0..bytes.len], bytes);
            self.tx.len = bytes.len;
        }
        pub fn receive(self: *Self, io: std.Io, out: []u8) !?usize {
            _ = io;
            const n = self.rx.len orelse return null;
            self.rx.len = null;
            if (n > out.len) return error.BufferTooSmall;
            @memcpy(out[0..n], self.rx.bytes[0..n]);
            return n;
        }
    };
}

/// UDP adapter for std.Io.net. Socket creation/binding/closing remains with
/// the caller. Receive is polled with zero timeout. Socket.send is synchronous
/// and its actual latency depends on the Io backend; not a hard RT guarantee.
pub const UdpChannel = struct {
    socket: std.Io.net.Socket,
    destination: std.Io.net.IpAddress,
    pub fn send(self: *UdpChannel, io: std.Io, bytes: []const u8) !void {
        try self.socket.send(io, &self.destination, bytes);
    }
    pub fn receive(self: *UdpChannel, io: std.Io, out: []u8) !?usize {
        const packet = self.socket.receiveTimeout(io, out, .{
            .duration = .{ .raw = .fromMilliseconds(0), .clock = .awake },
        }) catch |err| switch (err) {
            error.Timeout => return null,
            else => return err,
        };
        if (packet.flags.trunc) return error.BufferTooSmall;
        return packet.data.len;
    }
};

/// UART/USB-serial/TCP framing adapter. Driver provides nonblocking
/// read(io, []u8) !usize and write(io, []const u8) !usize; zero means no progress.
/// A two-byte little-endian length precedes every complete Protocol packet.
/// Both peers must use this framing. This is not the old Proteus serial format.
/// A bad length or disconnected stream requires reset/reconnect (no resync).
/// send queues one packet; poll performs at most one driver write per call.
pub fn StreamChannel(comptime Driver: type, comptime capacity: usize) type {
    if (capacity == 0 or capacity > 65535) @compileError("Invalid stream capacity");
    return struct {
        const Self = @This();
        driver: Driver,
        tx: [capacity + 2]u8 = undefined,
        tx_len: usize = 0,
        tx_pos: usize = 0,
        prefix: [2]u8 = undefined,
        prefix_pos: usize = 0,
        rx: [capacity]u8 = undefined,
        rx_len: usize = 0,
        rx_pos: usize = 0,
        failed: bool = false,

        pub fn send(self: *Self, io: std.Io, bytes: []const u8) !void {
            _ = io;
            if (self.failed) return error.StreamDesynchronized;
            if (self.tx_len != 0) return error.WouldBlock;
            if (bytes.len == 0 or bytes.len > capacity) return error.MessageTooLarge;
            std.mem.writeInt(u16, self.tx[0..2], @intCast(bytes.len), .little);
            @memcpy(self.tx[2..][0..bytes.len], bytes);
            self.tx_len = bytes.len + 2;
            self.tx_pos = 0;
        }
        pub fn poll(self: *Self, io: std.Io) !void {
            if (self.failed) return error.StreamDesynchronized;
            if (self.tx_len == 0) return;
            const remaining = self.tx[self.tx_pos..self.tx_len];
            const n = self.driver.write(io, remaining) catch |err| { self.failed = true; return err; };
            if (n > remaining.len) { self.failed = true; return error.InvalidDriverResult; }
            self.tx_pos += n;
            if (self.tx_pos == self.tx_len) { self.tx_len = 0; self.tx_pos = 0; }
        }
        pub fn receive(self: *Self, io: std.Io, out: []u8) !?usize {
            if (self.failed) return error.StreamDesynchronized;
            if (self.prefix_pos < 2) {
                const part = self.prefix[self.prefix_pos..];
                const n = self.driver.read(io, part) catch |err| { self.failed = true; return err; };
                if (n > part.len) { self.failed = true; return error.InvalidDriverResult; }
                self.prefix_pos += n;
                if (self.prefix_pos < 2) return null;
                self.rx_len = std.mem.readInt(u16, &self.prefix, .little);
                if (self.rx_len == 0 or self.rx_len > capacity) {
                    self.failed = true; return error.InvalidFrameLength;
                }
            }
            const part = self.rx[self.rx_pos..self.rx_len];
            const n = self.driver.read(io, part) catch |err| { self.failed = true; return err; };
            if (n > part.len) { self.failed = true; return error.InvalidDriverResult; }
            self.rx_pos += n;
            if (self.rx_pos != self.rx_len) return null;
            const len = self.rx_len;
            self.prefix_pos = 0; self.rx_pos = 0; self.rx_len = 0;
            if (len > out.len) return error.BufferTooSmall;
            @memcpy(out[0..len], self.rx[0..len]);
            return len;
        }
    };
}
pub const SerialChannel = StreamChannel;

/// Optional type-erased channel, only for runtime backend interchangeability.
/// Static endpoints can use concrete channels directly instead.
pub const AnyChannel = struct {
    userdata: *anyopaque,
    vtable: *const VTable,
    pub const VTable = struct {
        send: *const fn (*anyopaque, std.Io, []const u8) anyerror!void,
        receive: *const fn (*anyopaque, std.Io, []u8) anyerror!?usize,
        poll: *const fn (*anyopaque, std.Io) anyerror!void,
    };
    pub fn send(self: *AnyChannel, io: std.Io, bytes: []const u8) !void { return self.vtable.send(self.userdata, io, bytes); }
    pub fn receive(self: *AnyChannel, io: std.Io, out: []u8) !?usize { return self.vtable.receive(self.userdata, io, out); }
    pub fn poll(self: *AnyChannel, io: std.Io) !void { return self.vtable.poll(self.userdata, io); }
    pub fn init(driver: anytype) AnyChannel {
        const D = @TypeOf(driver.*);
        const Adapter = struct {
            fn cast(p: *anyopaque) *D { return @ptrCast(@alignCast(p)); }
            fn sendImpl(p: *anyopaque, io: std.Io, bytes: []const u8) anyerror!void { return cast(p).send(io, bytes); }
            fn receiveImpl(p: *anyopaque, io: std.Io, out: []u8) anyerror!?usize { return cast(p).receive(io, out); }
            fn pollImpl(p: *anyopaque, io: std.Io) anyerror!void {
                if (comptime @hasDecl(D, "poll")) try cast(p).poll(io);
            }
            const table: VTable = .{ .send = sendImpl, .receive = receiveImpl, .poll = pollImpl };
        };
        return .{ .userdata = driver, .vtable = &Adapter.table };
    }
};

/// Device wrappers forward to concrete hardware or simulated drivers.
/// Frame is a borrowed resource; do not release until all consumers finish.
pub fn Camera(comptime Driver: type) type {
    return struct {
        const Self = @This();
        pub const Frame = Driver.Frame;
        pub const Config = Driver.Config;
        driver: Driver,
        pub fn configure(self: *Self, io: std.Io, config: Config) !void { try self.driver.configure(io, config); }
        pub fn acquire(self: *Self, io: std.Io) !?Frame { return self.driver.acquire(io); }
        pub fn release(self: *Self, io: std.Io, frame: Frame) !void { try self.driver.release(io, frame); }
    };
}
pub fn Motor(comptime Driver: type, comptime Scalar: type) type {
    return struct {
        const Self = @This();
        driver: Driver,
        pub fn setVelocity(self: *Self, io: std.Io, velocity: Scalar) !void { try self.driver.setVelocity(io, velocity); }
        pub fn stop(self: *Self, io: std.Io) !void { try self.driver.stop(io); }
    };
}
