const std = @import("std");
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

// null selects all fields of a plain struct, or all non-private tagged
// fields of an annotated struct. An explicit enum value selects exactly that tag.
fn participates(comptime T: type, comptime group: anytype, comptime name: []const u8) bool {
    if (comptime !@hasDecl(T, "io")) return true;
    if (comptime !@hasField(@TypeOf(T.io), name)) return false;
    const tag = @field(T.io, name);
    if (comptime std.mem.eql(u8, @tagName(tag), "private")) return false;
    if (comptime @TypeOf(group) == @TypeOf(null)) return true;
    return tag == group;
}

fn checkSelection(comptime T: type, comptime group: anytype) void {
    if (@typeInfo(T) != .@"struct") @compileError("Schema requires a struct");
    if (@typeInfo(T).@"struct".layout == .@"packed") @compileError("Packed structs are not supported");
    if (@hasDecl(T, "io")) {
        const M = @TypeOf(T.io);
        if (@typeInfo(M) != .@"struct") @compileError("io must be a struct of enum tags");
        const metadata = structFields(M);
        if (metadata.len == 0) @compileError("Empty io metadata; remove it or tag a field");
        const Tag = metadata[0].type;
        if (@typeInfo(Tag) != .@"enum") @compileError("io metadata must use enum values");
        for (metadata) |f| {
            if (!@hasField(T, f.name)) @compileError("Unknown io field: " ++ f.name);
            if (f.type != Tag) @compileError("All io tags must use the same enum type");
        }
        if (@TypeOf(group) != @TypeOf(null)) {
            if (@TypeOf(group) != Tag) @compileError("Schema group must be an io enum value");
            if (std.mem.eql(u8, @tagName(group), "private")) @compileError("Private fields cannot be transmitted");
        }
    } else if (@TypeOf(group) != @TypeOf(null)) {
        @compileError("Use null for a struct without io metadata");
    }
}

/// Internal fixed-size binary encoding. Optional values reserve their full payload size;
/// null uses a zero tag and zero-filled payload. Pointers, slices, untagged unions,
/// packed structs and target-dependent integer types are not transmitted. Use bounded
/// arrays plus an explicit length for variable data. Use device buffer handles for images.
const Binary = struct {
    fn size(comptime T: type) usize {
        return switch (@typeInfo(T)) {
            .int => blk: {
                if (T == usize or T == isize) @compileError("Use a fixed-width integer");
                if (@bitSizeOf(T) == 0 or @bitSizeOf(T) % 8 != 0)
                    @compileError("Only nonzero byte-width integers are supported");
                break :blk @bitSizeOf(T) / 8;
            },
            .float => blk: {
                if (T != f32 and T != f64) @compileError("Only f32 and f64 are supported");
                break :blk @bitSizeOf(T) / 8;
            },
            .bool => 1,
            .@"enum" => |e| size(e.tag_type),
            .array => |a| a.len * size(a.child),
            .vector => |v| v.len * size(v.child),
            .optional => |o| 1 + size(o.child),
            .@"struct" => |info| blk: {
                if (info.layout == .@"packed") @compileError("Packed structs are not supported");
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

    /// Scalars only. Callers supply exactly size(T) bytes.
    fn put(comptime T: type, value: T, out: []u8) void {
        switch (@typeInfo(T)) {
            .int => std.mem.writeInt(T, out[0..(comptime size(T))], value, .little),
            .float => std.mem.writeInt(@Int(.unsigned, @bitSizeOf(T)), out[0..(comptime size(T))], @bitCast(value), .little),
            .bool => out[0] = @intFromBool(value),
            .@"enum" => |e| put(e.tag_type, @backingInt(value), out),
            else => @compileError("Not a scalar binary type: " ++ @typeName(T)),
        }
    }

    /// Scalars only. Rejects non-canonical bool and enum encodings.
    fn get(comptime T: type, in: []const u8) error{InvalidEncoding}!T {
        switch (@typeInfo(T)) {
            .int => return std.mem.readInt(T, in[0..(comptime size(T))], .little),
            .float => return @bitCast(std.mem.readInt(@Int(.unsigned, @bitSizeOf(T)), in[0..(comptime size(T))], .little)),
            .bool => return switch (in[0]) {
                0 => false,
                1 => true,
                else => error.InvalidEncoding,
            },
            .@"enum" => |e| {
                const tag = try get(e.tag_type, in);
                if (comptime e.mode != .exhaustive) return @fromBackingInt(@intCast(tag));
                inline for (e.field_values) |field_value| {
                    if (tag == field_value) return @fromBackingInt(@intCast(tag));
                }
                return error.InvalidEncoding;
            },
            else => @compileError("Not a scalar binary type: " ++ @typeName(T)),
        }
    }

    /// Pointer-based traversal avoids aggregate temporaries.
    fn putFrom(comptime T: type, source: *const T, out: []u8) void {
        if (comptime memoryMatchesCanonical(T)) {
            @memcpy(out, std.mem.asBytes(source));
            return;
        }
        switch (@typeInfo(T)) {
            .array => |a| {
                const n = comptime size(a.child);
                for (0..a.len) |i| putFrom(a.child, &source.*[i], out[i * n ..][0..n]);
            },
            .vector => |v| {
                const n = comptime size(v.child);
                inline for (0..v.len) |i| put(v.child, source.*[i], out[i * n ..][0..n]);
            },
            .optional => |o| {
                if (source.*) |*value| {
                    out[0] = 1;
                    putFrom(o.child, value, out[1..]);
                } else @memset(out, 0);
            },
            .@"struct" => {
                comptime var offset: usize = 0;
                inline for (structFields(T)) |f| {
                    const n = comptime size(f.type);
                    putFrom(f.type, &@field(source.*, f.name), out[offset..][0..n]);
                    offset += n;
                }
            },
            else => put(T, source.*, out),
        }
    }

    /// With null, validate without materializing values. A destination requires
    /// already-validated, nonoverlapping bytes and permits the native copy path.
    fn read(comptime T: type, bytes: []const u8, destination: anytype) error{InvalidEncoding}!void {
        const writing = @TypeOf(destination) != @TypeOf(null);
        if (comptime writing and memoryMatchesCanonical(T)) {
            @memcpy(std.mem.asBytes(destination), bytes);
            return;
        }
        switch (@typeInfo(T)) {
            .array => |a| {
                const n = comptime size(a.child);
                for (0..a.len) |i| try read(a.child, bytes[i * n ..][0..n], if (writing) &destination.*[i] else null);
            },
            .vector => |v| {
                const n = comptime size(v.child);
                inline for (0..v.len) |i| {
                    if (writing) destination.*[i] = try get(v.child, bytes[i * n ..][0..n]) else try read(v.child, bytes[i * n ..][0..n], null);
                }
            },
            .optional => |o| switch (bytes[0]) {
                0 => if (writing) {
                    destination.* = null;
                } else for (bytes[1..]) |b| if (b != 0) return error.InvalidEncoding,
                1 => {
                    if (writing) destination.* = @as(o.child, undefined);
                    try read(o.child, bytes[1..], if (writing) &destination.*.? else null);
                },
                else => return error.InvalidEncoding,
            },
            .@"struct" => {
                comptime var offset: usize = 0;
                inline for (structFields(T)) |f| {
                    const n = comptime size(f.type);
                    try read(f.type, bytes[offset..][0..n], if (writing) &@field(destination.*, f.name) else null);
                    offset += n;
                }
            },
            else => if (writing) {
                destination.* = try get(T, bytes);
            } else if (T == bool or @typeInfo(T) == .@"enum") {
                _ = try get(T, bytes);
            },
        }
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

/// True when `T`'s in-memory bytes are exactly the canonical little-endian encoding.
/// Rejects padding, pointers, slices, optional tags, and native endian mismatches.
/// Only called on types that already passed Binary.size.
fn memoryMatchesCanonical(comptime T: type) bool {
    if (@import("builtin").cpu.arch.endian() != .little) return false;
    return switch (@typeInfo(T)) {
        .int, .float => @sizeOf(T) * 8 == @bitSizeOf(T),
        .bool => false, // Do not assume canonical native bool representation.
        .@"enum" => |e| @sizeOf(T) == @sizeOf(e.tag_type) and memoryMatchesCanonical(e.tag_type),
        // The size check also rejects sentinel arrays.
        .array => |a| memoryMatchesCanonical(a.child) and @sizeOf(T) == a.len * @sizeOf(a.child),
        .vector => false, // Native vector lane layout is target dependent.
        .@"struct" => blk: {
            if (@hasDecl(T, "io")) break :blk false;
            const fields = structFields(T);
            comptime var offset: usize = 0;
            inline for (fields) |f| {
                if (f.is_comptime or !memoryMatchesCanonical(f.type)) break :blk false;
                if (@offsetOf(T, f.name) != offset) break :blk false;
                offset += @sizeOf(f.type);
            }
            break :blk @sizeOf(T) == offset;
        },
        else => false,
    };
}

const WireField = struct { name: [:0]const u8, type: type, start: usize, end: usize };

/// Generates operations on existing storage; no new payload struct or runtime object.
pub fn Schema(comptime T: type, comptime group: anytype) type {
    @setEvalBranchQuota(100000);
    comptime checkSelection(T, group);
    const layout = comptime blk: {
        const all = structFields(T);
        var result: struct {
            fields: [all.len]WireField = undefined,
            count: usize = 0,
            size: usize = 0,
            hash: u64 = hashName(14695981039346656037, "robotics-binary-v1-le"),
            can_borrow: bool = true,
        } = .{};
        for (all) |f| {
            if (!participates(T, group, f.name)) continue;
            if (f.is_comptime) @compileError("Cannot transmit comptime field: " ++ f.name);
            const end = result.size + Binary.size(f.type);
            result.fields[result.count] = .{ .name = f.name, .type = f.type, .start = result.size, .end = end };
            result.size = end;
            result.count += 1;
            result.hash = hashType(f.type, hashName(result.hash, f.name));
            result.can_borrow = result.can_borrow and memoryMatchesCanonical(f.type);
        }
        if (@hasDecl(T, "io") and result.count == 0) @compileError("Schema has no participating fields");
        break :blk result;
    };
    const fields = layout.fields[0..layout.count];
    return struct {
        pub const Data = T;
        pub const field_count = fields.len;
        pub const size = layout.size;
        pub const hash = layout.hash;
        /// False when any selected field would transmit padding or a non-canonical representation.
        pub const can_borrow = layout.can_borrow;

        pub fn encode(source: *const T, out: []u8) !void {
            if (out.len != size) return error.InvalidLength;
            inline for (fields) |f| {
                Binary.putFrom(f.type, &@field(source.*, f.name), out[f.start..f.end]);
            }
        }
        /// Checks structural encoding, not physical safety or authentication.
        pub fn validate(payload: []const u8) !void {
            if (payload.len != size) return error.InvalidLength;
            inline for (fields) |f| try Binary.read(f.type, payload[f.start..f.end], null);
        }
        /// Precondition: validate succeeded on these same immutable bytes.
        fn commit(destination: *T, payload: []const u8) void {
            inline for (fields) |f| {
                Binary.read(f.type, payload[f.start..f.end], &@field(destination.*, f.name)) catch unreachable;
            }
        }

        /// Use to inspect candidate fields during application validation.
        pub fn readField(comptime name: []const u8, payload: []const u8) !@FieldType(T, name) {
            if (payload.len != size) return error.InvalidLength;
            const field = comptime blk: {
                for (fields) |f| {
                    if (std.mem.eql(u8, f.name, name)) break :blk f;
                }
                @compileError("Field not in message: " ++ name);
            };
            const bytes = payload[field.start..field.end];
            try Binary.read(field.type, bytes, null);
            var value: field.type = undefined;
            Binary.read(field.type, bytes, &value) catch unreachable;
            return value;
        }
        /// Slices alias `source` in declaration order and die with it.
        /// A synchronous caller must not retain them after returning.
        /// This compile-errors when `can_borrow` is false; encode a snapshot instead.
        pub fn borrowParts(source: *const T) [field_count][]const u8 {
            if (comptime !can_borrow) @compileError("Schema is not borrowable; encode a snapshot with encodePacket");
            var parts: [field_count][]const u8 = undefined;
            inline for (fields, 0..) |f, i| parts[i] = std.mem.asBytes(&@field(source.*, f.name));
            return parts;
        }
    };
}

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
    /// Writes the header and CRC around borrowed payload segments. Does not copy them.
    /// The slices must stay alive through a synchronous send and must not be retained after it returns.
    pub fn sealParts(header: []u8, parts: []const []const u8, trailer: []u8, schema_hash: u64) void {
        if (header.len != header_size or trailer.len != trailer_size) unreachable;
        std.mem.writeInt(u64, header[0..8], schema_hash, .little);
        var crc = std.hash.Crc32.init();
        crc.update(header);
        for (parts) |part| crc.update(part);
        std.mem.writeInt(u32, trailer[0..4], crc.final(), .little);
    }
    pub fn open(packet: []const u8, schema_hash: u64) ![]const u8 {
        if (packet.len < header_size + trailer_size) return error.InvalidLength;
        const end = packet.len - 4;
        if (std.mem.readInt(u32, packet[end..][0..4], .little) != std.hash.Crc32.hash(packet[0..end])) return error.BadChecksum;
        if (std.mem.readInt(u64, packet[0..8], .little) != schema_hash) return error.SchemaMismatch;
        return packet[8..end];
    }
};

pub fn packetSize(
    comptime Protocol: type,
    comptime S: type,
) usize {
    return Protocol.header_size + S.size + Protocol.trailer_size;
}

/// Encodes a snapshot into caller-owned memory. Returns the packet prefix of `buffer`.
pub fn encodePacket(
    comptime Protocol: type,
    comptime S: type,
    source: *const S.Data,
    buffer: []u8,
) ![]const u8 {
    const size = comptime packetSize(Protocol, S);
    if (buffer.len < size) return error.BufferTooSmall;
    const packet = buffer[0..size];
    try S.encode(source, packet[Protocol.header_size..][0..S.size]);
    Protocol.seal(packet, S.hash);
    return packet;
}

/// All payload segments borrow original storage. Header and trailer are caller-owned.
/// Keep all bytes unchanged until the synchronous send returns.
pub fn borrowPacket(comptime Protocol: type, comptime S: type, source: *const S.Data, header: *[Protocol.header_size]u8, trailer: *[Protocol.trailer_size]u8) [S.field_count + 2][]const u8 {
    const payload = S.borrowParts(source);
    Protocol.sealParts(header, &payload, trailer, S.hash);
    var result: [S.field_count + 2][]const u8 = undefined;
    result[0] = header;
    @memcpy(result[1..][0..S.field_count], &payload);
    result[result.len - 1] = trailer;
    return result;
}

fn validatedPayload(
    comptime Protocol: type,
    comptime S: type,
    packet: []const u8,
) ![]const u8 {
    if (packet.len != comptime packetSize(Protocol, S)) return error.InvalidLength;
    const payload = try Protocol.open(packet, S.hash);
    try S.validate(payload);
    return payload;
}

/// Validator that accepts every structurally valid payload.
pub fn acceptAll(_: anytype, _: []const u8) error{}!void {}

/// Checks the whole packet, then writes only the participating fields.
/// Receiving into a live context is an explicit caller decision, not a schema permission.
pub fn decodePacketInto(
    comptime Protocol: type,
    comptime S: type,
    packet: []const u8,
    destination: *S.Data,
) !void {
    return decodePacketIntoChecked(Protocol, S, packet, destination, acceptAll);
}

/// `validate` is `fn (*const S.Data, payload: []const u8) !void`.
/// It sees the opened payload and must not modify `destination`. A failure leaves `destination` unchanged.
/// Use `Schema.readField` to inspect candidate values.
pub fn decodePacketIntoChecked(
    comptime Protocol: type,
    comptime S: type,
    packet: []const u8,
    destination: *S.Data,
    comptime validate: anytype,
) !void {
    const payload = try validatedPayload(Protocol, S, packet);
    try validate(destination, payload);
    S.commit(destination, payload);
}

test "selected fields commit only after the whole packet passes validation" {
    const Access = enum { runtime, controllable };
    const Message = struct {
        private: u8,
        position: ?@Vector(3, f64),
        flags: [2]bool,
        pub const io = .{ .position = Access.controllable, .flags = Access.controllable };
    };
    const S = Schema(Message, Access.controllable);
    const P = RoboticsProtocol;
    const sent: Message = .{ .private = 9, .position = .{ 1, 2, 3 }, .flags = .{ true, false } };
    var received: Message = .{ .private = 7, .position = null, .flags = .{ false, true } };
    const initial = received;
    var packet: [packetSize(P, S)]u8 = undefined;
    _ = try encodePacket(P, S, &sent, &packet);
    const payload = packet[P.header_size..][0..S.size];
    try std.testing.expectEqual(sent.position, try S.readField("position", payload));
    const reject = struct {
        fn validate(_: *const Message, _: []const u8) !void {
            return error.Rejected;
        }
    }.validate;
    try std.testing.expectError(error.Rejected, decodePacketIntoChecked(P, S, &packet, &received, reject));
    try std.testing.expectEqual(initial, received);
    payload[payload.len - 1] = 2;
    P.seal(&packet, S.hash);
    try std.testing.expectError(error.InvalidEncoding, decodePacketInto(P, S, &packet, &received));
    try std.testing.expectEqual(initial, received);
    payload[payload.len - 1] = 0;
    P.seal(&packet, S.hash);
    try decodePacketInto(P, S, &packet, &received);
    try std.testing.expectEqual(Message{ .private = initial.private, .position = sent.position, .flags = sent.flags }, received);
}
