//! Versioned column files: one version byte, a comptime type hash, then length-prefixed columns.
//! Column payloads are aligned so a `Reader.fixed` over an aligned buffer can view them in place.
const std = @import("std");

const Io = std.Io;

pub const version: u8 = 1;

pub const ReadError = Io.Reader.Error || error{ TypeHashMismatch, UnsupportedVersion };
pub const WriteError = Io.Writer.Error || error{ColumnTooLarge};

/// `@embedFile` is byte-aligned. Catalog blobs are kept in an aligned image for row access.
pub fn alignedEmbed(comptime file: anytype) []const u8 {
    const Storage = struct {
        var ready = false;
        var bytes: [file.len]u8 align(@alignOf(u64)) = undefined;
    };
    if (!Storage.ready) {
        @memcpy(Storage.bytes[0..], file);
        Storage.ready = true;
    }
    return &Storage.bytes;
}

pub fn readCatalog(comptime Catalog: type, bytes: []const u8) ReadError!Catalog {
    var reader = Io.Reader.fixed(bytes);
    var catalog: Catalog = .{ .backing = bytes };
    try readTables(&reader, Catalog, &catalog);
    return catalog;
}

/// A slice field is hashed and stored as its element type (`[]const RobotEntity` matches `RobotEntity`).
/// A field named `backing` is the file bytes, not a column.
fn columnElement(comptime FieldType: type) type {
    return switch (@typeInfo(FieldType)) {
        .pointer => |p| switch (p.size) {
            .slice => p.child,
            else => FieldType,
        },
        else => FieldType,
    };
}

fn isBacking(comptime name: []const u8) bool {
    return std.mem.eql(u8, name, "backing");
}

pub fn typeHash(comptime T: type) u32 {
    @setEvalBranchQuota(1_000_000);
    var hash: u32 = 2166136261;
    const info = @typeInfo(T);
    switch (info) {
        .@"struct" => |s| {
            inline for (s.field_names, s.field_types) |name, FieldType| {
                if (comptime !isBacking(name)) {
                    for (name) |byte| hash = (hash ^ byte) *% 16777619;
                    hash = (hash ^ typeHash(columnElement(FieldType))) *% 16777619;
                }
            }
        },
        else => {
            const full = @typeName(T);
            const end = std.mem.indexOfScalar(u8, full, '(') orelse full.len;
            const bare = full[0..end];
            const start = if (std.mem.lastIndexOfScalar(u8, bare, '.')) |dot| dot + 1 else 0;
            for (bare[start..]) |byte| hash = (hash ^ byte) *% 16777619;
        },
    }
    return hash;
}

/// `Table` fields are the columns, in file order. A slice field's element type is the row type.
/// A `backing` field is skipped. `r` must be `Io.Reader.fixed` on that backing, positioned at the
/// start, and the buffer must be aligned to the strictest column alignment (8). Taken slices alias it.
pub fn readTables(r: *Io.Reader, comptime Table: type, out: anytype) ReadError!void {
    const found = try r.takeByte();
    if (found != version) return error.UnsupportedVersion;
    const hash = try r.takeInt(u32, .little);
    if (hash != typeHash(Table)) return error.TypeHashMismatch;

    const names = @typeInfo(Table).@"struct".field_names;
    inline for (names) |name| {
        if (comptime !isBacking(name)) {
            const T = columnElement(@FieldType(Table, name));
            const count = try r.takeInt(u32, .little);
            if (count == 0) {
                @field(out, name) = &.{};
            } else {
                const alignment = @alignOf(T);
                const mis = r.seek % alignment;
                if (mis != 0) _ = try r.take(alignment - mis);
                const raw = try r.take(@as(usize, count) * @sizeOf(T));
                @field(out, name) = @alignCast(std.mem.bytesAsSlice(T, raw));
            }
        }
    }
}

pub fn writeTables(w: *Io.Writer, comptime Table: type, columns: anytype) WriteError!void {
    try w.writeByte(version);
    try w.writeInt(u32, typeHash(Table), .little);
    inline for (@typeInfo(Table).@"struct".field_names) |name| {
        if (comptime !isBacking(name)) {
            const items = @field(columns, name);
            const T = columnElement(@FieldType(Table, name));
            if (items.len > std.math.maxInt(u32)) return error.ColumnTooLarge;
            try w.writeInt(u32, @intCast(items.len), .little);
            if (items.len != 0) {
                const alignment = @alignOf(T);
                const mis = w.end % alignment;
                if (mis != 0) try w.splatByteAll(0, alignment - mis);
                if (comptime switch (@typeInfo(T)) {
                    .@"struct" => |s| s.layout != .auto,
                    else => true,
                }) {
                    try w.writeAll(std.mem.sliceAsBytes(items));
                } else {
                    for (items) |item| try writeExtern(w, item);
                }
            }
        }
    }
}

pub fn writeAlloc(allocator: std.mem.Allocator, comptime Columns: type, columns: anytype) ![]align(@alignOf(u64)) u8 {
    var allocating = Io.Writer.Allocating.initAligned(allocator, .of(u64));
    defer allocating.deinit();
    try writeTables(&allocating.writer, Columns, columns);
    var list = allocating.toArrayListAligned(.of(u64));
    return try list.toOwnedSlice(allocator);
}

/// Declaration-order image with per-field alignment. Matches `extern struct` bytes.
fn writeExtern(w: *Io.Writer, value: anytype) WriteError!void {
    const T = @TypeOf(value);
    switch (@typeInfo(T)) {
        .@"struct" => |s| {
            if (s.layout != .auto) {
                try w.writeAll(std.mem.asBytes(&value));
                return;
            }
            var cursor: usize = 0;
            inline for (s.field_names, s.field_types) |name, FieldType| {
                const aligned = std.mem.alignForward(usize, cursor, @alignOf(FieldType));
                try w.splatByteAll(0, aligned - cursor);
                cursor = aligned;
                try writeExtern(w, @field(value, name));
                cursor += @sizeOf(FieldType);
            }
            const end = std.mem.alignForward(usize, cursor, @alignOf(T));
            try w.splatByteAll(0, end - cursor);
        },
        else => try w.writeAll(std.mem.asBytes(&value)),
    }
}

const compile = @import("Abi.zig").compile;

pub const SchemaField = extern struct {
    name_offset: u32,
    name_len: u32,
    type_name_offset: u32,
    type_name_len: u32,
    size: u32,
    alignment: u32,
};

pub const SchemaType = extern struct {
    name_offset: u32,
    name_len: u32,
    type_hash: u32,
    field_start: u32,
    field_count: u32,
};

/// Saved catalog layouts. `backing` is the file bytes, not a column.
pub const SchemaHistory = struct {
    backing: []const u8 = &.{},
    strings: []const u8 = &.{},
    types: []const SchemaType = &.{},
    fields: []const SchemaField = &.{},
};

const max_schema_types = 32;
const max_schema_fields = 256;
const max_schema_strings = 8192;

pub const Layout = struct {
    string_len: usize = 0,
    strings: [max_schema_strings]u8 = undefined,
    type_len: usize = 0,
    types: [max_schema_types]SchemaType = undefined,
    field_len: usize = 0,
    fields: [max_schema_fields]SchemaField = undefined,
};

pub const DiffText = struct {
    buf: [4096]u8 = undefined,
    len: usize = 0,

    fn add(self: *DiffText, text: []const u8) void {
        if (self.len + text.len > self.buf.len) return;
        @memcpy(self.buf[self.len..][0..text.len], text);
        self.len += text.len;
    }

    fn addNum(self: *DiffText, value: u32) void {
        var tmp: [10]u8 = undefined;
        var n = tmp.len;
        var rest = value;
        if (rest == 0) {
            self.add("0");
            return;
        }
        while (rest != 0) {
            n -= 1;
            tmp[n] = '0' + @as(u8, @intCast(rest % 10));
            rest /= 10;
        }
        self.add(tmp[n..]);
    }

    fn addHex(self: *DiffText, value: u32) void {
        const digits = "0123456789abcdef";
        var i: usize = 0;
        while (i < 8) : (i += 1) {
            const shift: u5 = @intCast(28 - i * 4);
            self.add(digits[(value >> shift) & 0xf ..][0..1]);
        }
    }
};

fn shortName(comptime T: type) []const u8 {
    const full = @typeName(T);
    const end = std.mem.indexOfScalar(u8, full, '(') orelse full.len;
    const dot = std.mem.lastIndexOfScalar(u8, full[0..end], '.') orelse return full[0..end];
    return full[dot + 1 .. end];
}

fn intern(layout: *Layout, text: []const u8) u32 {
    const start = layout.string_len;
    if (start + text.len > layout.strings.len) @panic("schema history string table is full");
    @memcpy(layout.strings[start..][0..text.len], text);
    layout.string_len = start + text.len;
    return @intCast(start);
}

fn layoutHas(layout: *const Layout, name: []const u8) bool {
    for (layout.types[0..layout.type_len]) |row| {
        const existing = layout.strings[row.name_offset..][0..row.name_len];
        if (std.mem.eql(u8, existing, name)) return true;
    }
    return false;
}

fn addStruct(layout: *Layout, comptime T: type) void {
    const name = shortName(T);
    if (layoutHas(layout, name)) return;
    if (layout.type_len >= layout.types.len or layout.field_len >= layout.fields.len) @panic("schema history layout is full");
    const field_start = layout.field_len;
    const info = @typeInfo(T).@"struct";
    inline for (info.field_names, info.field_types) |field_name, FieldType| {
        if (comptime isBacking(field_name)) continue;
        const Elem = columnElement(FieldType);
        const type_name = shortName(Elem);
        if (layout.field_len >= layout.fields.len) @panic("schema history layout is full");
        layout.fields[layout.field_len] = .{
            .name_offset = intern(layout, field_name),
            .name_len = field_name.len,
            .type_name_offset = intern(layout, type_name),
            .type_name_len = type_name.len,
            .size = @sizeOf(Elem),
            .alignment = @alignOf(Elem),
        };
        layout.field_len += 1;
    }
    layout.types[layout.type_len] = .{
        .name_offset = intern(layout, name),
        .name_len = name.len,
        .type_hash = typeHash(T),
        .field_start = @intCast(field_start),
        .field_count = @intCast(layout.field_len - field_start),
    };
    layout.type_len += 1;
    inline for (info.field_names, info.field_types) |field_name, FieldType| {
        if (comptime isBacking(field_name)) continue;
        const Elem = columnElement(FieldType);
        if (@typeInfo(Elem) == .@"struct") addStruct(layout, Elem);
    }
}

/// Field names, type names, sizes, and alignments for the catalog structs in this build.
pub fn catalogLayout() Layout {
    @setEvalBranchQuota(1_000_000);
    var layout: Layout = .{};
    addStruct(&layout, compile.RobotCatalog);
    addStruct(&layout, compile.SceneCatalog);
    return layout;
}

fn layoutColumns(layout: *const Layout) struct {
    strings: []const u8,
    types: []const SchemaType,
    fields: []const SchemaField,
} {
    return .{
        .strings = layout.strings[0..layout.string_len],
        .types = layout.types[0..layout.type_len],
        .fields = layout.fields[0..layout.field_len],
    };
}

fn historyName(strings: []const u8, offset: u32, len: u32) []const u8 {
    return strings[offset..][0..len];
}

fn newest(hist: SchemaHistory, name: []const u8) ?SchemaType {
    var found: ?SchemaType = null;
    for (hist.types) |row| {
        if (std.mem.eql(u8, historyName(hist.strings, row.name_offset, row.name_len), name)) found = row;
    }
    return found;
}

fn layoutType(layout: *const Layout, name: []const u8) ?SchemaType {
    for (layout.types[0..layout.type_len]) |row| {
        if (std.mem.eql(u8, historyName(&layout.strings, row.name_offset, row.name_len), name)) return row;
    }
    return null;
}

fn layoutField(layout: *const Layout, index: u32) SchemaField {
    return layout.fields[index];
}

fn diffStruct(
    diff: *DiffText,
    layout: *const Layout,
    hist: SchemaHistory,
    name: []const u8,
    seen: *[max_schema_types][]const u8,
    seen_len: *usize,
) void {
    for (seen.*[0..seen_len.*]) |prior| if (std.mem.eql(u8, prior, name)) return;
    if (seen_len.* >= seen.len) return;
    seen[seen_len.*] = name;
    seen_len.* += 1;

    const current = layoutType(layout, name) orelse return;
    const saved = newest(hist, name) orelse {
        diff.add(name);
        diff.add(" is missing from schema history\n");
        return;
    };
    if (saved.type_hash != current.type_hash) {
        diff.add(name);
        diff.add(" type hash ");
        diff.addHex(saved.type_hash);
        diff.add(" -> ");
        diff.addHex(current.type_hash);
        diff.add("\n");
    }

    var seen_field: [128]bool = @splat(false);
    var nested: [max_schema_types][]const u8 = undefined;
    var nested_len: usize = 0;
    var index: u32 = 0;
    while (index < current.field_count) : (index += 1) {
        const field = layoutField(layout, current.field_start + index);
        const field_name = historyName(&layout.strings, field.name_offset, field.name_len);
        const type_name = historyName(&layout.strings, field.type_name_offset, field.type_name_len);
        var match: ?SchemaField = null;
        var match_at: u32 = 0;
        var saved_index: u32 = 0;
        while (saved_index < saved.field_count) : (saved_index += 1) {
            const candidate = hist.fields[saved.field_start + saved_index];
            const candidate_name = historyName(hist.strings, candidate.name_offset, candidate.name_len);
            if (std.mem.eql(u8, candidate_name, field_name)) {
                match = candidate;
                match_at = saved_index;
                break;
            }
        }
        if (match == null) {
            diff.add(name);
            diff.add(" added ");
            diff.add(field_name);
            diff.add(": ");
            diff.add(type_name);
            diff.add("\n");
        } else {
            if (match_at < seen_field.len) seen_field[match_at] = true;
            const old = match.?;
            const old_type = historyName(hist.strings, old.type_name_offset, old.type_name_len);
            if (!std.mem.eql(u8, old_type, type_name) or old.size != field.size) {
                if (std.mem.eql(u8, old_type, type_name)) {
                    diff.add(field_name);
                    diff.add(" size ");
                    diff.addNum(old.size);
                    diff.add(" -> ");
                    diff.addNum(field.size);
                    diff.add("\n");
                } else {
                    diff.add(name);
                    diff.add(" ");
                    diff.add(field_name);
                    diff.add(": ");
                    diff.add(old_type);
                    diff.add(" -> ");
                    diff.add(type_name);
                    diff.add("\n");
                }
            } else if (old.alignment != field.alignment) {
                diff.add(name);
                diff.add(" ");
                diff.add(field_name);
                diff.add(" align ");
                diff.addNum(old.alignment);
                diff.add(" -> ");
                diff.addNum(field.alignment);
                diff.add("\n");
            }
            if (layoutType(layout, type_name) != null and newest(hist, type_name) != null) {
                const current_nested = layoutType(layout, type_name).?;
                const saved_nested = newest(hist, type_name).?;
                if (current_nested.type_hash != saved_nested.type_hash and nested_len < nested.len) {
                    nested[nested_len] = type_name;
                    nested_len += 1;
                }
            }
        }
    }
    var saved_index: u32 = 0;
    while (saved_index < saved.field_count) : (saved_index += 1) {
        if (saved_index < seen_field.len and seen_field[saved_index]) continue;
        const field = hist.fields[saved.field_start + saved_index];
        diff.add(name);
        diff.add(" removed ");
        diff.add(historyName(hist.strings, field.name_offset, field.name_len));
        diff.add("\n");
    }
    for (nested[0..nested_len]) |child| diffStruct(diff, layout, hist, child, seen, seen_len);
}

fn diffLayout(layout: *const Layout, hist: SchemaHistory, comptime T: type) DiffText {
    var diff: DiffText = .{};
    var seen: [max_schema_types][]const u8 = undefined;
    var seen_len: usize = 0;
    diffStruct(&diff, layout, hist, shortName(T), &seen, &seen_len);
    return diff;
}

/// Compile-time check: the newest saved row for `T` must match this build.
/// `bytes` must be aligned for column views (use [`alignedEmbed`]).
pub fn assertHistoryMatches(comptime T: type, comptime bytes: []const u8) void {
    const hist = readCatalog(SchemaHistory, bytes) catch @compileError("schema_history.bin does not match this BinaryMigrator history format");
    const name = shortName(T);
    const saved = newest(hist, name) orelse @compileError("schema_history.bin has no saved row for " ++ name ++ "; append the current layout with appendSchemaHistory");
    if (saved.type_hash == typeHash(T)) return;
    const layout = catalogLayout();
    const diff = diffLayout(&layout, hist, T);
    if (diff.len == 0) @compileError(name ++ " type hash changed but no field diff was produced");
    @compileError(diff.buf[0..diff.len]);
}

fn historyMatchesCurrent(hist: SchemaHistory) bool {
    const robot = newest(hist, shortName(compile.RobotCatalog)) orelse return false;
    const scene = newest(hist, shortName(compile.SceneCatalog)) orelse return false;
    return robot.type_hash == typeHash(compile.RobotCatalog) and scene.type_hash == typeHash(compile.SceneCatalog);
}

/// Append this build's catalog layouts when their hashes are not the newest rows.
/// An empty `existing` writes the first generation.
pub fn appendSchemaHistory(allocator: std.mem.Allocator, existing: []const u8) ![]align(@alignOf(u64)) u8 {
    const fresh = comptime catalogLayout();
    if (existing.len == 0) return writeAlloc(allocator, SchemaHistory, layoutColumns(&fresh));
    const staging = try allocator.alignedAlloc(u8, .of(u64), existing.len);
    defer allocator.free(staging);
    @memcpy(staging, existing);
    const hist = try readCatalog(SchemaHistory, staging);
    if (historyMatchesCurrent(hist)) {
        const copy = try allocator.alignedAlloc(u8, .of(u64), existing.len);
        @memcpy(copy, existing);
        return copy;
    }
    const strings = try allocator.alloc(u8, hist.strings.len + fresh.string_len);
    defer allocator.free(strings);
    @memcpy(strings[0..hist.strings.len], hist.strings);
    @memcpy(strings[hist.strings.len..], fresh.strings[0..fresh.string_len]);

    const types = try allocator.alloc(SchemaType, hist.types.len + fresh.type_len);
    defer allocator.free(types);
    @memcpy(types[0..hist.types.len], hist.types);
    for (fresh.types[0..fresh.type_len], 0..) |row, extra| {
        var copy = row;
        copy.name_offset += @intCast(hist.strings.len);
        copy.field_start += @intCast(hist.fields.len);
        types[hist.types.len + extra] = copy;
    }

    const fields = try allocator.alloc(SchemaField, hist.fields.len + fresh.field_len);
    defer allocator.free(fields);
    @memcpy(fields[0..hist.fields.len], hist.fields);
    for (fresh.fields[0..fresh.field_len], 0..) |row, extra| {
        var copy = row;
        copy.name_offset += @intCast(hist.strings.len);
        copy.type_name_offset += @intCast(hist.strings.len);
        fields[hist.fields.len + extra] = copy;
    }
    return writeAlloc(allocator, SchemaHistory, .{
        .strings = strings,
        .types = types,
        .fields = fields,
    });
}

test "type hash changes when a column type changes" {
    const A = struct { n: u32 };
    const B = struct { n: u64 };
    try std.testing.expect(typeHash(A) != typeHash(B));
}

test "slice fields hash like their element types" {
    const Schema = struct { n: u32 };
    const View = struct {
        backing: []const u8 = &.{},
        n: []const u32 = &.{},
    };
    try std.testing.expectEqual(typeHash(Schema), typeHash(View));
}

test "round trip aligned columns" {
    const Columns = struct {
        bytes: u8,
        nums: u32,
    };
    const View = struct {
        backing: []const u8 = &.{},
        bytes: []const u8 = &.{},
        nums: []const u32 = &.{},
    };
    try std.testing.expectEqual(typeHash(Columns), typeHash(View));
    const columns = .{
        .bytes = "hi",
        .nums = &[_]u32{ 1, 2, 3 },
    };
    const bytes = try writeAlloc(std.testing.allocator, View, columns);
    defer std.testing.allocator.free(bytes);

    var view: View = .{ .backing = bytes };
    var reader = Io.Reader.fixed(bytes);
    try readTables(&reader, View, &view);
    try std.testing.expectEqualStrings("hi", view.bytes);
    try std.testing.expectEqualSlices(u32, &.{ 1, 2, 3 }, view.nums);
}

test "schema history readCatalog round trip" {
    const layout = comptime catalogLayout();
    const bytes = try writeAlloc(std.testing.allocator, SchemaHistory, layoutColumns(&layout));
    defer std.testing.allocator.free(bytes);
    const hist = try readCatalog(SchemaHistory, bytes);
    const robot = newest(hist, "RobotCatalog") orelse return error.TestExpectedEqual;
    const scene = newest(hist, "SceneCatalog") orelse return error.TestExpectedEqual;
    try std.testing.expectEqual(typeHash(compile.RobotCatalog), robot.type_hash);
    try std.testing.expectEqual(typeHash(compile.SceneCatalog), scene.type_hash);
}

test "schema history diff names a field size change" {
    var saved = comptime catalogLayout();
    const root_index: usize = for (saved.types[0..saved.type_len], 0..) |row, index| {
        const row_name = saved.strings[row.name_offset..][0..row.name_len];
        if (std.mem.eql(u8, row_name, "RobotCatalog")) break index;
    } else return error.TestExpectedEqual;
    const field_start = saved.types[root_index].field_start;
    saved.types[root_index].type_hash ^= 1;
    saved.fields[field_start].size += 1;
    const bytes = try writeAlloc(std.testing.allocator, SchemaHistory, layoutColumns(&saved));
    defer std.testing.allocator.free(bytes);
    const hist = try readCatalog(SchemaHistory, bytes);
    const current = comptime catalogLayout();
    const diff = diffLayout(&current, hist, compile.RobotCatalog);
    try std.testing.expect(std.mem.indexOf(u8, diff.buf[0..diff.len], "size ") != null);
}