const std = @import("std");
const Io = std.Io;

fn typeHash(comptime T: type) u32 {
    var hash: u32 = 2166136261;

    const info = @typeInfo(T);

    switch (info) {
        .@"struct" => |s| {
            inline for (s.field_names, s.field_types) |name, FieldType| {
                for (name) |byte| {
                    hash = (hash ^ byte) *% 16777619;
                }

                hash = (hash ^ typeHash(FieldType)) *% 16777619;
            }
        },
        else => {
            for (@typeName(T)) |byte| {
                hash = (hash ^ byte) *% 16777619;
            }
        },
    }

    return hash;
}

const Thing = union(enum) {
    v1: extern struct {
        id: u32,
    },

    v2: extern struct {
        id: u64,
    },

    v3: extern struct {
        id: u64,
        flag: bool,
    },

    v4: extern struct {
        id: u64,
        flag: bool,
        flag_2: bool,
    },

    v5: extern struct {
        id: u64,
        flag: bool,
        flag_2: bool,
        flag_3: bool,
    },

    v6: extern struct {
        id: u64,
        flag: bool,
        flag_2: bool,
        flag_3: bool,
        flag_4: bool,
    },

    const Version = std.meta.Tag(Thing);

    fn thingTypeHash(version: Version) u32 {
        return switch (version) {
            inline else => |v| typeHash(@FieldType(Thing, @tagName(v))),
        };
    }

    pub fn deserialize(r: *Io.Reader) !Thing {
        // header
        // TODO: no crash for enum
        const version: Version = @fromBackingInt(@intCast(try r.takeByte()));
        const actual_type_hash = try r.takeInt(u32, .little);
        const expected_type_hash = Thing.thingTypeHash(version);
        if (expected_type_hash != actual_type_hash) {
            return error.TypeHashMissmatch;
        }

        // body
        return switch (version) {
            inline else => |v| @unionInit(
                Thing,
                @tagName(v),
                try r.takeStruct(@FieldType(Thing, @tagName(v)), .little),
            ),
        };
    }

    pub fn serialize(thing: Thing, w: *Io.Writer) !void {
        // header
        const version: Version = std.meta.activeTag(thing);
        try w.writeByte(@backingInt(version));
        const type_hash = Thing.thingTypeHash(version);
        try w.writeInt(u32, type_hash, .little);

        // body
        switch (thing) {
            inline else => |val| try w.writeStruct(val, .little),
        }
    }

    fn migrate(comptime To: type, from: anytype, defaults: anytype) To {
        var result: To = undefined;

        inline for (@typeInfo(To).@"struct".field_names) |name| {
            if (@hasField(@TypeOf(defaults), name)) {
                @field(result, name) = @field(defaults, name);
            } else if (@hasField(@TypeOf(from), name)) {
                @field(result, name) = @field(from, name);
            }
        }

        return result;
    }

    pub fn latest(thing: Thing) @FieldType(Thing, "v6") {
        migration: switch (thing) {
            .v1 => |val| continue :migration .{ .v2 = migrate(
                @FieldType(Thing, "v2"),
                val,
                .{ .id = @as(u64, @intCast(val.id)) },
            ) },

            .v2 => |val| continue :migration .{ .v3 = migrate(
                @FieldType(Thing, "v3"),
                val,
                .{ .flag = false },
            ) },

            .v3 => |val| continue :migration .{ .v4 = migrate(
                @FieldType(Thing, "v4"),
                val,
                .{ .flag_2 = true },
            ) },

            .v4 => |val| continue :migration .{ .v5 = migrate(
                @FieldType(Thing, "v5"),
                val,
                .{ .flag_3 = false },
            ) },

            .v5 => |val| continue :migration .{ .v6 = migrate(
                @FieldType(Thing, "v6"),
                val,
                .{ .flag_4 = val.flag_2 and val.flag_3 },
            ) },

            .v6 => |val| return val,
        }
    }
};

pub fn main(init: std.process.Init) !void {
    const cwd = Io.Dir.cwd();

    const file = try cwd.createFile(init.io, "./data.bin", .{});
    defer file.close(init.io);

    var fw_buf: [64]u8 = undefined;
    {
        const fw = file.writer(init.io, &fw_buf);
        var w = fw.interface;

        try Thing.serialize(.{ .v1 = .{ .id = 42 }}, &w);
        try w.flush();
    }

    var fr_buf: [64]u8 = undefined;
    {
        const fr = file.reader(init.io, &fr_buf);
        var r = fr.interface;

        const v6 = (try Thing.deserialize(&r)).latest();
        std.debug.print("{}", .{v6});

        const fw = file.writer(init.io, &fw_buf);
        var w = fw.interface;

        try Thing.serialize(.{ .v6 = v6 }, &w);
        try w.flush();
    }

    {
        const fr = file.reader(init.io, &fr_buf);
        var r = fr.interface;

        const v6 = (try Thing.deserialize(&r)).latest();
        std.debug.print("{}", .{v6});
    }
}