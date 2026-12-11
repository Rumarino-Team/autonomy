//! Temporal smoothing for detected objects across frames.
const std = @import("std");
const Auv = @import("../Auv.zig");

const default_match_distance_m: f32 = 2.0;
const default_history_size: usize = 5;

const ClassSpec = struct {
    cls: u8,
    expected_count: u8,
};

const class_specs = [_]ClassSpec{
    .{ .cls = @intCast(Auv.c.AUV_COCO_PERSON), .expected_count = 1 },
    .{ .cls = @intCast(Auv.c.AUV_COCO_BOTTLE), .expected_count = 1 },
};

pub const Detection = struct {
    cls: u8,
    conf: f32,
    pos: [3]f32,
    size: [3]f32,
    box2d_top_left: [2]u32 = .{ 0, 0 },
    box2d_bottom_right: [2]u32 = .{ 0, 0 },
    has_box2d: bool = false,
    distance: f32 = 0,
};

const MapObject = struct {
    track_id: u32,
    cls: u8,
    conf: f32,
    pos: [3]f32,
    size: [3]f32,
    box2d_top_left: [2]u32,
    box2d_bottom_right: [2]u32,
    has_box2d: bool,
    update_count: u32,
};

pub const State = struct {
    match_distance_m: f32 = default_match_distance_m,
    history_size: usize = default_history_size,
    objects: std.ArrayList(MapObject) = .empty,
    history: std.AutoHashMap(u32, std.ArrayList(Detection)),
    next_track_id: u32 = 1,
    allocator: std.mem.Allocator,

    pub fn init(allocator: std.mem.Allocator) State {
        return .{
            .objects = .empty,
            .history = std.AutoHashMap(u32, std.ArrayList(Detection)).init(allocator),
            .allocator = allocator,
        };
    }

    pub fn deinit(self: *State) void {
        var it = self.history.iterator();
        while (it.next()) |entry| {
            entry.value_ptr.deinit(self.allocator);
        }
        self.history.deinit();
        self.objects.deinit(self.allocator);
    }

    pub fn reset(self: *State) void {
        self.objects.clearRetainingCapacity();
        var it = self.history.iterator();
        while (it.next()) |entry| {
            entry.value_ptr.clearRetainingCapacity();
        }
        self.next_track_id = 1;
    }

    pub fn ingest(self: *State, detections: []const Detection) !void {
        var frame = try self.allocator.alloc(Detection, detections.len);
        defer self.allocator.free(frame);
        var frame_len: usize = 0;
        for (detections) |det| {
            if (findClassSpec(det.cls) == null) continue;
            frame[frame_len] = det;
            frame_len += 1;
            try self.seedFirstOfClass(det);
        }
        const active = frame[0..frame_len];

        var matched = try self.allocator.alloc(bool, active.len);
        defer self.allocator.free(matched);
        @memset(matched, false);

        for (self.objects.items) |*obj| {
            var best_distance: f32 = std.math.inf(f32);
            var best_index: ?usize = null;
            for (active, 0..) |det, i| {
                if (matched[i] or obj.cls != det.cls) continue;
                const d = pointDistance(obj.pos, det.pos);
                if (d < best_distance) {
                    best_distance = d;
                    best_index = i;
                }
            }
            if (best_index) |bi| {
                if (best_distance >= self.match_distance_m) continue;
                try self.pushHistory(obj.track_id, active[bi]);
                const smoothed = try self.medianByDistance(obj.track_id);
                applySmoothed(obj, smoothed);
                obj.update_count += 1;
                matched[bi] = true;
            }
        }

        for (active, 0..) |det, i| {
            if (matched[i]) continue;
            try self.addMapObject(det);
        }

        try self.evictByExpectedCounts();
    }

    pub fn fillFrame(self: *const State, frame: *Auv.Frame) void {
        frame.objects_len = 0;
        frame.objects2d_len = 0;
        const limit = @min(self.objects.items.len, Auv.Frame.max_objects);
        for (self.objects.items[0..limit]) |mapped| {
            const i = frame.objects_len;
            frame.objects[i] = .{
                .id = mapped.track_id,
                .cls = mapped.cls,
                .bbox = .{
                    .pose = .{
                        .pos = .{ mapped.pos[0], mapped.pos[1], mapped.pos[2] },
                        .quat = .{ 0, 0, 0, 1 },
                    },
                    .size = .{ mapped.size[0], mapped.size[1], mapped.size[2] },
                },
            };
            frame.objects_len += 1;
            if (mapped.has_box2d and frame.objects2d_len < Auv.Frame.max_objects) {
                const j = frame.objects2d_len;
                frame.objects2d[j] = .{
                    .top_left = .{ .x = mapped.box2d_top_left[0], .y = mapped.box2d_top_left[1] },
                    .bottom_right = .{ .x = mapped.box2d_bottom_right[0], .y = mapped.box2d_bottom_right[1] },
                    .id = mapped.track_id,
                    .cls = mapped.cls,
                };
                frame.objects2d_len += 1;
            }
        }
    }

    fn findClassSpec(cls: u8) ?ClassSpec {
        for (class_specs) |spec| {
            if (spec.cls == cls) return spec;
        }
        return null;
    }

    fn pointDistance(a: [3]f32, b: [3]f32) f32 {
        const dx = a[0] - b[0];
        const dy = a[1] - b[1];
        const dz = a[2] - b[2];
        return @sqrt(dx * dx + dy * dy + dz * dz);
    }

    fn pushHistory(self: *State, track_id: u32, detection: Detection) !void {
        const gop = try self.history.getOrPut(track_id);
        if (!gop.found_existing) gop.value_ptr.* = .empty;
        try gop.value_ptr.append(self.allocator, detection);
        while (gop.value_ptr.items.len > self.history_size) {
            _ = gop.value_ptr.orderedRemove(0);
        }
    }

    fn medianByDistance(self: *State, track_id: u32) !Detection {
        const list = self.history.get(track_id) orelse return error.NoHistory;
        const sorted = try self.allocator.alloc(Detection, list.items.len);
        defer self.allocator.free(sorted);
        @memcpy(sorted, list.items);
        std.mem.sort(Detection, sorted, {}, struct {
            fn less(_: void, a: Detection, b: Detection) bool {
                return a.distance < b.distance;
            }
        }.less);
        return sorted[sorted.len / 2];
    }

    fn applySmoothed(obj: *MapObject, smoothed: Detection) void {
        obj.conf = smoothed.conf;
        obj.pos = smoothed.pos;
        obj.size = smoothed.size;
        if (smoothed.has_box2d) {
            obj.has_box2d = true;
            obj.box2d_top_left = smoothed.box2d_top_left;
            obj.box2d_bottom_right = smoothed.box2d_bottom_right;
        }
    }

    fn seedFirstOfClass(self: *State, detection: Detection) !void {
        const spec = findClassSpec(detection.cls) orelse return;
        var class_count: usize = 0;
        for (self.objects.items) |obj| {
            if (obj.cls == detection.cls) class_count += 1;
        }
        if (class_count > 0) return;
        _ = spec;
        try self.addMapObject(detection);
    }

    fn addMapObject(self: *State, detection: Detection) !void {
        try self.objects.append(self.allocator, .{
            .track_id = self.next_track_id,
            .cls = detection.cls,
            .conf = detection.conf,
            .pos = detection.pos,
            .size = detection.size,
            .box2d_top_left = detection.box2d_top_left,
            .box2d_bottom_right = detection.box2d_bottom_right,
            .has_box2d = detection.has_box2d,
            .update_count = 1,
        });
        self.next_track_id += 1;
        try self.pushHistory(self.next_track_id - 1, detection);
    }

    fn evictByExpectedCounts(self: *State) !void {
        for (class_specs) |spec| {
            var count: usize = 0;
            for (self.objects.items) |obj| {
                if (obj.cls == spec.cls) count += 1;
            }
            while (count > spec.expected_count) {
                var oldest: ?usize = null;
                var oldest_updates: u32 = std.math.maxInt(u32);
                for (self.objects.items, 0..) |obj, i| {
                    if (obj.cls != spec.cls) continue;
                    if (obj.update_count < oldest_updates) {
                        oldest_updates = obj.update_count;
                        oldest = i;
                    }
                }
                if (oldest) |idx| {
                    const removed = self.objects.items[idx];
                    _ = self.history.remove(removed.track_id);
                    _ = self.objects.swapRemove(idx);
                    count -= 1;
                } else break;
            }
        }
    }
};