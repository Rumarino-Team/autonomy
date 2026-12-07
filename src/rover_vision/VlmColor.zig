//! OpenAI Responses API: one bounding square, then histogram lock on that snapshot.
const std = @import("std");
const Io = std.Io;
const ColorTrack = @import("ColorTrack.zig");
const HistTrack = @import("HistTrack.zig");
const ImageEncode = @import("ImageEncode.zig");

pub const reacquire_cooldown_s: f64 = 8.0;
pub const max_image_bytes = 1_000_000;
pub const max_response_bytes = 256 * 1024;

const model = "gpt-6.1-terra";
const input_price: f64 = 1.0e-6;
const output_price: f64 = 5.0e-6;
const reserve_usd: f64 = 0.03;

const prompt =
    \\This RGB image is from a small rover camera at floor level. Draw one tight square around the single object the user describes (on the floor or in the scene). Use normalized image coordinates from 0 to 1: cx and cy are the square center, and side is both width and height of the square. The square must fully fit inside the image. Also give a short name for the object and one sentence describing the scene.
;

pub const Selection = struct {
    label_buf: [48]u8,
    label_len: u8,
    lock: HistTrack.Lock,
    score: f32,

    pub fn label(self: *const Selection) []const u8 {
        return self.label_buf[0..self.label_len];
    }
};

pub const Poll = union(enum) {
    idle,
    pending,
    done: Selection,
    failed,
};

pub const Client = struct {
    key: []const u8,
    budget: f64,
    spent: f64 = 0,
    status: []const u8 = "ready",
    flight: bool = false,
    note_seq: u32 = 0,
    note_label: [48]u8 = @splat(0),
    note_label_len: u8 = 0,
    note_text: [180]u8 = @splat(0),
    note_text_len: u8 = 0,
    mutex: Io.Mutex = Io.Mutex.init,
    http: std.http.Client,
    allocator: std.mem.Allocator,
    io: Io,
    phase: enum { idle, awaiting_network } = .idle,
    pending_image: struct {
        width: usize,
        height: usize,
        pixels: []u8,
    } = undefined,
    pending_body: ?[]u8 = null,

    pub fn init(allocator: std.mem.Allocator, io: Io) !Client {
        const key = std.c.getenv("OPENAI_API_KEY") orelse return error.MissingApiKey;
        return .{
            .key = std.mem.span(key),
            .budget = 0.25,
            .http = .{ .allocator = allocator, .io = io },
            .allocator = allocator,
            .io = io,
        };
    }

    pub fn deinit(self: *Client) void {
        self.clearPending();
        self.http.deinit();
    }

    pub fn inFlight(self: *const Client) bool {
        return self.phase != .idle;
    }

    pub fn pollState(self: *const Client) Poll {
        return if (self.phase == .awaiting_network) .pending else .idle;
    }

    pub fn beginProposal(self: *Client, image: ColorTrack.Image, user_prompt: []const u8) !void {
        if (self.phase != .idle) return error.InFlight;
        self.clearPending();
        self.setNote("Working", "Asking the model...");

        const pixels = try self.allocator.alloc(u8, image.bgr.len);
        errdefer self.allocator.free(pixels);
        @memcpy(pixels, image.bgr);
        const jpeg = try ImageEncode.encodeJpeg(pixels, image.width, image.height, 80);
        errdefer self.allocator.free(jpeg);
        if (jpeg.len == 0 or jpeg.len > max_image_bytes) {
            self.allocator.free(pixels);
            return error.InvalidImage;
        }

        self.mutex.lockUncancelable(self.io);
        if (self.spent + reserve_usd > self.budget + 1e-9) {
            self.status = "budget_exhausted";
            self.mutex.unlock(self.io);
            self.allocator.free(pixels);
            self.allocator.free(jpeg);
            return error.BudgetExhausted;
        }
        self.spent += reserve_usd;
        self.mutex.unlock(self.io);

        const body = try buildRequestBody(self.allocator, user_prompt, jpeg);
        self.allocator.free(jpeg);

        self.pending_image = .{
            .width = image.width,
            .height = image.height,
            .pixels = pixels,
        };
        self.pending_body = body;
        self.phase = .awaiting_network;
    }

    pub fn poll(self: *Client, current_image: ColorTrack.Image) Poll {
        if (self.phase != .awaiting_network) return self.pollState();
        const stable: ColorTrack.Image = .{
            .width = self.pending_image.width,
            .height = self.pending_image.height,
            .bgr = self.pending_image.pixels,
        };
        _ = current_image;
        const body = self.pending_body orelse {
            self.clearPending();
            return .failed;
        };

        var auth_storage: [512]u8 = undefined;
        const auth = std.fmt.bufPrint(&auth_storage, "Bearer {s}", .{self.key}) catch {
            self.clearPending();
            return .failed;
        };
        const headers = [_]std.http.Header{
            .{ .name = "authorization", .value = auth },
            .{ .name = "content-type", .value = "application/json" },
        };

        var response_storage: [max_response_bytes]u8 = undefined;
        var response_writer = std.Io.Writer.fixed(&response_storage);
        var attempt: u8 = 0;
        const fetched = while (true) {
            response_writer.end = 0;
            break self.http.fetch(.{
                .location = .{ .url = "https://api.openai.com/v1/responses" },
                .method = .POST,
                .payload = body,
                .extra_headers = &headers,
                .keep_alive = false,
                .response_writer = &response_writer,
            }) catch |err| {
                if (attempt == 0 and err == error.HttpConnectionClosing) {
                    attempt += 1;
                    self.http.deinit();
                    self.http = .{ .allocator = self.allocator, .io = self.io };
                    continue;
                }
                self.status = "request_failed";
                self.setNote("Request failed", "The model could not be reached.");
                std.log.warn("rover vision: OpenAI request failed: {s}", .{@errorName(err)});
                self.clearPending();
                return .failed;
            };
        };
        const response = response_storage[0..response_writer.end];
        std.log.info("rover vision: VLM response status={d} bytes={d}", .{ @intFromEnum(fetched.status), response.len });
        if (fetched.status != .ok) {
            var err_buf: [180]u8 = undefined;
            self.fail("Request failed", copyApiError(response, &err_buf) orelse "The model rejected the request.");
            self.clearPending();
            return .failed;
        }
        const selection = self.parseSelection(stable, response) catch null;
        self.clearPending();
        return if (selection) |sel| Poll{ .done = sel } else .failed;
    }

    pub fn proposeAndSelect(self: *Client, image: ColorTrack.Image, user_prompt: []const u8) !?Selection {
        if (self.flight) return null;
        self.flight = true;
        defer self.flight = false;
        try self.beginProposal(image, user_prompt);
        return switch (self.poll(image)) {
            .done => |sel| sel,
            else => null,
        };
    }

    fn clearPending(self: *Client) void {
        if (self.pending_body) |b| self.allocator.free(b);
        self.pending_body = null;
        if (self.pending_image.pixels.len != 0) self.allocator.free(self.pending_image.pixels);
        self.pending_image = .{ .width = 0, .height = 0, .pixels = &.{} };
        self.phase = .idle;
    }

    fn parseSelection(self: *Client, image: ColorTrack.Image, response: []const u8) !?Selection {
        var parsed = std.json.parseFromSlice(std.json.Value, self.allocator, response, .{}) catch {
            self.fail("Request failed", "The model reply could not be read.");
            return null;
        };
        defer parsed.deinit();

        if (parsed.value.object.get("usage")) |usage| {
            if (usage == .object) {
                if (usage.object.get("input_tokens")) |in_t| {
                    if (usage.object.get("output_tokens")) |out_t| {
                        if (in_t == .integer and out_t == .integer) {
                            const actual = @as(f64, @floatFromInt(in_t.integer)) * input_price +
                                @as(f64, @floatFromInt(out_t.integer)) * output_price;
                            self.mutex.lockUncancelable(self.io);
                            self.spent += actual - reserve_usd;
                            if (actual > reserve_usd) self.spent = @max(self.budget, self.spent);
                            self.mutex.unlock(self.io);
                        }
                    }
                }
            }
        }

        if (parsed.value == .object) {
            if (parsed.value.object.get("error")) |err| {
                if (err == .object) {
                    if (err.object.get("message")) |msg| {
                        if (msg == .string and msg.string.len != 0) {
                            self.fail("Request failed", msg.string);
                            return null;
                        }
                    }
                }
            }
        }
        const output = parsed.value.object.get("output") orelse {
            self.fail("Request failed", "The model reply could not be read.");
            return null;
        };
        if (output != .array) {
            self.fail("Request failed", "The model reply could not be read.");
            return null;
        }
        var answer_text: ?[]const u8 = null;
        for (output.array.items) |message| {
            if (message != .object) continue;
            const content = message.object.get("content") orelse continue;
            if (content != .array) continue;
            for (content.array.items) |item| {
                if (item != .object) continue;
                const ty = item.object.get("type") orelse continue;
                if (ty != .string or !std.mem.eql(u8, ty.string, "output_text")) continue;
                if (item.object.get("text")) |txt| {
                    if (txt == .string) answer_text = txt.string;
                }
            }
        }
        const text = answer_text orelse {
            self.fail("Request failed", "The model reply could not be read.");
            return null;
        };
        var answer = std.json.parseFromSlice(std.json.Value, self.allocator, text, .{}) catch {
            self.fail("Request failed", "The model reply could not be read.");
            return null;
        };
        defer answer.deinit();
        const obj = answer.value.object;
        const cx = try readUnitFloat(obj, "cx");
        const cy = try readUnitFloat(obj, "cy");
        const side = try readUnitFloat(obj, "side");
        const name = if (obj.get("name")) |n| if (n == .string) n.string else "target" else "target";
        const scene = if (obj.get("scene_description")) |d|
            if (d == .string) d.string else ""
        else
            "";

        var lock = HistTrack.lock(image, cx, cy, side) catch {
            self.fail("No match", if (scene.len != 0) scene else "Could not lock a color histogram in that square.");
            return null;
        };
        const verify = HistTrack.track(image, &lock);
        const score = if (verify) |v| v.confidence else 0.15;

        var label_buf: [48]u8 = undefined;
        const label_len: u8 = @intCast(@min(name.len, label_buf.len));
        @memcpy(label_buf[0..label_len], name[0..label_len]);
        self.setNote(label_buf[0..label_len], scene);
        self.status = "selected";
        std.log.info("rover vision: VLM square {s} cx={d:.3} cy={d:.3} side={d:.3} score={d:.3}", .{
            label_buf[0..label_len],
            cx,
            cy,
            side,
            score,
        });
        return .{
            .label_buf = label_buf,
            .label_len = label_len,
            .lock = lock,
            .score = score,
        };
    }

    fn setNote(self: *Client, label: []const u8, text: []const u8) void {
        const ln = @min(label.len, self.note_label.len);
        @memcpy(self.note_label[0..ln], label[0..ln]);
        self.note_label_len = @intCast(ln);
        const tn = @min(text.len, self.note_text.len);
        for (text[0..tn], 0..) |byte, i| self.note_text[i] = if (byte < 0x20) ' ' else byte;
        self.note_text_len = @intCast(tn);
        self.note_seq +%= 1;
        if (self.note_seq == 0) self.note_seq = 1;
    }

    fn fail(self: *Client, status: []const u8, sample: []const u8) void {
        self.setNote(status, sample);
        self.status = status;
        var shown: [160]u8 = undefined;
        const n = @min(sample.len, shown.len);
        for (sample[0..n], 0..) |byte, i| shown[i] = if (byte < 0x20 or byte > 0x7e) ' ' else byte;
        std.log.warn("rover vision: VLM {s}: {s}", .{ status, shown[0..n] });
    }

    fn readUnitFloat(obj: std.json.ObjectMap, key: []const u8) !f32 {
        const v = obj.get(key) orelse return error.MissingField;
        const f: f32 = switch (v) {
            .float => @floatCast(v.float),
            .integer => @floatFromInt(v.integer),
            else => return error.InvalidField,
        };
        if (!std.math.isFinite(f) or f < 0 or f > 1) return error.InvalidField;
        return f;
    }
};

fn buildRequestBody(allocator: std.mem.Allocator, user_prompt: []const u8, jpeg: []const u8) ![]u8 {
    const b64_len = std.base64.standard.Encoder.calcSize(jpeg.len);
    const b64 = try allocator.alloc(u8, b64_len);
    errdefer allocator.free(b64);
    _ = std.base64.standard.Encoder.encode(b64, jpeg);

    var instruction: std.ArrayList(u8) = .empty;
    defer instruction.deinit(allocator);
    try instruction.appendSlice(allocator, prompt);
    try instruction.appendSlice(allocator, " User request: ");
    try appendJsonEscaped(&instruction, allocator, user_prompt);

    var body: std.ArrayList(u8) = .empty;
    errdefer body.deinit(allocator);
    try body.appendSlice(allocator, "{\"model\":\"");
    try body.appendSlice(allocator, model);
    try body.appendSlice(allocator, "\",\"max_output_tokens\":512,\"input\":[{\"role\":\"user\",\"content\":[{\"type\":\"input_text\",\"text\":\"");
    try body.appendSlice(allocator, instruction.items);
    try body.appendSlice(allocator, "\"},{\"type\":\"input_image\",\"image_url\":\"data:image/jpeg;base64,");
    try body.appendSlice(allocator, b64);
    try body.appendSlice(allocator,
        "\",\"detail\":\"high\"}]}],\"text\":{\"format\":{\"type\":\"json_schema\",\"name\":\"object_square\",\"strict\":true,\"schema\":{\"type\":\"object\",\"properties\":{\"name\":{\"type\":\"string\"},\"scene_description\":{\"type\":\"string\"},\"cx\":{\"type\":\"number\"},\"cy\":{\"type\":\"number\"},\"side\":{\"type\":\"number\"}},\"required\":[\"name\",\"scene_description\",\"cx\",\"cy\",\"side\"],\"additionalProperties\":false}}}}",
    );
    allocator.free(b64);
    return try body.toOwnedSlice(allocator);
}

fn copyApiError(response: []const u8, dest: []u8) ?[]const u8 {
    var parsed = std.json.parseFromSlice(std.json.Value, std.heap.page_allocator, response, .{}) catch return null;
    defer parsed.deinit();
    if (parsed.value != .object) return null;
    const err = parsed.value.object.get("error") orelse return null;
    if (err != .object) return null;
    const msg = err.object.get("message") orelse return null;
    if (msg != .string or msg.string.len == 0) return null;
    const n = @min(msg.string.len, dest.len);
    @memcpy(dest[0..n], msg.string[0..n]);
    return dest[0..n];
}

fn appendJsonEscaped(list: *std.ArrayList(u8), allocator: std.mem.Allocator, text: []const u8) !void {
    for (text) |byte| switch (byte) {
        '\\' => try list.appendSlice(allocator, "\\\\"),
        '"' => try list.appendSlice(allocator, "\\\""),
        else => if (byte < 0x20) try list.append(allocator, ' ') else try list.append(allocator, byte),
    };
}