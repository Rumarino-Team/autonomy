//! Single-tick camera capture, color tracking, VLM poll, and RVP2 UDP preview for mobile robots.
const std = @import("std");
const Io = std.Io;
const MobileFrame = @import("../mobile/MobileFrame.zig");
const V4l2Camera = @import("../rover_vision/V4l2Camera.zig");
const ColorTrack = @import("../rover_vision/ColorTrack.zig");
const HistTrack = @import("../rover_vision/HistTrack.zig");
const VlmColor = @import("../rover_vision/VlmColor.zig");
const ImageTune = @import("../rover_vision/ImageTune.zig");
const Preview = @import("../rover_vision/Preview.zig");

pub const VisionFilters = ImageTune.VisionFilters;

pub const prompt_max = 160;
pub const max_frame_bytes = 1920 * 1080 * 3;
pub const Config = struct {
    device: [:0]const u8,
    width: u32 = 640,
    height: u32 = 480,
    preview_dest: [:0]const u8 = "",
};

pub const Stack = struct {
    allocator: std.mem.Allocator,
    io: Io,
    config: Config,
    bgr: []u8,
    camera: ?V4l2Camera.Camera = null,
    session: u64 = 0,
    track_lock: ?HistTrack.Lock = null,
    request_vlm: bool = false,
    prompt: [prompt_max]u8 = @splat(0),
    prompt_len: usize = 0,
    last_lock: f64 = 0,
    vlm: VlmColor.Client,
    preview: ?Preview.Sender = null,
    last_preview_s: f64 = 0,
    capture_failures: u32 = 0,
    filters: VisionFilters = .{},
    filter_relock: bool = false,
    hist_miss_frames: u8 = 0,

    pub fn visionFilters(self: *const Stack) VisionFilters {
        return self.filters;
    }

    pub fn setVisionFilters(self: *Stack, filters: VisionFilters) void {
        const next = filters.clamp();
        if (VisionFilters.eql(self.filters, next)) return;
        self.filters = next;
        self.filter_relock = true;
    }

    pub fn open(allocator: std.mem.Allocator, io: Io, config: Config) !Stack {
        if (config.device.len == 0) return error.MissingCameraDevice;
        var self: Stack = .{
            .allocator = allocator,
            .io = io,
            .config = config,
            .bgr = try allocator.alloc(u8, max_frame_bytes),
            .vlm = try VlmColor.Client.init(allocator, io),
        };
        errdefer self.close();
        var session_bytes: [8]u8 = undefined;
        Io.random(io, &session_bytes);
        self.session = std.mem.readInt(u64, &session_bytes, .little) | 1;
        self.tryOpenCamera() catch {};
        if (config.preview_dest.len != 0) {
            self.preview = try Preview.Sender.open(io, config.preview_dest);
        }
        return self;
    }

    pub fn close(self: *Stack) void {
        if (self.preview) |*sender| sender.close(self.io);
        self.preview = null;
        if (self.camera) |*cam| cam.deinit();
        self.camera = null;
        self.vlm.deinit();
        self.allocator.free(self.bgr);
        self.* = undefined;
    }

    pub fn requestVlm(self: *Stack, prompt: []const u8) void {
        const n = @min(prompt.len, self.prompt.len);
        @memcpy(self.prompt[0..n], prompt[0..n]);
        self.prompt_len = n;
        self.request_vlm = true;
    }

    pub fn sample(self: *Stack, frame_in: ?*const MobileFrame, out: *MobileFrame) !void {
        if (frame_in) |partial| mergeAuxiliary(partial, out);
        const capture = self.captureFrame() catch {
            out.timestamp = @intCast(Io.Clock.awake.now(self.io).toNanoseconds());
            return;
        };
        const fw = capture.width;
        const fh = capture.height;
        const frame_bytes = @as(usize, fw) * @as(usize, fh) * 3;
        ImageTune.apply(self.bgr[0..frame_bytes], self.bgr[0..frame_bytes], @intCast(fw), @intCast(fh), self.filters);
        const image: ColorTrack.Image = .{
            .width = @intCast(fw),
            .height = @intCast(fh),
            .bgr = self.bgr[0..frame_bytes],
        };
        if (self.filter_relock) {
            if (self.track_lock) |*lock| {
                const relocked = blk: {
                    HistTrack.relockFromInit(image, lock) catch |err| {
                        std.log.warn("rover vision: histogram re-lock failed: {s}", .{@errorName(err)});
                        break :blk false;
                    };
                    break :blk true;
                };
                if (relocked) std.log.info("rover vision: filters changed, histogram re-locked", .{});
            }
            self.filter_relock = false;
        }
        var detections: MobileFrame.DetectionFrame = .{
            .session = self.session,
            .seq = capture.seq,
            .sampled_at_ns = capture.sampled_at_ns,
            .color_track_mode = true,
            .vlm = vlmReply(&self.vlm),
        };
        if (self.track_lock) |*lock| {
            detections.vlm_box = lock.init_box;
            if (HistTrack.track(image, lock)) |hit| {
                self.hist_miss_frames = 0;
                detections.items[0] = .{
                    .class_id = 255,
                    .confidence = hit.confidence,
                    .box = hit.box,
                };
            } else {
                self.hist_miss_frames +|= 1;
                if (self.hist_miss_frames >= 12) {
                    self.hist_miss_frames = 0;
                    HistTrack.relockFromInit(image, lock) catch |err| {
                        std.log.warn("rover vision: histogram recovery re-lock failed: {s}", .{@errorName(err)});
                    };
                }
            }
        }
        out.detections = detections;
        out.timestamp = @intCast(Io.Clock.awake.now(self.io).toNanoseconds());

        if (self.request_vlm and !self.vlm.inFlight() and monoNow(self.io) - self.last_lock >= VlmColor.reacquire_cooldown_s) {
            self.request_vlm = false;
            var asking: MobileFrame.VlmReply = .{};
            const next = detections.vlm.seq +% 1;
            asking.set(if (next == 0) 1 else next, "Working", "Asking the model...");
            if (out.detections) |*d| d.vlm = asking;
            const user_len = @min(self.prompt_len, prompt_max);
            self.vlm.beginProposal(image, self.prompt[0..user_len]) catch |err| {
                std.log.warn("rover vision: VLM begin failed: {s}", .{@errorName(err)});
            };
        }
        if (self.vlm.inFlight()) {
            switch (self.vlm.poll(image)) {
                .idle, .pending => {},
                .done => |sel| {
                    self.track_lock = sel.lock;
                    self.last_lock = monoNow(self.io);
                    var note: MobileFrame.VlmReply = .{};
                    note.set(self.vlm.note_seq, self.vlm.note_label[0..self.vlm.note_label_len], self.vlm.note_text[0..self.vlm.note_text_len]);
                    if (out.detections) |*d| d.vlm = note;
                },
                .failed => {
                    var note: MobileFrame.VlmReply = .{};
                    note.set(self.vlm.note_seq, self.vlm.note_label[0..self.vlm.note_label_len], self.vlm.note_text[0..self.vlm.note_text_len]);
                    if (out.detections) |*d| d.vlm = note;
                },
            }
        }

        if (self.preview) |*sender| {
            const now = monoNow(self.io);
            if (now - self.last_preview_s >= Preview.min_interval_s) {
                var packet: [Preview.max_datagram]u8 = undefined;
                if (Preview.encodeJpegFrame(self.session, capture.seq, image.bgr, image.width, image.height, &packet)) |len| {
                    sender.send(self.io, packet[0..len]);
                } else |_| {}
                self.last_preview_s = now;
            }
        }
    }

    fn mergeAuxiliary(partial: *const MobileFrame, out: *MobileFrame) void {
        if (partial.pose) |pose| out.pose = pose;
        if (partial.clearance) |clearance| out.clearance = clearance;
        if (partial.lidar) |lidar| out.lidar = lidar;
        if (partial.vision_clearance) |vc| out.vision_clearance = vc;
        if (partial.timestamp != 0) out.timestamp = partial.timestamp;
    }

    fn tryOpenCamera(self: *Stack) !void {
        if (self.camera) |*cam| cam.deinit();
        self.camera = null;
        self.camera = try V4l2Camera.Camera.open(self.config.device, self.config.width, self.config.height);
        self.capture_failures = 0;
    }

    const Capture = struct {
        width: u32,
        height: u32,
        seq: u64,
        sampled_at_ns: u64,
    };

    fn captureFrame(self: *Stack) !Capture {
        if (self.camera == null) {
            self.tryOpenCamera() catch return error.CameraUnavailable;
        }
        while (true) {
            const cam = &self.camera.?;
            const frame = cam.captureBgr(self.bgr) catch {
                self.capture_failures += 1;
                if (self.capture_failures == 1 or self.capture_failures % 30 == 0) {
                    std.log.warn("rover vision: camera frame decode failed ({d})", .{self.capture_failures});
                }
                if (self.capture_failures >= 90) {
                    cam.deinit();
                    self.camera = null;
                    self.tryOpenCamera() catch return error.CameraUnavailable;
                }
                return error.CameraUnavailable;
            };
            self.capture_failures = 0;
            return .{
                .width = cam.width,
                .height = cam.height,
                .seq = frame.seq,
                .sampled_at_ns = frame.sampled_at_ns,
            };
        }
    }

    fn vlmReply(vlm: *const VlmColor.Client) MobileFrame.VlmReply {
        var reply: MobileFrame.VlmReply = .{};
        reply.set(vlm.note_seq, vlm.note_label[0..vlm.note_label_len], vlm.note_text[0..vlm.note_text_len]);
        return reply;
    }

    fn monoNow(io: Io) f64 {
        return @as(f64, @floatFromInt(Io.Clock.awake.now(io).toNanoseconds())) * 1e-9;
    }
};