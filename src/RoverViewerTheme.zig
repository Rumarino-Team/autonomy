//! Shared layout + palette for rover-viewer (matches `visualizer/ui.zig` runtime look).
const rl = @import("raylib");

pub const window_w: i32 = 1320;
pub const window_h: i32 = 960;

pub const Theme = struct {
    pub const bg = c(3, 5, 4, 255);
    pub const glass = c(17, 23, 21, 245);
    pub const surface = c(11, 17, 15, 255);
    pub const border = c(63, 101, 107, 180);
    pub const text = c(235, 245, 242, 255);
    pub const muted = c(157, 180, 183, 255);
    pub const teal = c(0, 226, 200, 255);
    pub const amber = c(244, 187, 113, 255);
    pub const red = c(242, 123, 120, 255);
    pub const accent = teal;
    pub const video_void = c(8, 13, 11, 255);

    fn c(r: u8, g: u8, b: u8, a: u8) rl.Color {
        return .{ .r = r, .g = g, .b = b, .a = a };
    }

    pub fn panel(r: rl.Rectangle) void {
        rl.drawRectangleRounded(r, 0.035, 8, glass);
        rl.drawRectangleRoundedLinesEx(r, 0.035, 8, 1, border);
    }

    pub fn surfaceBox(r: rl.Rectangle) void {
        rl.drawRectangleRounded(r, 0.03, 6, surface);
        rl.drawRectangleRoundedLinesEx(r, 0.03, 6, 1, border);
    }

    pub fn button(r: rl.Rectangle, label: [:0]const u8, enabled: bool, active: bool) void {
        const fill = if (active) surface else glass;
        rl.drawRectangleRounded(r, 0.12, 6, fill);
        rl.drawRectangleRoundedLinesEx(r, 0.12, 6, 1, if (enabled) border else muted);
        rl.drawText(label, @intFromFloat(r.x + 10), @intFromFloat(r.y + 8), 16, if (enabled) text else muted);
        if (active) {
            rl.drawRectangleRoundedLinesEx(r, 0.12, 6, 2, accent);
        }
    }
};

/// Fixed regions for `window_w` × `window_h`.
pub const Layout = struct {
    top: rl.Rectangle,
    video: rl.Rectangle,
    side: rl.Rectangle,
    side_body: rl.Rectangle,
    hist: rl.Rectangle,
    tabs: [3]rl.Rectangle,
    content: rl.Rectangle,
    track: rl.Rectangle,
    prompt: rl.Rectangle,
    propose: rl.Rectangle,
    vlm: rl.Rectangle,
    manual: rl.Rectangle,
    mode_actuators: rl.Rectangle,
    mode_teleop: rl.Rectangle,
    direction_pad: rl.Rectangle,
    manual_status: rl.Rectangle,
    manual_sliders_x: f32,
    manual_slider_w: f32,
    manual_slider_stride: f32,

    pub fn window() Layout {
        const margin: f32 = 24;
        const top_h: f32 = 56;
        const manual_h: f32 = 212;
        const col_gap: f32 = 22;
        const w: f32 = @as(f32, @floatFromInt(window_w));
        const h: f32 = @as(f32, @floatFromInt(window_h));

        const body_y = margin + top_h + 8;
        const body_h = h - body_y - manual_h - margin - 12;
        const video_w: f32 = 620;
        const side_x = margin + video_w + col_gap;
        const side_w = w - side_x - margin;

        const side: rl.Rectangle = .{ .x = side_x, .y = body_y, .width = side_w, .height = body_h };
        const pad: f32 = 16;
        const track_h: f32 = 38;
        const track: rl.Rectangle = .{
            .x = side.x + pad,
            .y = side.y + 42,
            .width = side_w - 2 * pad,
            .height = track_h,
        };
        const prompt_y = track.y + track_h + 22;
        const prompt_h: f32 = 36;
        const propose_w: f32 = 152;
        const prompt: rl.Rectangle = .{
            .x = side.x + pad,
            .y = prompt_y,
            .width = side_w - 2 * pad - propose_w - 14,
            .height = prompt_h,
        };
        const propose: rl.Rectangle = .{
            .x = prompt.x + prompt.width + 14,
            .y = prompt_y,
            .width = propose_w,
            .height = prompt_h,
        };
        const vlm_y = prompt_y + prompt_h + 14;
        const vlm_h: f32 = 72;
        const hist_y = vlm_y + vlm_h + 8;
        const hist_h: f32 = 22;
        const body_y0 = hist_y + hist_h + 10;
        const body_h0 = side.y + side.height - body_y0 - pad;
        const side_body: rl.Rectangle = .{ .x = side.x + pad, .y = body_y0, .width = side_w - 2 * pad, .height = body_h0 };
        const tab_h: f32 = 30;
        const tab_gap: f32 = 8;
        const tab_w = (side_body.width - 2 * tab_gap) / 3;
        const tabs: [3]rl.Rectangle = .{
            .{ .x = side_body.x, .y = side_body.y + 8, .width = tab_w, .height = tab_h },
            .{ .x = side_body.x + tab_w + tab_gap, .y = side_body.y + 8, .width = tab_w, .height = tab_h },
            .{ .x = side_body.x + 2 * (tab_w + tab_gap), .y = side_body.y + 8, .width = tab_w, .height = tab_h },
        };
        const content_y = side_body.y + 8 + tab_h + 10;
        const content: rl.Rectangle = .{
            .x = side_body.x + 4,
            .y = content_y,
            .width = side_body.width - 8,
            .height = side_body.y + side_body.height - content_y - 8,
        };

        const manual: rl.Rectangle = .{ .x = margin, .y = h - manual_h - margin, .width = w - 2 * margin, .height = manual_h };
        const pad_x = manual.x + 520;
        const status_x = manual.x + manual.width - 300;

        return .{
            .top = .{ .x = 0, .y = 0, .width = w, .height = top_h + margin },
            .video = .{ .x = margin, .y = body_y, .width = video_w, .height = body_h },
            .side = side,
            .side_body = side_body,
            .hist = .{ .x = side.x + pad, .y = hist_y, .width = side_w - 2 * pad, .height = hist_h },
            .tabs = tabs,
            .content = content,
            .track = track,
            .prompt = prompt,
            .propose = propose,
            .vlm = .{ .x = side.x + pad, .y = vlm_y, .width = side_w - 2 * pad, .height = vlm_h },
            .manual = manual,
            .mode_actuators = .{ .x = manual.x + 18, .y = manual.y + 48, .width = 128, .height = 32 },
            .mode_teleop = .{ .x = manual.x + 156, .y = manual.y + 48, .width = 108, .height = 32 },
            .direction_pad = .{ .x = pad_x, .y = manual.y + 44, .width = 168, .height = 148 },
            .manual_status = .{ .x = status_x, .y = manual.y + 48, .width = 280, .height = manual_h - 56 },
            .manual_sliders_x = manual.x + 108,
            .manual_slider_w = pad_x - manual.x - 130,
            .manual_slider_stride = 38,
        };
    }

    pub fn filterSlider(self: Layout, i: usize) rl.Rectangle {
        return .{
            .x = self.content.x,
            .y = self.content.y + 34 + @as(f32, @floatFromInt(i)) * 46,
            .width = self.content.width - 72,
            .height = 16,
        };
    }

    pub fn resetFilters(self: Layout) rl.Rectangle {
        return .{
            .x = self.content.x + self.content.width - 76,
            .y = self.content.y,
            .width = 76,
            .height = 26,
        };
    }

    pub fn followSlider(self: Layout, i: usize) rl.Rectangle {
        return .{
            .x = self.content.x + 96,
            .y = self.content.y + 32 + @as(f32, @floatFromInt(i)) * 22,
            .width = self.content.width - 96 - 64,
            .height = 12,
        };
    }

    pub fn resetFollow(self: Layout) rl.Rectangle {
        return self.resetFilters();
    }

    pub fn manualSlider(self: Layout, i: usize) rl.Rectangle {
        return .{
            .x = self.manual_sliders_x,
            .y = self.manual.y + 92 + @as(f32, @floatFromInt(i)) * self.manual_slider_stride,
            .width = self.manual_slider_w,
            .height = 16,
        };
    }
};

pub fn drawTopBar(status: [:0]const u8, status_live: bool, battery: [:0]const u8) void {
    Theme.panel(.{ .x = 20, .y = 12, .width = @as(f32, @floatFromInt(window_w)) - 40, .height = 44 });
    rl.drawText("Rover", 36, 22, 22, Theme.text);
    rl.drawText(status, 128, 26, 18, if (status_live) Theme.teal else Theme.amber);
    const bw = rl.measureText(battery, 16);
    rl.drawText(battery, window_w - bw - 36, 26, 16, Theme.muted);
}