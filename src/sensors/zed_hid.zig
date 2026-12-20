//! ZED Mini / ZED 2 / ZED 2i MCU IMU over USB HID hidraw.
//! Protocol and scaling follow Stereolabs zed-open-capture: raw accel/gyro, no factory calibration.
//! Needs a hidraw udev rule for vendor 0x2b03 (MCU products 0xf681, 0xf781, 0xf881).
const std = @import("std");
const linux = std.os.linux;
const context = @import("../Context.zig");

const vendor_id: u16 = 0x2b03;
const mcu_product_ids = [_]u16{ 0xf681, 0xf781, 0xf881 };

const rep_sensor_data: u8 = 0x01;
const rep_request_set: u8 = 0x21;
const rep_stream_status: u8 = 0x32;
const cmd_ping: u8 = 0xf2;

const acc_scale: f64 = 9.8189 * (8.0 / 32768.0);
const gyro_scale_deg: f64 = 1000.0 / 32768.0;
const temp_scale: f32 = 0.01;
const ping_period: u32 = 400;

const raw_report_len = 62;

pub const Device = struct {
    fd: linux.fd_t,
    samples_since_ping: u32 = 0,

    pub fn open() !Device {
        const path = try findHidraw();
        const fd = try openPath(path, .{ .ACCMODE = .RDWR, .NONBLOCK = true, .CLOEXEC = true });
        errdefer closeFd(fd);
        var self: Device = .{ .fd = fd };
        try self.setStream(true);
        try self.ping();
        return self;
    }

    pub fn close(self: *Device) void {
        self.setStream(false) catch {};
        closeFd(self.fd);
        self.* = undefined;
    }

    /// Reads one HID report. Returns null when the IMU sample is marked invalid.
    pub fn readImu(self: *Device) !?context.ImuSample {
        var buf: [64]u8 = undefined;
        const n = std.posix.read(self.fd, &buf) catch |err| switch (err) {
            error.WouldBlock => return error.WouldBlock,
            else => return err,
        };
        if (n < raw_report_len) return error.HidShortReport;
        if (buf[0] != rep_sensor_data) return error.HidUnexpectedReport;

        self.samples_since_ping += 1;
        if (self.samples_since_ping >= ping_period) {
            self.samples_since_ping = 0;
            try self.ping();
        }
        if (buf[1] != 0) return null;

        const gX = std.mem.readInt(i16, buf[10..12], .little);
        const gY = std.mem.readInt(i16, buf[12..14], .little);
        const gZ = std.mem.readInt(i16, buf[14..16], .little);
        const aX = std.mem.readInt(i16, buf[16..18], .little);
        const aY = std.mem.readInt(i16, buf[18..20], .little);
        const aZ = std.mem.readInt(i16, buf[20..22], .little);
        const imu_temp = std.mem.readInt(i16, buf[28..30], .little);
        const gyro_to_rad = std.math.pi / 180.0;
        return .{
            .linear_acceleration = .{
                @as(f64, @floatFromInt(aX)) * acc_scale,
                @as(f64, @floatFromInt(aY)) * acc_scale,
                @as(f64, @floatFromInt(aZ)) * acc_scale,
            },
            .angular_velocity = .{
                @as(f64, @floatFromInt(gX)) * gyro_scale_deg * gyro_to_rad,
                @as(f64, @floatFromInt(gY)) * gyro_scale_deg * gyro_to_rad,
                @as(f64, @floatFromInt(gZ)) * gyro_scale_deg * gyro_to_rad,
            },
            .orientation = null,
            .magnetic_field = null,
            .temperature_c = @as(f32, @floatFromInt(imu_temp)) * temp_scale,
            .timestamp_ns = monotonicNs(),
        };
    }

    fn setStream(self: *Device, enable: bool) !void {
        var buf = [_]u8{ rep_stream_status, @intFromBool(enable) };
        try hidSetFeature(self.fd, &buf);
    }

    fn ping(self: *Device) !void {
        var buf = [_]u8{ rep_request_set, cmd_ping };
        try hidSetFeature(self.fd, &buf);
    }
};

fn hidSetFeature(fd: linux.fd_t, buf: []u8) !void {
    const request = hidIocsFeature(@intCast(buf.len));
    while (true) {
        const rc = linux.ioctl(fd, request, @intFromPtr(buf.ptr));
        switch (linux.errno(rc)) {
            .SUCCESS => return,
            .INTR => continue,
            else => return error.HidFeatureFailed,
        }
    }
}

fn hidIocsFeature(len: u32) u32 {
    const ioc_write: u32 = 1;
    const ioc_read: u32 = 2;
    return ((ioc_write | ioc_read) << 30) | (len << 16) | (@as(u32, 'H') << 8) | 0x06;
}

fn findHidraw() ![:0]const u8 {
    const paths = [_][:0]const u8{
        "/dev/hidraw0",  "/dev/hidraw1",  "/dev/hidraw2",  "/dev/hidraw3",
        "/dev/hidraw4",  "/dev/hidraw5",  "/dev/hidraw6",  "/dev/hidraw7",
        "/dev/hidraw8",  "/dev/hidraw9",  "/dev/hidraw10", "/dev/hidraw11",
        "/dev/hidraw12", "/dev/hidraw13", "/dev/hidraw14", "/dev/hidraw15",
        "/dev/hidraw16", "/dev/hidraw17", "/dev/hidraw18", "/dev/hidraw19",
        "/dev/hidraw20", "/dev/hidraw21", "/dev/hidraw22", "/dev/hidraw23",
        "/dev/hidraw24", "/dev/hidraw25", "/dev/hidraw26", "/dev/hidraw27",
        "/dev/hidraw28", "/dev/hidraw29", "/dev/hidraw30", "/dev/hidraw31",
    };
    const uevents = [_][:0]const u8{
        "/sys/class/hidraw/hidraw0/device/uevent",  "/sys/class/hidraw/hidraw1/device/uevent",
        "/sys/class/hidraw/hidraw2/device/uevent",  "/sys/class/hidraw/hidraw3/device/uevent",
        "/sys/class/hidraw/hidraw4/device/uevent",  "/sys/class/hidraw/hidraw5/device/uevent",
        "/sys/class/hidraw/hidraw6/device/uevent",  "/sys/class/hidraw/hidraw7/device/uevent",
        "/sys/class/hidraw/hidraw8/device/uevent",  "/sys/class/hidraw/hidraw9/device/uevent",
        "/sys/class/hidraw/hidraw10/device/uevent", "/sys/class/hidraw/hidraw11/device/uevent",
        "/sys/class/hidraw/hidraw12/device/uevent", "/sys/class/hidraw/hidraw13/device/uevent",
        "/sys/class/hidraw/hidraw14/device/uevent", "/sys/class/hidraw/hidraw15/device/uevent",
        "/sys/class/hidraw/hidraw16/device/uevent", "/sys/class/hidraw/hidraw17/device/uevent",
        "/sys/class/hidraw/hidraw18/device/uevent", "/sys/class/hidraw/hidraw19/device/uevent",
        "/sys/class/hidraw/hidraw20/device/uevent", "/sys/class/hidraw/hidraw21/device/uevent",
        "/sys/class/hidraw/hidraw22/device/uevent", "/sys/class/hidraw/hidraw23/device/uevent",
        "/sys/class/hidraw/hidraw24/device/uevent", "/sys/class/hidraw/hidraw25/device/uevent",
        "/sys/class/hidraw/hidraw26/device/uevent", "/sys/class/hidraw/hidraw27/device/uevent",
        "/sys/class/hidraw/hidraw28/device/uevent", "/sys/class/hidraw/hidraw29/device/uevent",
        "/sys/class/hidraw/hidraw30/device/uevent", "/sys/class/hidraw/hidraw31/device/uevent",
    };
    for (uevents, paths) |uevent_path, dev_path| {
        const ids = readHidIds(uevent_path) orelse continue;
        if (ids.vendor != vendor_id) continue;
        for (mcu_product_ids) |pid| {
            if (ids.product == pid) return dev_path;
        }
    }
    return error.ZedHidNotFound;
}

fn readHidIds(path: [:0]const u8) ?struct { vendor: u16, product: u16 } {
    const fd = openPath(path, .{ .ACCMODE = .RDONLY, .CLOEXEC = true }) catch return null;
    defer closeFd(fd);
    var buf: [512]u8 = undefined;
    const n = std.posix.read(fd, &buf) catch return null;
    const text = buf[0..n];
    const key = "HID_ID=";
    const start = std.mem.indexOf(u8, text, key) orelse return null;
    var rest = text[start + key.len ..];
    if (std.mem.indexOfScalar(u8, rest, '\n')) |end| rest = rest[0..end];
    var parts = std.mem.splitScalar(u8, rest, ':');
    _ = parts.next() orelse return null;
    const vendor_hex = parts.next() orelse return null;
    const product_hex = parts.next() orelse return null;
    const vendor = std.fmt.parseInt(u16, vendor_hex, 16) catch return null;
    const product = std.fmt.parseInt(u16, product_hex, 16) catch return null;
    return .{ .vendor = vendor, .product = product };
}

fn openPath(path: [:0]const u8, flags: linux.O) !linux.fd_t {
    while (true) {
        const rc = linux.open(path, flags, 0);
        switch (linux.errno(rc)) {
            .SUCCESS => return @intCast(rc),
            .INTR => continue,
            else => return error.HidOpenFailed,
        }
    }
}

fn closeFd(fd: linux.fd_t) void {
    _ = linux.close(fd);
}

fn monotonicNs() u64 {
    var ts: linux.timespec = undefined;
    if (linux.errno(linux.clock_gettime(.MONOTONIC, &ts)) != .SUCCESS) return 0;
    return @as(u64, @intCast(ts.sec)) * std.time.ns_per_s + @as(u64, @intCast(ts.nsec));
}
