//! ZED X / ZED X Nano BMI088 IMU over the Stereolabs SPSC character device.
//! The ZED X Driver creates `/dev/spsc_bmiN`. Packet layout is not public; this
//! reader dumps the first packets and parses a provisional packed sample until a
//! live Jetson dump confirms the offsets. Do not share the fd with IMU_Daemon or the ZED SDK.
const std = @import("std");
const linux = std.os.linux;
const context = @import("../Context.zig");

const default_path: [:0]const u8 = "/dev/spsc_bmi0";
const dump_packets: u32 = 4;
/// Provisional record size used until a hardware dump confirms the layout.
const provisional_sample_len = 32;

const acc_range_g: f64 = 12.0;
const gyro_range_dps: f64 = 1000.0;
const accel_scale: f64 = acc_range_g * 9.80665 / 32768.0;
const gyro_scale_rad: f64 = (gyro_range_dps / 32768.0) * (std.math.pi / 180.0);

pub const Device = struct {
    fd: linux.fd_t,
    dumps_left: u32 = dump_packets,
    leftover: [provisional_sample_len]u8 = undefined,
    leftover_len: usize = 0,

    pub fn open() !Device {
        const fd = try openPath(default_path, .{ .ACCMODE = .RDONLY, .NONBLOCK = true, .CLOEXEC = true });
        return .{ .fd = fd };
    }

    pub fn close(self: *Device) void {
        closeFd(self.fd);
        self.* = undefined;
    }

    /// Reads available SPSC bytes and returns the newest complete IMU sample.
    pub fn readImu(self: *Device) !?context.ImuSample {
        var buf: [512]u8 = undefined;
        const n = std.posix.read(self.fd, &buf) catch |err| switch (err) {
            error.WouldBlock => return error.WouldBlock,
            else => return err,
        };
        if (n == 0) return error.WouldBlock;
        if (self.dumps_left != 0) {
            dumpPacket(self.dumps_left, buf[0..n]);
            self.dumps_left -= 1;
        }
        return self.parseBytes(buf[0..n]);
    }

    fn parseBytes(self: *Device, bytes: []const u8) ?context.ImuSample {
        var latest: ?context.ImuSample = null;
        var offset: usize = 0;
        if (self.leftover_len != 0) {
            const need = provisional_sample_len - self.leftover_len;
            if (bytes.len < need) {
                @memcpy(self.leftover[self.leftover_len..][0..bytes.len], bytes);
                self.leftover_len += bytes.len;
                return null;
            }
            @memcpy(self.leftover[self.leftover_len..][0..need], bytes[0..need]);
            latest = parseSample(self.leftover[0..provisional_sample_len]);
            self.leftover_len = 0;
            offset = need;
        }
        while (offset + provisional_sample_len <= bytes.len) : (offset += provisional_sample_len) {
            latest = parseSample(bytes[offset..][0..provisional_sample_len]);
        }
        if (offset < bytes.len) {
            self.leftover_len = bytes.len - offset;
            @memcpy(self.leftover[0..self.leftover_len], bytes[offset..]);
        }
        return latest;
    }
};

fn parseSample(raw: *const [provisional_sample_len]u8) context.ImuSample {
    const timestamp = std.mem.readInt(u64, raw[0..8], .little);
    const ax = std.mem.readInt(i16, raw[8..10], .little);
    const ay = std.mem.readInt(i16, raw[10..12], .little);
    const az = std.mem.readInt(i16, raw[12..14], .little);
    const gx = std.mem.readInt(i16, raw[14..16], .little);
    const gy = std.mem.readInt(i16, raw[16..18], .little);
    const gz = std.mem.readInt(i16, raw[18..20], .little);
    return .{
        .linear_acceleration = .{
            @as(f64, @floatFromInt(ax)) * accel_scale,
            @as(f64, @floatFromInt(ay)) * accel_scale,
            @as(f64, @floatFromInt(az)) * accel_scale,
        },
        .angular_velocity = .{
            @as(f64, @floatFromInt(gx)) * gyro_scale_rad,
            @as(f64, @floatFromInt(gy)) * gyro_scale_rad,
            @as(f64, @floatFromInt(gz)) * gyro_scale_rad,
        },
        .orientation = null,
        .magnetic_field = null,
        .temperature_c = 0,
        .timestamp_ns = if (timestamp > 1_000_000_000) timestamp else monotonicNs(),
    };
}

fn dumpPacket(remaining: u32, bytes: []const u8) void {
    std.log.info("zed spsc dump {d}: {d} bytes", .{ dump_packets - remaining + 1, bytes.len });
    var i: usize = 0;
    while (i < bytes.len) : (i += 16) {
        const end = @min(i + 16, bytes.len);
        std.log.info("  {x:0>4}: {x}", .{ i, bytes[i..end] });
    }
}

fn openPath(path: [:0]const u8, flags: linux.O) !linux.fd_t {
    while (true) {
        const rc = linux.open(path, flags, 0);
        switch (linux.errno(rc)) {
            .SUCCESS => return @intCast(rc),
            .INTR => continue,
            else => return error.SpscOpenFailed,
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
