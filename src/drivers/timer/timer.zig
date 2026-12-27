const std = @import("std");
const linux = std.os.linux;

pub const Fd = linux.fd_t;

/// Opens a nonblocking monotonic `timerfd` that expires every `period_ns`.
pub fn startPeriodic(period_ns: u64) !Fd {
    const result = linux.timerfd_create(.MONOTONIC, .{ .NONBLOCK = true, .CLOEXEC = true });
    if (linux.errno(result) != .SUCCESS) return error.TimerCreate;
    const fd: Fd = @intCast(result);
    errdefer close(fd);

    const period: linux.timespec = .{
        .sec = @intCast(period_ns / std.time.ns_per_s),
        .nsec = @intCast(period_ns % std.time.ns_per_s),
    };
    const schedule: linux.itimerspec = .{ .it_value = period, .it_interval = period };
    if (linux.errno(linux.timerfd_settime(fd, .{}, &schedule, null)) != .SUCCESS) return error.TimerArm;
    return fd;
}

/// Drains the timer. Returns true when at least one period elapsed.
pub fn read(fd: Fd) !bool {
    var expirations: u64 = undefined;
    while (true) {
        const result = linux.read(fd, std.mem.asBytes(&expirations), @sizeOf(u64));
        switch (linux.errno(result)) {
            .SUCCESS => return result == @sizeOf(u64) and expirations != 0,
            .INTR => continue,
            .AGAIN => return false,
            else => return error.TimerRead,
        }
    }
}

pub fn close(fd: Fd) void {
    _ = linux.close(fd);
}
