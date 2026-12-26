const std = @import("std");
const context = @import("../Context.zig");
const sensors = @import("../drivers/camera/sensors.zig");
const networking = @import("../drivers/networking/networking.zig");
const micro = @import("../drivers/microcontroller/micro.zig");
const State = context.State;

pub fn init(state: *State) !void {
    if (comptime context.Configuration.linux_io) {
        state.wait_queue = try LinuxQueue.init(context.Configuration.waiting_policy);
    }
}

pub fn deinit(state: *State) void {
    if (comptime context.Configuration.linux_io) {
        if (state.wait_queue) |*queue| queue.deinit();
        state.wait_queue = null;
    }
}

pub fn wait(state: *State) !void {
    switch (context.Configuration.platform) {
        .LinuxJetson, .LinuxLaptop => try LinuxQueue.wait(state),
        .LinuxSimulator, .SimFuzzing => {
            const simulation = @import("../simulator/SimulationWorld.zig");
            try simulation.SimulationWorldTick(state);
            try sensors.ReceiveSensor(state);
            sensors.consumeImu(state);
        },
    }
}

pub fn flush(_: *State) !void {
    // TODO: Submit outgoing driver work after the runtime tick.
}

pub const Event = enum {
    timer,
    camera,
    right,
    imu,
    udp_rx,
    micro_rx,
    micro_tx,
};

pub const WaitingPolicy = enum(u8) {
    Timer,
    Camera,
    IMU,

    fn trigger(policy: WaitingPolicy) Event {
        return switch (policy) {
            .Timer => .timer,
            .Camera => .camera,
            .IMU => .imu,
        };
    }
};

pub const LinuxQueue = struct {
    const count = @typeInfo(Event).@"enum".field_names.len;
    const linux = std.os.linux;

    ring: linux.IoUring,
    timer: ?linux.fd_t,
    policy: WaitingPolicy,
    armed: [count]bool = @splat(false),

    pub fn init(policy: WaitingPolicy) !LinuxQueue {
        const timer = if (policy == .Timer) try startPeriodicTimer() else null;
        errdefer {
            if (timer) |fd| _ = linux.close(fd);
        }
        return .{
            .ring = try linux.IoUring.init(16, 0),
            .timer = timer,
            .policy = policy,
        };
    }

    pub fn deinit(queue: *LinuxQueue) void {
        queue.ring.deinit();
        if (queue.timer) |fd| _ = linux.close(fd);
    }

    pub fn wait(state: *State) !void {
        const queue = if (state.wait_queue) |*open| open else return error.WaitQueueNotInitialized;
        switch (queue.policy) {
            .Camera => _ = try sensors.cameraFd(state),
            .IMU => if (sensors.imuFd(state) == null) return error.ImuNotConfigured,
            .Timer => {},
        }

        state.sensor.imu_buffer.reset();
        state.sensor.imu_ok = false;
        while (true) {
            try queue.armDrivers(state);
            _ = queue.ring.submit_and_wait(1) catch |err| switch (err) {
                error.SignalInterrupt => continue,
                else => return err,
            };

            var ready = false;
            // Handle other completions already available before giving the state to tick().
            // Each descriptor is armed once per pass, so input traffic cannot extend this batch.
            while (queue.ring.cq_ready() != 0) {
                const completion = try queue.ring.copy_cqe();
                if (try queue.collect(state, completion)) |event| {
                    if (event == queue.policy.trigger()) ready = true;
                }
            }
            if (ready) {
                sensors.consumeImu(state);
                return;
            }
        }
    }

    fn armDrivers(queue: *LinuxQueue, state: *const State) !void {
        try queue.arm(.timer, queue.timer, linux.POLL.IN);
        try queue.arm(.camera, sensors.cameraPollFd(state, false), linux.POLL.IN);
        try queue.arm(.right, sensors.cameraPollFd(state, true), linux.POLL.IN);
        try queue.arm(.imu, sensors.imuFd(state), linux.POLL.IN);
        if (state.networking.socket) |socket| {
            try queue.arm(.udp_rx, socket.handle, linux.POLL.IN);
        }
        if (state.micro.serial) |*serial| {
            try queue.arm(.micro_rx, serial.file.handle, linux.POLL.IN);
            if (serial.busy()) try queue.arm(.micro_tx, serial.file.handle, linux.POLL.OUT);
        }
    }

    fn arm(queue: *LinuxQueue, event: Event, fd: ?linux.fd_t, mask: u32) !void {
        const handle = fd orelse return;
        const armed = &queue.armed[@backingInt(event)];
        if (armed.*) return;
        _ = try queue.ring.poll_add(@backingInt(event), handle, mask);
        armed.* = true;
    }

    fn collect(queue: *LinuxQueue, state: *State, completion: linux.io_uring_cqe) !?Event {
        const event = std.enums.fromInt(Event, completion.user_data) orelse return error.UnknownPollEvent;
        queue.armed[@backingInt(event)] = false;
        if (completion.res < 0) return error.IoUringPollFailed;
        const flags: u32 = @intCast(completion.res);
        if (flags & (linux.POLL.ERR | linux.POLL.HUP | linux.POLL.NVAL) != 0) return error.DriverPollFailed;
        const mask: u32 = if (event == .micro_tx) linux.POLL.OUT else linux.POLL.IN;
        if (flags & mask == 0) return null;

        switch (event) {
            .timer => return if (try readTimer(queue.timer.?)) .timer else null,
            .camera, .right => return if (try sensors.acquireCamera(state)) .camera else null,
            .imu => return if (try sensors.acquireImu(state)) .imu else null,
            .udp_rx => networking.pollData(state) catch |err| switch (err) {
                error.Invalid => {},
                else => return err,
            },
            .micro_rx => try micro.pollReply(state),
            .micro_tx => if (state.micro.serial) |*serial| try serial.progress(state.micro.io),
        }
        return null;
    }

    fn startPeriodicTimer() !linux.fd_t {
        const result = linux.timerfd_create(.MONOTONIC, .{ .NONBLOCK = true, .CLOEXEC = true });
        if (linux.errno(result) != .SUCCESS) return error.TimerCreate;
        const fd: linux.fd_t = @intCast(result);
        errdefer _ = linux.close(fd);

        const period_ns = std.time.ns_per_s / context.mission_hz;
        const period: linux.timespec = .{
            .sec = period_ns / std.time.ns_per_s,
            .nsec = period_ns % std.time.ns_per_s,
        };
        const schedule: linux.itimerspec = .{ .it_value = period, .it_interval = period };
        if (linux.errno(linux.timerfd_settime(fd, .{}, &schedule, null)) != .SUCCESS) return error.TimerArm;
        return fd;
    }

    fn readTimer(fd: linux.fd_t) !bool {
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
};
