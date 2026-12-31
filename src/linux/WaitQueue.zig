const std = @import("std");
const context = @import("../Context.zig");
const linux_context = @import("Context.zig");
const drivers = @import("io.zig");
const sensors = drivers.sensors;
const networking = drivers.networking;
const micro = drivers.micro;
const timer = drivers.timer;
const State = linux_context.State;

pub fn init(state: *State) !void {
    state.wait_queue = try LinuxQueue.init(linux_context.Configuration.waiting_policy);
}

pub fn deinit(state: *State) void {
    state.wait_queue.deinit();
}

pub fn wait(state: *State) !void {
    try LinuxQueue.wait(state);
}

pub fn flush(state: *State) !void {
    try LinuxQueue.flush(state);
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
        const timer_fd = if (policy == .Timer) try timer.startPeriodic(std.time.ns_per_s / context.mission_hz) else null;
        errdefer {
            if (timer_fd) |fd| timer.close(fd);
        }
        return .{
            .ring = try linux.IoUring.init(16, 0),
            .timer = timer_fd,
            .policy = policy,
        };
    }

    pub fn deinit(queue: *LinuxQueue) void {
        queue.ring.deinit();
        if (queue.timer) |fd| timer.close(fd);
    }

    /// Submits this tick's outgoing serial and UDP work after compute.
    pub fn flush(state: *State) !void {
        try micro.sendThrusters(&state.micro, &state.control.thrusters);



        // Sendinn
        const socket = state.networking.socket orelse return;
        const position = std.mem.asBytes(&state.perception.estimated_position);
        const orientation = std.mem.asBytes(&state.perception.estimated_attitude);
        const vectors = [2]std.posix.iovec_const{
            .{ .base = position.ptr, .len = position.len },
            .{ .base = orientation.ptr, .len = orientation.len },
        };
        const message: linux.msghdr_const = .{
            .name = null,
            .namelen = 0,
            .iov = &vectors,
            .iovlen = vectors.len,
            .control = null,
            .controllen = 0,
            .flags = 0,
        };
        while (true) {
            const result = linux.sendmsg(socket.handle, &message, 0);
            switch (linux.errno(result)) {
                .SUCCESS => return,
                .INTR => continue,
                else => return error.SendFailed,
            }
        }
        //TODO Implement dcorrectly
        // recorder.submit(&state.recorder,&state.wait_queue.ring,
    // );
    }

    pub fn wait(state: *State) !void {
        const queue = &state.wait_queue;
        switch (queue.policy) {
            .Camera => _ = try sensors.cameraFd(&state.sensor),
            .IMU => if (sensors.imuFd(&state.sensor) == null) return error.ImuNotConfigured,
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
                const samples = state.sensor.imu_buffer.measurements();
                state.sensor.imu_ok = samples.len != 0;
                if (state.sensor.imu_ok) state.sensor.imu = samples[samples.len - 1];
                return;
            }
        }
    }

    fn armDrivers(queue: *LinuxQueue, state: *const State) !void {
        try queue.arm(.timer, queue.timer, linux.POLL.IN);
        try queue.arm(.camera, sensors.cameraPollFd(&state.sensor, false), linux.POLL.IN);
        try queue.arm(.right, sensors.cameraPollFd(&state.sensor, true), linux.POLL.IN);
        try queue.arm(.imu, sensors.imuFd(&state.sensor), linux.POLL.IN);
        if (state.networking.socket) |socket| {
            try queue.arm(.udp_rx, socket.handle, linux.POLL.IN);
        }
        if (micro.pollHandle(&state.micro)) |handle| {
            try queue.arm(.micro_rx, handle, linux.POLL.IN);
            if (micro.txBusy(&state.micro)) try queue.arm(.micro_tx, handle, linux.POLL.OUT);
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
            .timer => return if (try timer.read(queue.timer.?)) .timer else null,
            .camera, .right => return if (try sensors.acquireCamera(&state.sensor)) .camera else null,
            .imu => return if (try sensors.acquireImu(&state.sensor)) .imu else null,
            .udp_rx => networking.pollData(&state.networking, &state.control) catch |err| switch (err) {
                error.Invalid => {},
                else => return err,
            },
            .micro_rx => try micro.pollReply(&state.micro),
            .micro_tx => try micro.progressTx(&state.micro),
        }
        return null;
    }
};
