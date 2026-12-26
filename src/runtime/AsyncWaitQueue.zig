const context =   @import("../Context.zig");
const std =  @import("std");
const platform  = context.Configuration.platform;
const State =  context.State;

pub fn init(state: *State, allocator: std.mem.Allocator, io: std.Io) !void {
//TODO
 switch(platform){
    .LinuxJetson => {
        //TODO Implement the Io uring stuff
        LinuxQueue.init(state);
    }
    //TODO: We can put IO uring Complete and submitter ring buffer implementation
    //     But for a Microcontroller target. The idea is to support runtime for MicroControllers

 }
}

pub fn deinit(state: *State) void{
    //TODO
}


pub fn now(self: *const Self) u64{
    //TODO
}


pub fn wait(state: *State ){
    //TODO
}

pub fn flush(state: *State) !void{
    //TODO
}




pub const Event =  enum{
    timer,
    camera,
    right,
    imu

    // udp_rx
    // udp_tx,
    // micro_rx,
    // micro_tx,
    // storage_recording


};


pub const LinuxQueue =  struct {
    const count =  @typeInfo(Event).@"enum".field_names.len;
    const linux =  std.os.linux;
    ring : ?linux.IoUring,
    timer: i32,
    armed: [count]bool =  @splat(false),

    fn init() LinuxQueue {
        const fd =  linux.timerfd_create(
            .MONOTONIC,
            .{
                .NONBLOCK = true,
                .CLOEXEC =  true,
            },
        );

    if(linux.errno(fd) != .SUCCESS)
        return error.TimerCreate;
    errdefer _ =  linux.close(@intCast(fd));

    const ring = try linux.IoUring.init(16,0);

    return .{
        .ring =  ring,
        .timer =  @intCast(fd)
    };
    }



    fn startPeriodicTimer


};