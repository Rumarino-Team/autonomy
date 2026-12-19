const std = @import("std");
const  context = @import("../Context.zig");
const State =context.State;
const net = std.Io.net;
const linux = std.os.linux;
const TelemetryPollData = struct{

};

//TODO This is incomplete we need to finish the code
// But the main idea of using iovec and Io.Reader and takeStruct 
// is in here.

const TelemetrySendData = struct{
    position: *const[3]f32,
    orientation: *const[4]f32, 

    fn borrow(state: *State ) TelemetrySendData {
        return .{
            .position = &state.perception.estimated_position,
            .orientation = &state.perception.estimated_attitude,
        };
    }

};


const CommandData = struct{
    pid_constants: [6]f32
};

fn pollData(state: *State) void{
        const packet = try reader.takeStruct(
        CommandPacket,
        .little,
    );

    if (!std.math.isFinite(packet.requested_depth))
        return error.InvalidCommand;

    self.request_id.* = packet.request_id;
    self.requested_depth.* = packet.requested_depth;


}

fn Iovecs( comptime T: type) type {
    return [@typeInfo(T).array.len]linux.iovec_const;
}

fn collectIovecs(comptime data: anytype) Iovecs(@TypeOf(data)){

    const T =k @TypeOf(...)
    inline for (@typeInfo(data)., 0.. )
}



fn sendData(state : *const State) !void{
    const linux = std.os.linux;
    const data = TelemetrySendData.borrow(state);
    const vectors = collectIovecs(data);
    
    const message : linux.msghdr_const = .{

    };


}


pub fn NetworkingInit(init: std.process.Init, state: *State) !void{
    const adreess = try net.IpAddress.parse(

    );
}

pub fn Networking(state: *State) !void{
    switch (context.Configuration.platform) {
        .Linux =>{
            pollData(state);
            sendData(state);
        },
        .Simulation =>}{
            SimulationPollData(state);
            SimulationSendData(state);
        }
    }
}