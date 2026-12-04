//TODO Implement Interfaces for handleing bare metal microcontrollers and Linux 
//  Systems calls and drivers.

// 1) Sensors : Camera , IMU



// 2) Actuators: GPIO based on PWM



// 3) Commands and Telemetry: Communications Channels Wifi, Ethernet, Stdout



const MissionIO = @This();




pub fn init() MissionIO{
    return .{};
}


pub fn ingress()void {

    self: *MissionIO,
    platform: anytype,
    ctx: *MissionContext,

}





