const std = @import("std");


const io = std.Io;





pub const Channel = struct {
    userdata: *anyopaque,
    vtable: *const VTable,


    const VTable = struct{
        send: *const fn(
            *anyopaque,
            std.Io,
            []const u8,
        ) SendError!void,

        receive: *const fn(
            *anyopaque,
            std.Io,
            []u8,
        )ReceiveError !?usize
    };


};


pub fn Endpoint(
    comptime Channel: type,
    comptime Protocol: type,
    comptime Tx: type,
    comptime Rx: type,
    comptime Codec: type,
) type{
    return struct{
        channel: Channel,

        tx_buffer: [1024]u8,
        rx_buffer: [1024]u8,

        const Self = @This();

        pub fn send(
            self: *Self,
            io: std.Io,
            message: Protocol.Message,
        ) !void {
            var writter: std.Io.Writer = .fixed(&self.tx_buffer);
            try Protocol.encode(&writer, message);


            try self.channel.send(
                io,
                writer.buffered(),
            );
        }


         pub fn receive(
            self: *Self,
            io: std.Io,
         ) !?Protocol.Message{
            const n = try self.channel.receive(
                io,
                &self.rx_buffer,
            ) orelse return null;

            var reader: std.Io.Reader = .fixed(self.rx_buffer[0..n]);

            return try Protocol.decode(&reader);
         }

    };
}


pub fn Camara(comptime Driver: type) type {
    return struct{
        driver: Driver,
        pub fn configure(
            self: *@This(),
            io:std.IIo,
            config: CameraConfig,
        ) !void{
            //Configure resolution fps and other things.
        }

        pub fn acquire(
            srlf: *@This(),
            io: std.Io,
        ) ?!Frame{
            // Acquire the Frame.
        }

        pub fn release(
            self: *@This(),
            io: std.Io,
            frmae:Frame,
        )! void{
            //Return buffer to driver.
        }

    }
}


pub fn Motor(comptime Driver: type) type {
    return struct {
        driver: Driver,

        pub fn setVelocity(
            self: *@This(),
            io: std.Io,
            velocity: f32,
        ) !void {
            // Set motor velocity.
        }

        pub fn stop(
            self: *@This(),
            io: std.Io,
        ) !void {
            // Stop motor.
        }
    };
}



// Examples of Endpoint implementatons

const Arduino = Endpoint(SerialChannel, RoboticsProtocol);
const Viewer = Endpoint(UdpChannel, RoboticsProtocol);
const FlightController = Endpoint(SerialChannel, MavlinkProtocol);




pub const Devices = struct {

    front_camera: Camera(V4L2Driver),
    bottom_camera: Camera(V4L2Driver),

    arduino: Endpoint(
        SerialChannel,
        RoboticsProtocol,
        ActuatorCommand,
        SensorData,
        BinaryCodec,
    ),

    telemetry: Endpoint(
        UdpChannel,
        TelemetryProtocol,
        TelemetryData,
        ViewerCommand,
        BinaryCodec,
    ),
};


pub const DeviceOperation = union(enum) {
    standard: std.Io.Operation,

    spi_transfer: SpiTransfer,
    i2c_transfer: I2cTransfer,

    camera_acquire: CameraAcquire,
    camera_release: CameraRelease,

    gpio_read: GpioRead,
    gpio_write: GpioWrite,

    dma_transfer: DmaTransfer,
};