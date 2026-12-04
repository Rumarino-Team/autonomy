//TODO: Implement the Low level Primitives for each type of platform
//  Clocks, Memory, asyc I/O, Events


//  Examples: Linux, Bare Metal Microcontrlllers (Registers IRQ, DMA) , Simulation( MUJOCO Virtual Time)


//  Thigns to implement:

// 1) Clock - Read monotomic time

// 2) EventLoop: Poll and wait for hardware events

// Uart: Asyncrnous Byte Communications

// GPio : Digital pin control

// System: Initializtaion , panic , watchdogs



pub const Kind = enum(u8){
    timer,
    io_ready,
    io_complete,
    fault,
};

pub const WaitResult = enum(u8){
    event,
    deadline
};

pub const Event = struct{
    source: u16, 
    kind: Kind,
};




pub const Platform = struct {
    clock: Clock,
    memory: Memory,
    events: Events,
    io: Io,
    system: System
};



pub const Io = struct {
    uart: Uart,
    spi: Spi,
    i2c : I2c,
    gpioL: Gpio,
    pwm: Pwm,
    network: Network,
    storage: Storage,
};