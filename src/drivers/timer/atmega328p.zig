//! ATmega328P Timer0 millisecond clock used by the MCU runtime.
const sreg = 0x5F;
const tccr0a = 0x44;
const tccr0b = 0x45;
const timsk0 = 0x6E;

var timer0_millis: u32 = 0;
var timer0_fract: u8 = 0;

fn io8(comptime address: u16) *volatile u8 {
    return @ptrFromInt(address);
}

pub fn cli() void {
    asm volatile ("cli" ::: .{ .memory = true });
}

pub fn sei() void {
    asm volatile ("sei" ::: .{ .memory = true });
}

pub fn millis() u32 {
    const saved = io8(sreg).*;
    cli();
    const now = @as(*volatile u32, &timer0_millis).*;
    io8(sreg).* = saved;
    return now;
}

pub fn delayMs(duration: u32) void {
    const started_ms = millis();
    while (millis() -% started_ms < duration) {}
}

/// Timer0 overflow. Same 1.024 ms step Arduino uses for millis() at 16 MHz.
export fn __vector_16() callconv(.avr_signal) void {
    const millis_ptr: *volatile u32 = &timer0_millis;
    const fract_ptr: *volatile u8 = &timer0_fract;
    var elapsed = millis_ptr.*;
    var fract = fract_ptr.*;
    elapsed +%= 1;
    fract += 3;
    if (fract >= 125) {
        fract -= 125;
        elapsed +%= 1;
    }
    fract_ptr.* = fract;
    millis_ptr.* = elapsed;
}

pub fn start() void {
    // Fast PWM, prescaler 64, overflow interrupt. COM bits stay clear, so
    // D5 and D6 remain GPIO for the thruster pulses.
    io8(tccr0a).* = (1 << 0) | (1 << 1);
    io8(tccr0b).* = (1 << 0) | (1 << 1);
    io8(timsk0).* = 1 << 0;
}
