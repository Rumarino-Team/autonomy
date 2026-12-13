const std = @import("std");
const runtime = @import("runtimev2");
const simulator_enabled = @import("build_options").simulator;

test "runtimev2 module graph" {
    _ = runtime.State;
    _ = runtime.Configuration;
    _ = runtime.PlatformType;
}

test "simulation world compiles" {
    if (!simulator_enabled) return error.SkipZigTest;
    std.testing.refAllDecls(@FieldType(runtime.State, "simulator"));
    _ = &runtime.init;
    _ = &runtime.deinit;
    _ = &runtime.SimulationWorldTick;
}
