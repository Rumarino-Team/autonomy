const State = @import("../Context.zig").State;

pub fn SimulationWorldTick(state: *State) !void {
    _ = state;

    // Functions from old implementation TODO: We need to port it to the new code
    // There is no Frame abstractions in this code.

    // pub fn nextFrame(self: *Session, out: *Auv.Frame) !void {
    // try self.advanceSimulation();
    // var sample: Camera.Sample = .{};
    // try self.fillCameraSample(&sample);
    // const ComputerVision = @import("../ComputerVision.zig");
    // var cv = try ComputerVision.State.init(self.scene.allocator);
    // defer cv.deinit();
    // try cv.update(&sample, out);
    // for (state.simulator.) |force| forces.evaluate(force, self) catch |err| {
    //     std.log.warn("simulator step failed: {s}", .{@errorName(err)});
    //         self.failed = true;
    //         return error.SimulationFailed;
    //     };
}