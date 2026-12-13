const State = @import("../Context.zig").State;

pub fn Visualize(state: *State) !void {
    if (state.visualizer.enabled) {
        // Visualizer.tick()
    }
}