const State = @import("../Context.zig").State;

pub fn CalculateDepth(state: *State) void {
    _ = state;
    // IMPLEMENT ALL THE DEPTH CALCULATIONS Possiblities

    // First idea to implement: Gather the data of the zed stereocamera
    //  and calculate the disparity. References the following link
    //https://github.com/stereolabs/zed-open-capture.git
    //

    // The other main idea is to calculate this with respect of the
    //  Of a neural network which input was an RGB frame
}

pub fn CalculateVIO(state: *State) void {
    _ = state;
}

pub fn RunYoloDetection(state: *State) void {
    _ = state;
}

pub fn CalculateClassicalSLAM(state: *State) void {
    _ = state;
}

pub fn Perception(state: *State) !void {
    CalculateDepth(state);
    CalculateVIO(state);
    RunYoloDetection(state);
    CalculateClassicalSLAM(state); // Loop Closures and Graphs optimizations
}