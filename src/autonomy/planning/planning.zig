const perception = @import("../perception/perception.zig");

pub const DepthKeyFrames = struct {
    // TODOD
};
pub const VoxelFrame = struct {
    // TODOD
};
pub const MeshFrame = struct {};

pub const PlanningContext = struct {
    depth_keyframes_buffer: [10]DepthKeyFrames = @splat(.{}),
    voxel_representation: [5]VoxelFrame = @splat(.{}),
    mesh_representation: [5]MeshFrame = @splat(.{}),
};

pub fn LocalPlanning(planning: *PlanningContext, perception_ctx: *const perception.PerceptionContext) !void {
    _ = planning;
    _ = perception_ctx;

    // Planning depends on the map representation
    // I have the following ideas:

    // The main data we should always saved for planning
    // is a buffer of the source of truth data that we are going
    //  to save our maps or have a hierarchy cache system

    // generateWaypoints(depth,&candidates);
    // generateCandidateEdges(candidates,&edges);
    // generateCollisionQueries(edges,&queries);
    // spatial.queryBatch(queries,&results,execution_policy);
    // searchPath(candidates,edges,results);
}
