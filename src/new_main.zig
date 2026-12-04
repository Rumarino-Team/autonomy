const Platform = @import("Platform.zig");
const MissionIO = @import("MissionIo.zig");
const Runtime = @import("runtime.zig");
const Missions = @import("missions.zig");



const IO = MissionIO.Interface(
    MissionContext,
    ControlContext,
    PerceptionContext,
    Platform,
    config,
);


pub fn main() !void{


    var platform = try Platform.init();
    defer platform.deinit();

    var context = MissionContext.init();

    var io = try IO.init(&platform);
    defer io.deinit();

    var runtime = Runtime(Platform, IO).init(
        &platform,
        &io,
        &mission_context,
        &controller_context,
        &perception_context
    );



    Missions.cocoMission(*runtime);
    Missions.thrusterControl(*runtime);






}