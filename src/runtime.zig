
const Auv = @import("Auv.zig");
const math = @import("math.zig");
const std = @import("std");
const bc = @import("BodyControl.zig");
const Scalar = @import("build_options").Scalar;

pub const Access = enum {
    controllable,
    runtime,
    private,
};

pub const FieldMetadata = struct {
    access: Access,

    publish: bool = true,
};

pub const Vector3 = @Vector(3,Scalar); // Position and Rotation
pub const Vector2 = @Vector(2, Scalar);// 2d Image Points
pub const Vector4 = @Vector(4, Scalar);// Quaternions
pub const Vector6 = @Vector(6, Scalar);// Odometry Pose







pub const Point2u = extern struct {
    x: u32,
    y: u32,
};


const Object2d = struct{
    top_left: Point2u,
    bottom_right : Point2u,
    id: u32,
    cls: u8
};

const IMUFrame = struct{
    accel: Vector3,
    gyro: Vector3,
    imu_quat: Vector4,
};




const PerceptionContext: struct {
    persistent_objects_array: [Auv.Frame.max_objects]Auv.Object,  
    seen_objects_len: u8, // TODO: Can we replace this with a slice?
    persistent_2d_objects_array:[Auv.Frame.max_objects]Auv.Object2d,
    seen_objects2d_len: u8,
};

pub const OdometryPid = struct {
    rotation_gate: f64,
    kp: Vector6,
    ki: Vector6,
    kd: Vector6,
};

const DOF6 = 6;
const DOF3  = 3;
const ControlContext = struct{
    target_position: Vector3,
    target_orientation: Vector3,
    translation : ?Vector3,

    targer_velocity: Vector3,
    target_angular_velocity: Vector3,
    derivative: ?Vector3,
    
    pose_sum_err : Vector6,
    pose_prev_err: Vector6,



    available_pose_axes :[6]bool,




    tilt_correction: Vector3,
    force_error: Vector3,
    pose_prev_timestamp_ns: ?u64,

    seen_objects2d: [Auv.Frame.max_objects]Auv.Object2d,
    seen_objects2d_len: u8,
    desired_2d_position: Vector2,
    desired_2d_object_height: Scalar,
    rotation_limit: Vector3,
    camera_forward: Vector3,

    tam: [8]Vector6,
    odometry: struct{
    rotation_gate: f64,
    kp: Vector6,
    ki: Vector6,
    kd: Vector6,
    },



    ibvs_center_deadband: f64,
    ibvs_target_height: f64,
    ibvs_interaction_cols: u8,
    ibvs_interaction: [DOF6][DOF3]f64,
    goal_dist_threshold: f64,
    thrustor_saturate: f64,


};
const Goal = struct {
    position: Vector3,
    look_at: Vector3
};
pub const MissionId = enum(u8){ 
    prequalify_coco,
    prequalify_robosub,
    teleop,
    mission_control,
    thruster_control
    };
const MissionContext = struct {
    step: []const u8,
    goal_queue_buf: [100]Goal = @splat(std.mem.zeroes(Goal)),
    queue: std.Deque(Goal) = undefined,
    mission_id : MissionId,
};


fn controlUpdate(ctx: *MissionContext, control_ctx: * ControlContext, sensor_ctx: *Auv.Frame) void{
//Stage 1: Calculate the Error based on Sensors Data
    
    // Stage 1.1: Calculate the Visual Error 
    
    const visual_error  = blk: {
        const image_metrics = math.boxMetrics(
        sensor_ctx.image_width,
        sensor_ctx.image_height,
        .{sensor_ctx.objects2d[0].top_left.x, sensor_ctx.objects2d[0].top_left.y},
        .{sensor_ctx.objects2d[0].bottom_right.x, sensor_ctx.objects2d[0].bottom_right.y}
        );
       const image_error = [3]Scalar{
        math.withinDeadband(control_ctx.desired_2d_position[0], image_metrics.cx),
        math.withinDeadband(control_ctx.desired_2d_position[1], image_metrics.cy),
        (control_ctx.desired_2d_object_height  - image_metrics.height)
       };
       const  mapped = math.mapInteraction(control_ctx.ibvs_interaction, image_error) catch{
        return null;
       };
        const current_quaternions = bc.normializedQuat(sensor_ctx.camera_pose.quat) catch return null;
        const current_yaw = math.quaternionToEuler(current)[2] + mapped[5];
        
        // Calculate the new Quaternions based on the target , the limit angles and the direction of the camera
        // and the current forward direction
        const order : [3]usize  =. {2,0,1};
        const axes: [3]Vector3 ={.{1,0,0}, .{0,1,0}, .{0,0,1}};
        var new_quaternion : Vector4 = .{0,0,0,1} // Start with the identity quaternion trasnformation 
        for(order)|i|{
            if(control_ctx.rotation_limit[i] == 0) continue;
            const angle = bc.axisAimAngle(axes[i], control_ctx.camera_forward,current_yaw) catch |err|switch (err) {
                error.InvalidVector => continue,
                else => |e| return e,
            } orelse continue;
        const clamped_forward  = try bc.forwardRotation(axes[i], std.math.clamp(angle,-control_ctx.rotation_limit[i], control_ctx.rotation_limit[i] ))
        new_quaternion = try bc.normalizedQuat(math.quaternionMul(q,clamped_forward ));
        }
        var angular = bc.attitudeError(current_quaternions, new_quaternion);
        angular[0] += mapped[3];
        angular[1] += mapped[4];
        
        return .{mapped[0], mapped[1], mapped[2], angular[0], angular[1], angular[2]};
    };  

    // Stage 1.2: Calcualte the  poseError
    
    var position_error = blk: {
        const world_position_error = sensor_ctx.camera_pose.pos - control_ctx.target_position;
        //TODO do the corresponding masking for the ok_axis_positions
        const body_q = bc.normalizedQuat(sensor_ctx.camera_pose.quat) catch return .{0,0,0};
        const body_translation_error = math.quaternionRotate((math.quaternionConjugate(body_q)),world_position_error );
        const angular = attitudeForward //TODO continue and finish
        return .{body_translation_error[0], body_translation_error[1], body_translation_error[2], angular[0], angular[1], angular[2]};
        };// TODO


    //Stage 1.3 Calculate the Greedy Combination of Visual Data And Positional Data
    // Positional > VisualData > Default Zero value
    
    var final_body_error: Vector6 = undefined;
    inline for (0..DOF3) |i| {
        if (control_ctx.available_pose_axes[i]) {
            final_body_error[i] = position[i];
        } else if (visual) |vis| {
            final_body_error[i] = vis[i];
        } else {
            final_body_error[i] = 0;
        }
    }




// Stage 2: Calculate the directions  we can move based on the Thruster Allocation Matrix
//          and calculate the Tilt Angles if we are underactuated for linear direction forces

    const moments = bc.ThrusterDirections.FromTalMoments(taw_rows)
   //TODO: Calculate the other stufff related to tilting and force Converage






// Stage 3: Convert the Force Vectors to a mapped Thruster Force
        //TODO : Make the TAM multiplication

}


fn perceptionProcessing()void {

}

var controller_context : ControlContext = undefined;
var sensor_context : Auv.Frame = undefined;
var mission_context : MissionContext = undefined;
pub fn init() void{
//TODO initialize all the contexts
}


pub fn Runtime(comptime Platform: type) type{
    return struct{
        platform: Platform,


        fn SuperLoop() void{
            while(true){
                try io.receiveControls(&context , &config);
                try io.receiveSensorFrames(&context, &config);
                try perceptionProcessing(&context)
                try controlUpdate(*mission_context,controller_context, sensor_context);
                try io.publish(&context, &config);

    }


        }

    }
}


pub fn SuperLoop() void {

    while(true){

        try io.receiveControls(&context , &config);
        try io.receiveSensorFrames(&context, &config);
        try perceptionProcessing(&context)
        try controlUpdate(*mission_context,controller_context, sensor_context);

        try io.publish(&context, &config);

    }

}