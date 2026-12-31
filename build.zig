const std = @import("std");

pub fn build(b: *std.Build) !void {
    const target = b.standardTargetOptions(.{});

    const optimize = b.standardOptimizeOption(.{});

    const exe = b.addExecutable(.{
        .name = "src_3",
        .root_module = b.createModule(.{
            .root_source_file = b.path("src/main.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{},
        }),
    });

    const replay = b.option(bool, "replay", "Run the replay runtime (disables the simulator)") orelse false;
    const simulator_requested = b.option(bool, "simulator", "Compile the native Zig/MuJoCo simulator") orelse true;
    const simulator = simulator_requested and !replay;
    const peers = b.option(bool, "peers", "Compile UDP peer endpoints") orelse false;
    const zed_camera = b.option(bool, "zed-camera", "Enable ZED 2i V4L2 capture backend (no ZED SDK)") orelse false;
    const zed_x_nano = b.option(bool, "zed-x-nano", "Enable ZED X Nano dual V4L2 + SPSC IMU capture (no ZED SDK)") orelse false;
    if (zed_camera and zed_x_nano) @panic("use either -Dzed-camera or -Dzed-x-nano, not both");
    const v4l2_capture = zed_camera or zed_x_nano;
    const nn = b.option(bool, "nn", "Link tinygrad-exported detection and stereo C networks") orelse false;
    const sim_realtime = b.option(bool, "sim-realtime", "Pace simulation to wall-clock time") orelse false;
    const gui = b.option(bool, "gui", "Open the embedded visualizer window (-Dsimulator)") orelse false;
    const visualizer_host = b.option([]const u8, "visualizer-host", "IP of the remote visualizer UDP peer") orelse null;
    const build_options = b.addOptions();
    build_options.addOption(bool, "simulator", simulator);
    build_options.addOption(bool, "replay", replay);
    build_options.addOption(bool, "mcu", false);
    build_options.addOption(bool, "peers", peers);
    build_options.addOption(bool, "zed_camera", zed_camera);
    build_options.addOption(bool, "zed_x_nano", zed_x_nano);
    build_options.addOption(bool, "nn", nn);
    build_options.addOption(bool, "sim_realtime", sim_realtime);
    build_options.addOption(bool, "gui", gui);
    build_options.addOption(?[]const u8, "visualizer_host", visualizer_host);
    exe.root_module.addOptions("build_options", build_options);
    if (v4l2_capture) {
        exe.root_module.link_libc = true;
        const v4l2_c = b.addTranslateC(.{
            .root_source_file = b.path("src/linux/camera/v4l2.h"),
            .target = target,
            .optimize = optimize,
            .link_libc = true,
        });
        exe.root_module.addImport("v4l2_c", v4l2_c.createModule());
    }
    var mujoco_build_step: ?*std.Build.Step = null;
    if (simulator) {
        const cmake_configure = b.addSystemCommand(&.{
            "cmake",
            "-S",
            "vendor/mujoco",
            "-B",
            "vendor/mujoco/build",
            "-DMUJOCO_BUILD_EXAMPLES=OFF",
            "-DMUJOCO_BUILD_SIMULATE=OFF",
            "-DMUJOCO_BUILD_STUDIO=OFF",
            "-DMUJOCO_BUILD_TESTS=OFF",
            "-DMUJOCO_TEST_PYTHON_UTIL=OFF",
        });
        const host_os = b.graph.host.result.os.tag;
        if (host_os == .windows) {
            cmake_configure.addArgs(&.{
                "-G",
                "Ninja",
                "-DCMAKE_TOOLCHAIN_FILE=cmake/zig-gnu-windows.cmake",
                "-DCMAKE_BUILD_TYPE=Debug",
                "-DCMAKE_CXX_FLAGS=-Wno-error=format",
            });
        }
        const cmake_build = b.addSystemCommand(&.{
            "cmake",
            "--build",
            "vendor/mujoco/build",
            "--target",
            "mujoco",
            "--parallel",
        });
        cmake_build.step.dependOn(&cmake_configure.step);
        mujoco_build_step = &cmake_build.step;

        const headers = b.path("vendor/mujoco/include");
        const mujoco_c = b.addTranslateC(.{
            .root_source_file = b.path("vendor/mujoco/include/mujoco/mujoco.h"),
            .target = target,
            .optimize = optimize,
        });
        mujoco_c.addIncludePath(headers);
        const mujoco_module = mujoco_c.createModule();
        exe.root_module.addImport("mujoco_c", mujoco_module);
        if (host_os == .windows) {
            const import_lib = b.path("vendor/mujoco/build/lib/libmujoco.dll.a");
            exe.root_module.addObjectFile(import_lib);
            const dll = b.path("vendor/mujoco/build/bin/libmujoco.dll");
            const install_dll = b.addInstallFileWithDir(dll, .bin, "libmujoco.dll");
            install_dll.step.dependOn(mujoco_build_step.?);
            b.getInstallStep().dependOn(&install_dll.step);
        } else {
            const library = b.path("vendor/mujoco/build/lib/libmujoco.so");
            exe.root_module.addObjectFile(library);
            exe.root_module.addRPath(library.dirname());
            exe.root_module.addRPathSpecial("$ORIGIN/../../vendor/mujoco/build/lib");
        }
        exe.step.dependOn(mujoco_build_step.?);
    }

    exe.root_module.link_libc = true;
    exe.root_module.addIncludePath(b.path("include"));
    b.installArtifact(exe);
    const raylib_dep = b.dependency("raylib_zig", .{
        .target = target,
        .optimize = optimize,
    });
    const raylib = raylib_dep.module("raylib");
    const raylib_artifact = raylib_dep.artifact("raylib");
    if (simulator) {
        exe.root_module.addImport("raylib", raylib);
        exe.root_module.linkLibrary(raylib_artifact);
    }
    const viewer_gstreamer = b.option(bool, "viewer-gstreamer", "Enable the GStreamer RTP relay test") orelse false;
    const run_step = b.step("run", "Run the app");
    const run_cmd = b.addRunArtifact(exe);
    run_step.dependOn(&run_cmd.step);

    run_cmd.step.dependOn(b.getInstallStep());

    run_cmd.addPassthruArgs();

    const test_module = b.createModule(.{
        .root_source_file = b.path("src/main.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
    });
    test_module.addIncludePath(b.path("include"));
    for (exe.root_module.import_table.keys(), exe.root_module.import_table.values()) |name, module| test_module.addImport(name, module);
    for (exe.root_module.link_objects.items) |object| if (object == .static_path) try test_module.link_objects.append(b.allocator, object);
    for (exe.root_module.rpaths.items) |path| try test_module.rpaths.append(b.allocator, path);
    const exe_tests = b.addTest(.{ .root_module = test_module });
    if (mujoco_build_step) |step| exe_tests.step.dependOn(step);

    const run_exe_tests = b.addRunArtifact(exe_tests);

    // Independent test suites run in parallel.
    const test_step = b.step("test", "Run tests");
    test_step.dependOn(&run_exe_tests.step);

    const protocol_tests = b.addTest(.{ .root_module = b.createModule(.{
        .root_source_file = b.path("src/protocol.zig"),
        .target = target,
        .optimize = optimize,
    }) });
    const run_protocol_tests = b.addRunArtifact(protocol_tests);
    test_step.dependOn(&run_protocol_tests.step);

    const runtime_module = b.createModule(.{
        .root_source_file = b.path("src/runtime.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
    });
    runtime_module.addOptions("build_options", build_options);
    runtime_module.addIncludePath(b.path("include"));
    if (exe.root_module.import_table.get("v4l2_c")) |v4l2_module| runtime_module.addImport("v4l2_c", v4l2_module);
    if (simulator) {
        if (exe.root_module.import_table.get("mujoco_c")) |mujoco_module| {
            runtime_module.addImport("mujoco_c", mujoco_module);
            for (exe.root_module.link_objects.items) |object| {
                if (object == .static_path) try runtime_module.link_objects.append(b.allocator, object);
            }
            for (exe.root_module.rpaths.items) |path| try runtime_module.rpaths.append(b.allocator, path);
        }
        runtime_module.addImport("raylib", raylib);
        runtime_module.linkLibrary(raylib_artifact);
    }
    const runtimev2_test_mod = b.createModule(.{
        .root_source_file = b.path("tests/runtimev2_test.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
    });
    runtimev2_test_mod.addImport("runtime", runtime_module);
    runtimev2_test_mod.addImport("build_options", runtime_module.import_table.get("build_options").?);
    const runtimev2_tests = b.addTest(.{ .root_module = runtimev2_test_mod });
    if (mujoco_build_step) |step| runtimev2_tests.step.dependOn(step);
    const run_runtimev2_tests = b.addRunArtifact(runtimev2_tests);
    test_step.dependOn(&run_runtimev2_tests.step);
    const runtimev2_test_step = b.step("runtimev2-test", "Compile and run runtime v2 module smoke test");
    runtimev2_test_step.dependOn(&run_runtimev2_tests.step);

    if (viewer_gstreamer) {
        const rtp_test_mod = b.createModule(.{
            .target = target,
            .optimize = optimize,
            .link_libc = true,
            .link_libcpp = true,
        });
        for ([_][]const u8{ "tests/rtp_stream_test.cpp", "tools/viewer/video_gstreamer.cpp", "tools/viewer/rtp_relay.cpp" }) |path| {
            rtp_test_mod.addCSourceFile(.{ .file = b.path(path), .flags = &.{ "-std=c++17", "-Wall", "-Wextra", "-Werror" } });
        }
        rtp_test_mod.linkSystemLibrary("gstreamer-app-1.0", .{ .use_pkg_config = .force });
        rtp_test_mod.linkSystemLibrary("gstreamer-video-1.0", .{ .use_pkg_config = .force });
        const rtp_tests = b.addExecutable(.{ .name = "rtp_stream_test", .root_module = rtp_test_mod });
        const run_rtp_tests = b.addRunArtifact(rtp_tests);
        test_step.dependOn(&run_rtp_tests.step);
    }

    const proteus_target = b.resolveTargetQuery(.{
        .cpu_arch = .avr,
        .cpu_model = .{ .explicit = &std.Target.avr.cpu.atmega328p },
        .os_tag = .freestanding,
        .abi = .none,
    });
    const proteus_options = b.addOptions();
    proteus_options.addOption(bool, "simulator", false);
    proteus_options.addOption(bool, "replay", false);
    proteus_options.addOption(bool, "mcu", true);
    const proteus_obj = b.addObject(.{
        .name = "proteus",
        .use_llvm = true,
        .root_module = b.createModule(.{
            .root_source_file = b.path("src/main.zig"),
            .target = proteus_target,
            .optimize = .ReleaseSmall,
            .single_threaded = true,
            .link_libc = false,
            .error_tracing = false,
            .pic = false,
        }),
    });
    proteus_obj.root_module.addOptions("build_options", proteus_options);
    const proteus_link = b.addSystemCommand(&.{ "avr-gcc", "-mmcu=atmega328p", "-Os" });
    proteus_link.addFileArg(proteus_obj.getEmittedBin());
    proteus_link.addArg("-o");
    const proteus_elf = proteus_link.addOutputFileArg("proteus.elf");
    const proteus_hex_cmd = b.addSystemCommand(&.{ "avr-objcopy", "-O", "ihex" });
    proteus_hex_cmd.addFileArg(proteus_elf);
    const proteus_hex = proteus_hex_cmd.addOutputFileArg("proteus.hex");
    const install_proteus_elf = b.addInstallBinFile(proteus_elf, "proteus.elf");
    const install_proteus_hex = b.addInstallBinFile(proteus_hex, "proteus.hex");
    const proteus_step = b.step("proteus", "Build the Proteus ATmega328P Zig firmware");
    proteus_step.dependOn(&install_proteus_elf.step);
    proteus_step.dependOn(&install_proteus_hex.step);

    const replay_options = b.addOptions();
    replay_options.addOption(bool, "simulator", false);
    replay_options.addOption(bool, "replay", true);
    replay_options.addOption(bool, "mcu", false);
    replay_options.addOption(bool, "peers", peers);
    replay_options.addOption(bool, "zed_camera", zed_camera);
    replay_options.addOption(bool, "zed_x_nano", zed_x_nano);
    replay_options.addOption(bool, "nn", nn);
    replay_options.addOption(bool, "sim_realtime", sim_realtime);
    replay_options.addOption(bool, "gui", gui);
    replay_options.addOption(?[]const u8, "visualizer_host", visualizer_host);
    const replay_exe = b.addExecutable(.{
        .name = "replay",
        .root_module = b.createModule(.{
            .root_source_file = b.path("src/main.zig"),
            .target = target,
            .optimize = optimize,
        }),
    });
    replay_exe.root_module.addOptions("build_options", replay_options);
    replay_exe.root_module.link_libc = true;
    const replay_step = b.step("replay", "Build the replay runtime (playback not implemented yet)");
    const install_replay = b.addInstallArtifact(replay_exe, .{});
    replay_step.dependOn(&install_replay.step);

    if (nn) {
        exe.root_module.addCSourceFile(.{
            .file = b.path("vendor/nn/yolo_shim.c"),
            .flags = &.{"-O2"},
        });
        exe.root_module.addCSourceFile(.{
            .file = b.path("vendor/nn/yolo.c"),
            .flags = &.{"-O3"},
        });
        exe.root_module.addCSourceFile(.{
            .file = b.path("vendor/nn/stereo_shim.c"),
            .flags = &.{"-O2"},
        });
        exe.root_module.addCSourceFile(.{
            .file = b.path("vendor/nn/stereo.c"),
            .flags = &.{"-O3"},
        });
        exe.root_module.link_libc = true;
    }
}
