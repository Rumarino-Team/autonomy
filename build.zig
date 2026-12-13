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

    const simulator = b.option(bool, "simulator", "Compile the native Zig/MuJoCo simulator") orelse false;
    const peers = b.option(bool, "peers", "Compile UDP peer endpoints") orelse false;
    const zed_camera = b.option(bool, "zed-camera", "Enable ZED V4L2 capture backend (no ZED SDK)") orelse false;
    const nn = b.option(bool, "nn", "Link tinygrad-exported detection and stereo C networks") orelse false;
    const build_options = b.addOptions();
    build_options.addOption(bool, "simulator", simulator);
    build_options.addOption(bool, "peers", peers);
    build_options.addOption(bool, "zed_camera", zed_camera);
    build_options.addOption(bool, "nn", nn);
    exe.root_module.addOptions("build_options", build_options);
    if (zed_camera) {
        exe.root_module.link_libc = true;
        const v4l2_c = b.addTranslateC(.{
            .root_source_file = b.path("src/sensors/v4l2.h"),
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
    const viewer_options = b.addOptions();
    viewer_options.addOption(bool, "simulator", false);
    viewer_options.addOption(bool, "peers", true);
    const viewer_mod = b.createModule(.{
        .root_source_file = b.path("src/viewer.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
        .imports = &.{.{ .name = "raylib", .module = raylib }},
    });
    viewer_mod.addOptions("build_options", viewer_options);
    const viewer = b.addExecutable(.{
        .name = "viewer",
        .root_module = viewer_mod,
    });
    viewer.root_module.linkLibrary(raylib_artifact);
    const install_viewer = b.addInstallArtifact(viewer, .{});
    const viewer_step = b.step("viewer", "Build the laptop endpoint viewer");
    viewer_step.dependOn(&install_viewer.step);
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

    const firmware_tests = b.addExecutable(.{
        .name = "firmware_test",
        .root_module = b.createModule(.{ .target = target, .optimize = optimize, .link_libc = true, .link_libcpp = true }),
    });
    firmware_tests.root_module.addIncludePath(b.path("tests/firmware_stubs"));
    firmware_tests.root_module.addCSourceFile(.{ .file = b.path("tests/firmware_test.cpp"), .flags = &.{ "-std=c++17", "-Wall", "-Wextra", "-Werror" } });
    const run_firmware_tests = b.addRunArtifact(firmware_tests);
    test_step.dependOn(&run_firmware_tests.step);

    const runtimev2_module = b.createModule(.{
        .root_source_file = b.path("src/runtimev2.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
    });
    runtimev2_module.addOptions("build_options", build_options);
    runtimev2_module.addIncludePath(b.path("include"));
    if (exe.root_module.import_table.get("v4l2_c")) |v4l2_module| runtimev2_module.addImport("v4l2_c", v4l2_module);
    if (simulator) {
        if (exe.root_module.import_table.get("mujoco_c")) |mujoco_module| {
            runtimev2_module.addImport("mujoco_c", mujoco_module);
            for (exe.root_module.link_objects.items) |object| {
                if (object == .static_path) try runtimev2_module.link_objects.append(b.allocator, object);
            }
            for (exe.root_module.rpaths.items) |path| try runtimev2_module.rpaths.append(b.allocator, path);
        }
    }
    const runtimev2_test_mod = b.createModule(.{
        .root_source_file = b.path("tests/runtimev2_test.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
    });
    runtimev2_test_mod.addImport("runtimev2", runtimev2_module);
    runtimev2_test_mod.addImport("build_options", runtimev2_module.import_table.get("build_options").?);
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

    const arduino_cli = b.option([]const u8, "arduino-cli", "Arduino CLI executable") orelse "arduino-cli";
    const arduino_fqbn = b.option([]const u8, "arduino-fqbn", "Arduino board FQBN") orelse "arduino:avr:uno";
    const arduino_compile = b.addSystemCommand(&.{ arduino_cli, "compile", "--fqbn", arduino_fqbn });
    arduino_compile.addDirectoryArg(b.path("arduino/sketches/Proteus"));
    // Incremental watch for Arduino sketch edits (API varies by Zig version).
    if (@hasDecl(std.Build.Step, "addDirectoryWatchInput")) {
        _ = try arduino_compile.step.addDirectoryWatchInput(b.path("arduino/sketches/Proteus"));
    }

    const arduino_step = b.step("arduino", "Compile the Proteus Arduino sketch");
    arduino_step.dependOn(&arduino_compile.step);

    const proteus_target = b.resolveTargetQuery(.{
        .cpu_arch = .avr,
        .cpu_model = .{ .explicit = &std.Target.avr.cpu.atmega328p },
        .os_tag = .freestanding,
        .abi = .none,
    });
    const proteus_obj = b.addObject(.{
        .name = "proteus",
        .use_llvm = true,
        .root_module = b.createModule(.{
            .root_source_file = b.path("arduino/sketches/Proteus/Proteus.zig"),
            .target = proteus_target,
            .optimize = .ReleaseSmall,
            .single_threaded = true,
            .link_libc = false,
            .error_tracing = false,
            .pic = false,
        }),
    });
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
