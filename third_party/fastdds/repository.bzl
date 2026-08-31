"""Expose system Fast DDS and installed ROS 2 interface packages to Bazel."""


def _fastdds_system_impl(ctx):
    ros_distro = ctx.os.environ.get("ROS_DISTRO", "jazzy")
    workspace = ctx.os.environ.get("ROS2_INTERFACES_DIR", "")
    ros_prefix = "/opt/ros/" + ros_distro
    ros_include = ros_prefix + "/include"
    ros_lib = ros_prefix + "/lib"
    if not ctx.path(ros_include).exists:
        fail("ROS 2 include directory not found: " + ros_include)
    if not workspace:
        fail("ROS2_INTERFACES_DIR must point to the ROS 2 workspace root")

    install_dir = workspace + "/install"
    if not ctx.path(install_dir).exists:
        fail("ROS 2 install directory not found: " + install_dir +
             ". Build the required interface packages with colcon first.")

    ctx.symlink(ros_include, "include/ros")
    package_result = ctx.execute([
        "bash", "-c",
        "find '%s' -mindepth 1 -maxdepth 1 -type d -printf '%s\\n' | sort" % (install_dir, "%f"),
    ])
    if package_result.return_code != 0:
        fail("Unable to inspect ROS 2 workspace install directory: " + package_result.stderr)

    workspace_includes = []
    workspace_lib_dirs = []
    workspace_link_libs = []
    for package_name in package_result.stdout.splitlines():
        if not package_name:
            continue
        package_prefix = install_dir + "/" + package_name
        package_include = package_prefix + "/include/" + package_name
        package_lib = package_prefix + "/lib"
        if ctx.path(package_include).exists:
            link_name = "include/workspace/" + package_name
            ctx.symlink(package_include, link_name)
            workspace_includes.append(link_name)
        if ctx.path(package_lib).exists:
            workspace_lib_dirs.append(package_lib)
            libraries = ctx.execute([
                "bash", "-c",
                "find '%s' -maxdepth 1 \\( " % package_lib +
                "-name 'lib*__rosidl_typesupport_fastrtps_cpp.so*' -o " +
                "-name 'lib*__rosidl_generator_c.so*' \\) -printf '%s\\n' | " % "%f" +
                "sed 's/^lib//; s/\\.so.*$//' | sort -u",
            ])
            if libraries.return_code != 0:
                fail("Unable to inspect ROS 2 libraries for " + package_name + ": " + libraries.stderr)
            workspace_link_libs.extend(libraries.stdout.splitlines())

    ros_dirs = ctx.execute([
        "bash", "-c",
        "find '%s' -mindepth 1 -maxdepth 1 -type d -printf '%s\\n' | sort" % (ros_include, "%f"),
    ])
    if ros_dirs.return_code != 0:
        fail("Unable to inspect ROS 2 include directories: " + ros_dirs.stderr)

    includes = ["include/ros/" + name for name in ros_dirs.stdout.splitlines() if name]
    includes.extend(workspace_includes)
    include_lines = "\n".join(['        "%s",' % path for path in includes])

    linkopts = ["-L" + ros_lib, "-Wl,-rpath," + ros_lib]
    for lib_dir in workspace_lib_dirs:
        linkopts.extend(["-L" + lib_dir, "-Wl,-rpath," + lib_dir])
    linkopts.extend(["-l" + name for name in sorted(workspace_link_libs)])
    linkopts.extend(["-lfastrtps", "-lfastcdr", "-lrosidl_runtime_c", "-lrcutils", "-lpthread", "-ldl"])
    linkopt_lines = "\n".join(['        "%s",' % value for value in linkopts])

    ctx.file("BUILD.bazel", """
load("@rules_cc//cc:defs.bzl", "cc_library")
package(default_visibility = ["//visibility:public"])
cc_library(
    name = "fastdds",
    hdrs = glob([
        "include/ros/**/*.h",
        "include/ros/**/*.hpp",
        "include/workspace/**/*.h",
        "include/workspace/**/*.hpp",
    ], allow_empty = True),
    includes = [
{includes}
    ],
    linkopts = [
{linkopts}
    ],
)
""".format(includes = include_lines, linkopts = linkopt_lines))


fastdds_repository = repository_rule(
    implementation = _fastdds_system_impl,
    environ = ["ROS_DISTRO", "ROS2_INTERFACES_DIR"],
    local = True,
)


def _fastdds_extension_impl(module_ctx):
    fastdds_repository(name = "fastdds_system")


fastdds_extension = module_extension(implementation = _fastdds_extension_impl)
