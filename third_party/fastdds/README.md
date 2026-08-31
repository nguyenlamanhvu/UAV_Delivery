# FastDDS support

This directory ports the useful pieces of `dairlib/tools/workspace/fastdds_system` into the UAV Delivery repo.

## What is here

- `BUILD.bazel`
  - defines the `use_fastdds` boolean build setting
  - exposes `with_fastdds` and `without_fastdds` config settings
- `defs.bzl`
  - provides `fastdds_idl_library`
  - generates FastDDS C++ sources from ROS 2 IDL under `ROS2_INTERFACES_DIR`
- `repository.bzl`
  - provides `fastdds_extension` and the system repository rule
  - discovers ROS and local FastDDS assets from environment instead of hardcoded user paths

## Required environment

Set these at Bazel setup time:

- `ROS_DISTRO`, for example `jazzy`
- `ROS2_INTERFACES_DIR=$HOME/thesis_ws/ros2_ws`

`ROS2_INTERFACES_DIR` only needs to point at a built ROS 2 workspace root containing `install/`. The repository rule automatically discovers every installed interface package, its generated headers, and its Fast RTPS type-support libraries.

Individual `fastdds_idl_library` declarations select a message with `package_name` and `message_name`. The UAV Delivery example currently selects `quadrotor_msgs/QuadrotorState`.

## Typical MODULE.bazel usage

```starlark
fastdds = use_extension("//third_party/fastdds:repository.bzl", "fastdds_extension")
use_repo(fastdds, "fastdds_system")
```

## Notes

- FastDDS is default-off through `//third_party/fastdds:use_fastdds`.
- No peer IPs are baked into this setup.
- The repository rule uses `ROS_DISTRO` and `ROS2_INTERFACES_DIR` for portability.
