# FastDDS support

This directory ports the useful pieces of `dairlib/tools/workspace/fastdds_system` into the UAV Delivery repo.

## What is here

- `BUILD.bazel`
  - defines the `use_fastdds` boolean build setting
  - exposes `with_fastdds` and `without_fastdds` config settings
- `defs.bzl`
  - provides `fastdds_idl_library`
  - resolves installed ROS 2 IDL files from `ROS2_INTERFACES_DIR/install/...`
  - runs `fastddsgen -replace -typeros2`
  - wraps the generated C++ into a Bazel `cc_library`
- `repository.bzl`
  - provides `fastdds_extension` and the system repository rule
  - discovers ROS and local FastDDS assets from environment instead of hardcoded user paths

## Required environment

Set these at Bazel setup time:

- `ROS_DISTRO`, for example `jazzy`
- `ROS2_INTERFACES_DIR=$HOME/thesis_ws/ros2_ws`
- `FASTDDSGEN_BIN=/usr/bin/fastddsgen` or `fastddsgen` on `PATH`

`ROS2_INTERFACES_DIR` must point at a built ROS 2 workspace root containing `install/`.
The repository rule automatically discovers every installed interface package,
its generated headers, and its Fast RTPS type-support libraries.

`defs.bzl` resolves `fastddsgen` in this order:

1. `FASTDDSGEN_BIN`
2. `/usr/bin/fastddsgen`
3. `command -v fastddsgen`

## Typical MODULE.bazel usage

```starlark
fastdds = use_extension("//third_party/fastdds:repository.bzl", "fastdds_extension")
use_repo(fastdds, "fastdds_system")
```

## Select a ROS 2 interface

`fastdds_idl_library` selects one installed IDL using:

- `package_name`
- `message_name`
- optional `subfolder`, default `"msg"`

The exact source path is:

```text
$ROS2_INTERFACES_DIR/install/<package_name>/share/<package_name>/<subfolder>/<message_name>.idl
```

That means the workflow is always:

```text
<package>/msg-or-srv-or-action/<Name>.*
  -> colcon build
  -> install/<package>/share/<package>/<subfolder>/<Name>.idl
  -> fastdds_idl_library(...)
  -> fastddsgen -replace -typeros2
  -> generated Fast DDS C++ types and *PubSubTypes
```

Declare each required message in the consuming `BUILD.bazel`:

```starlark
load("//third_party/fastdds:defs.bzl", "fastdds_idl_library")

fastdds_idl_library(
    name = "quadrotor_state_msg",
    package_name = "quadrotor_msgs",
    message_name = "QuadrotorState",
)
```

For a service or action interface, set `subfolder` to the installed IDL
subdirectory:

```starlark
fastdds_idl_library(
    name = "reset_route_srv",
    package_name = "my_interfaces",
    message_name = "ResetRoute",
    subfolder = "srv",
)

fastdds_idl_library(
    name = "deliver_payload_goal",
    package_name = "my_interfaces",
    message_name = "DeliverPayload_Goal",
    subfolder = "action",
)
```

## What `fastdds_idl_library` generates

The rule implementation in `defs.bzl` runs:

```bash
"$fastddsgen_bin" -replace -typeros2 -d "$tmp" "$source"
```

for the installed `.idl` file. It copies generated `.h`, `.hpp`, `.cxx`, and
`.cpp` files into a Bazel output directory and exposes them as a `cc_library`
with dependency `@fastdds_system//:fastdds`.

For message definitions, the generated code includes:

- the Fast DDS C++ message class
- field getters and setters
- serialization helpers
- `<MessageName>PubSubTypes`

The current UAV Delivery example is:

```starlark
fastdds_idl_library(
    name = "quadrotor_state_msg",
    package_name = "quadrotor_msgs",
    message_name = "QuadrotorState",
)
```

which produces the generated code consumed by:

```cpp
#include "QuadrotorStatePubSubTypes.h"
```

from any publisher or subscriber that depends on `:quadrotor_state_msg`.

## Notes

- FastDDS is default-off through `//third_party/fastdds:use_fastdds`.
- No peer IPs are baked into this setup.
- The repository rule uses `ROS_DISTRO` and `ROS2_INTERFACES_DIR` for portability.
- The generated-message build target is `bazel build --config=fastdds //ipc_interface:quadrotor_state_msg` after the ROS 2 package has been built with `colcon`.
