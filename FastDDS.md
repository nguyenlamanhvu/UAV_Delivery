# Fast DDS environment setup

This guide prepares a clean Ubuntu machine to build the optional Fast DDS IPC
interface used by UAV Delivery.

Fast DDS is currently **not connected to `simulation_gui`**. The integration
provides reusable code under `third_party/fastdds` and `ipc_interface` for
`quadrotor_msgs/msg/QuadrotorState`.

## Repository overview

The setup uses two workspaces:

```text
~/thesis_ws/
├── ros2_ws/
│   └── src/ros2_common_interface/
│       └── quadrotor_msgs/msg/QuadrotorState.msg
└── UAV_Delivery/
    ├── third_party/fastdds/
    └── ipc_interface/
```

The workflow has four steps:

1. `colcon build` compiles the ROS 2 interface package.
2. ROS 2 installs the generated IDL at `install/<package>/share/<package>/<subfolder>/<Message>.idl`.
3. `fastdds_idl_library(...)` points Bazel at that installed IDL.
4. `fastddsgen -replace -typeros2` generates the Fast DDS C++ message class,
   field getters and setters, serialization helpers, and `*PubSubTypes` code.

In the current example, that path is:

```text
~/thesis_ws/ros2_ws/install/quadrotor_msgs/share/quadrotor_msgs/msg/QuadrotorState.idl
```

UAV Delivery compiles the generated C++ into the reusable Bazel library
`//ipc_interface:quadrotor_state_msg`.

## 1. Supported environment

The current setup is intended for:

- Ubuntu 24.04
- ROS 2 Jazzy
- Bazel/Bazelisk as required by UAV Delivery
- eProsima Fast DDS supplied by ROS 2

Other ROS distributions can work by changing `ROS_DISTRO`, provided their Fast
DDS API and generated code are compatible.

## 2. Install prerequisites

First install ROS 2 Jazzy using the official ROS 2 Ubuntu installation guide.
Then install the packages needed by this integration:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-fastrtps \
  ros-jazzy-fastcdr \
  python3-colcon-common-extensions \
  fastddsgen
```

Verify the tools and libraries:

```bash
source /opt/ros/jazzy/setup.bash
command -v colcon
command -v fastddsgen
/usr/bin/fastddsgen -version
ls /opt/ros/jazzy/lib/libfastrtps.so
ls /opt/ros/jazzy/lib/libfastcdr.so
```

If `fastddsgen` is not in your shell `PATH`, Bazel still accepts either of
these setups because `third_party/fastdds/defs.bzl` checks them in this order:

1. `FASTDDSGEN_BIN`
2. `/usr/bin/fastddsgen`
3. `$(command -v fastddsgen)`

A portable explicit setup is:

```bash
export FASTDDSGEN_BIN=/usr/bin/fastddsgen
```

## 3. Prepare `ros2_common_interface`

The expected package layout is:

```text
~/thesis_ws/ros2_ws/src/ros2_common_interface/
└── quadrotor_msgs/
    ├── CMakeLists.txt
    ├── package.xml
    └── msg/QuadrotorState.msg
```

Build the message package:

```bash
cd ~/thesis_ws/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select quadrotor_msgs
source install/setup.bash
```

Verify ROS 2 generated the IDL consumed by UAV Delivery:

```bash
test -f \
  ~/thesis_ws/ros2_ws/install/quadrotor_msgs/share/quadrotor_msgs/msg/QuadrotorState.idl \
  && echo "QuadrotorState IDL is ready"
```

If the file is missing, remove only the generated output for this package and
rebuild it:

```bash
cd ~/thesis_ws/ros2_ws
rm -rf build/quadrotor_msgs install/quadrotor_msgs
colcon build --packages-select quadrotor_msgs
source install/setup.bash
```

## 4. Configure the shell environment

Set these variables in every terminal used to build Fast DDS targets:

```bash
source /opt/ros/jazzy/setup.bash
source ~/thesis_ws/ros2_ws/install/setup.bash

export ROS_DISTRO=jazzy
export ROS2_INTERFACES_DIR="$HOME/thesis_ws/ros2_ws"
export FASTDDSGEN_BIN=/usr/bin/fastddsgen
```

`ROS2_INTERFACES_DIR` must point to the ROS 2 workspace root containing
`install/`. Do not point it directly to `src/ros2_common_interface`.

Optionally set the DDS domain shared by publishers and subscribers:

```bash
export ROS_DOMAIN_ID=0
```

To make the environment reusable, add the following to a shell helper such as
`~/thesis_ws/setup_fastdds.sh`:

```bash
#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/thesis_ws/ros2_ws/install/setup.bash"
export ROS_DISTRO=jazzy
export ROS2_INTERFACES_DIR="$HOME/thesis_ws/ros2_ws"
export FASTDDSGEN_BIN=/usr/bin/fastddsgen
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
```

Then load it with:

```bash
source ~/thesis_ws/setup_fastdds.sh
```

## 5. How message selection works

`fastdds_idl_library` in `third_party/fastdds/defs.bzl` selects the installed
IDL with three fields:

- `package_name`: the ROS 2 package under `install/`, for example `quadrotor_msgs`
- `message_name`: the interface basename, for example `QuadrotorState`
- `subfolder`: the installed interface subdirectory, default `msg`

The resolved IDL path is exactly:

```text
$ROS2_INTERFACES_DIR/install/<package_name>/share/<package_name>/<subfolder>/<message_name>.idl
```

Examples:

```starlark
fastdds_idl_library(
    name = "quadrotor_state_msg",
    package_name = "quadrotor_msgs",
    message_name = "QuadrotorState",
)
```

```starlark
fastdds_idl_library(
    name = "my_service_msg",
    package_name = "my_interfaces",
    message_name = "ResetRoute",
    subfolder = "srv",
)
```

```starlark
fastdds_idl_library(
    name = "my_action_msg",
    package_name = "my_interfaces",
    message_name = "DeliverPayload_Goal",
    subfolder = "action",
)
```

Use `subfolder = "msg"` for messages, `"srv"` for services, and `"action"`
for action-generated IDL files.

## 6. Exact code generation workflow

The implementation in `third_party/fastdds/defs.bzl` runs:

```bash
"$fastddsgen_bin" -replace -typeros2 -d "$tmp" "$source"
```

where `$source` is the installed `.idl` file described above.

That means the end-to-end flow is:

```text
quadrotor_msgs/msg/QuadrotorState.msg
  -> colcon build --packages-select quadrotor_msgs
  -> install/quadrotor_msgs/share/quadrotor_msgs/msg/QuadrotorState.idl
  -> fastdds_idl_library(package_name="quadrotor_msgs", message_name="QuadrotorState")
  -> fastddsgen -replace -typeros2
  -> generated C++ headers and sources
  -> QuadrotorState field getters/setters + QuadrotorStatePubSubTypes
  -> linked into //ipc_interface:quadrotor_state_msg
```

`fastddsgen` writes generated `.h`, `.hpp`, `.cxx`, and `.cpp` files, and the
rule copies them into a Bazel-declared output directory before exposing them as
`srcs` and `hdrs` of a `cc_library`.

The generated output includes the message class API used by Fast DDS, such as:

- setters for each field
- getters for each field
- serialization and deserialization helpers
- `QuadrotorStatePubSubTypes` derived from Fast DDS topic type support

Consumers depend on `:quadrotor_state_msg` and include the generated message and PubSub headers when they need a publisher or subscriber.

## 7. Build the UAV Delivery IPC interface

After the ROS 2 package is built and the environment variables are exported,
build the current Fast DDS-enabled Bazel target with:

```bash
cd ~/thesis_ws/UAV_Delivery
source ~/thesis_ws/setup_fastdds.sh  # Or export the variables manually.

bazel build --config=fastdds \
  //ipc_interface:quadrotor_state_msg
```

The equivalent explicit build flag is:

```text
--//third_party/fastdds:use_fastdds=true
```

To build targets without selecting Fast DDS, use:

```bash
bazel build --config=no_fastdds <target>
```

Fast DDS is disabled by default, so existing LCM-only targets do not need the
Fast DDS flag.

## 8. How the Bazel integration works

- `//third_party/fastdds:use_fastdds` controls optional Fast DDS selection.
- `third_party/fastdds/repository.bzl` exposes Fast DDS headers and libraries
  from `/opt/ros/$ROS_DISTRO`.
- `third_party/fastdds/repository.bzl` discovers installed interface packages under `$ROS2_INTERFACES_DIR/install` and exposes their headers and Fast RTPS type-support libraries to Bazel.
- `third_party/fastdds/defs.bzl` resolves the installed IDL from `package_name`, `message_name`, and `subfolder`, then invokes `fastddsgen`.
- `ipc_interface/BUILD.bazel` declares `//ipc_interface:quadrotor_state_msg` with `fastdds_idl_library`.
- No peer IP address is hardcoded. Fast DDS uses normal discovery.

## 9. Troubleshooting

### `ROS2_INTERFACES_DIR must point to the ROS 2 workspace root`

```bash
export ROS2_INTERFACES_DIR="$HOME/thesis_ws/ros2_ws"
```

### `Missing generated ROS 2 IDL`

Build the selected ROS 2 interface package with `colcon` first and confirm the
file under `install/<package>/share/<package>/<subfolder>/`.

### `fastddsgen was not found`

```bash
sudo apt install fastddsgen
export FASTDDSGEN_BIN=/usr/bin/fastddsgen
command -v fastddsgen
```

### Fast DDS headers or libraries are missing

```bash
sudo apt install ros-jazzy-fastrtps ros-jazzy-fastcdr
source /opt/ros/jazzy/setup.bash
```

### Clean regeneration

```bash
cd ~/thesis_ws/ros2_ws
rm -rf build/quadrotor_msgs install/quadrotor_msgs
colcon build --packages-select quadrotor_msgs

cd ~/thesis_ws/UAV_Delivery
bazel clean
bazel build --config=fastdds \
  //ipc_interface:quadrotor_state_msg
```

Only use `bazel clean` when stale generated artifacts are suspected because it
removes the complete Bazel output tree.

## 10. Current scope

Available now:

- optional Fast DDS Bazel configuration
- Fast DDS system dependency under `third_party/fastdds`
- FastDDSGen C++ message and PubSub types for `quadrotor_msgs/QuadrotorState`, including generated field getters and setters
- reusable subscriber under `ipc_interface`

Not wired yet:

- `simulation_gui`
- simulation or controller publishers
- an end-to-end publisher/subscriber executable
