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


The ROS 2 workspace generates and installs the C++ message headers plus Fast RTPS type-support library. UAV Delivery exposes those installed artifacts to Bazel and builds a reusable Fast DDS subscriber library.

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
  python3-colcon-common-extensions
```

Verify the tools and libraries:

```bash
source /opt/ros/jazzy/setup.bash
command -v colcon
ls /opt/ros/jazzy/lib/libfastrtps.so
ls /opt/ros/jazzy/lib/libfastcdr.so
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
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
```

Then load it with:

```bash
source ~/thesis_ws/setup_fastdds.sh
```

## 5. Build the UAV Delivery IPC interface

```bash
cd ~/thesis_ws/UAV_Delivery
source ~/thesis_ws/setup_fastdds.sh  # Or export the variables manually.

bazel build --config=fastdds \
  //ipc_interface:quadrotor_state_subscriber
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

## 6. How the Bazel integration works

- `//third_party/fastdds:use_fastdds` controls optional Fast DDS selection.
- `third_party/fastdds/repository.bzl` exposes Fast DDS headers and libraries
  from `/opt/ros/$ROS_DISTRO`.
- `third_party/fastdds/repository.bzl` discovers installed interface packages under `$ROS2_INTERFACES_DIR/install` and exposes their headers and Fast RTPS type-support libraries to Bazel.
- `ipc_interface/BUILD.bazel` builds `//ipc_interface:quadrotor_state_subscriber` against the installed ROS 2 message type support.
- No peer IP address is hardcoded. Fast DDS uses normal discovery.

## 7. Troubleshooting

### `ROS2_INTERFACES_DIR must point to the ROS 2 workspace root`

```bash
export ROS2_INTERFACES_DIR="$HOME/thesis_ws/ros2_ws"
```

### `Missing generated ROS 2 IDL`

Build `quadrotor_msgs` first and confirm the file under
`install/quadrotor_msgs/share/quadrotor_msgs/msg/`.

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
  //ipc_interface:quadrotor_state_subscriber
```

Only use `bazel clean` when stale generated artifacts are suspected because it
removes the complete Bazel output tree.

## 8. Current scope

Available now:

- optional Fast DDS Bazel configuration
- Fast DDS system dependency under `third_party/fastdds`
- installed ROS 2 `quadrotor_msgs/QuadrotorState` Fast RTPS type support
- reusable subscriber under `ipc_interface`

Not wired yet:

- `simulation_gui`
- simulation or controller publishers
- an end-to-end publisher/subscriber executable
