# Optional FastDDS slice

This directory contains a small FastDDS interoperability slice for the UAV
Delivery project. It is optional and intentionally isolated from the default
LCM-only workflow.

## ROS 2 interface contract

The slice targets the ROS 2 workspace:

`/home/vunguyen/thesis_ws/ros2_ws/src/ros2_common_interface`

and specifically the message package and topic:

- Message: `quadrotor_msgs/msg/QuadrotorState`
- ROS 2 topic: `/quadrotor_state`
- DDS topic: `rt/quadrotor_state`
- DDS type: `quadrotor_msgs::msg::dds_::QuadrotorState_`

## Setup expectation

Before configuring or building any FastDDS target, export:

```bash
export ROS2_INTERFACES_DIR=/home/vunguyen/thesis_ws/ros2_ws
```

`ROS2_INTERFACES_DIR` must point at the ROS 2 workspace root, not the package
folder. That workspace is expected to contain generated install artifacts for
`quadrotor_msgs` under `install/quadrotor_msgs/`.

## Status

The source wrappers here are kept lightweight and transport-scoped. A follow-up
is still needed to wire ROS 2 generated headers and typesupport libraries into
Bazel without machine-local absolute include or link paths.
