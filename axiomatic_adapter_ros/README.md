# axiomatic_adapter_ros

A ROS 2 lifecycle node around `axiomatic_adapter`'s `AxiomaticSocketcanBridge`.
It bridges an Axiomatic Ethernet to CAN converter to a SocketCAN interface, and publishes the serial data the converter forwards.
Use it in place of the `axiomatic_socketcan_bridge` executable when something else on the robot, such as a scale on the converter's serial port, also needs that data.
The converter has one TCP connection, so only one process can own it.

## Features

- Bridges CAN frames in both directions between the converter and `can_interface`.
- Publishes the raw serial data of each TCP read on `raw_data`, as `std_msgs/msg/UInt8MultiArray`.
  A read can split a serial message anywhere, so a consumer reassembles messages itself.
- Raw data never goes on the CAN bus, and only models that forward serial data, such as `ax142100a`, produce it.
  With another model, such as the default `ax140900`, the node logs a warning when it configures and does not create `raw_data`.

## Usage

```bash
ros2 launch axiomatic_adapter_ros axiomatic_bridge_launch.yaml \
    can_interface:=vcan0 ip_address:=10.236.5.34 port:=4000 model:=ax142100a
```

Launch arguments are `can_interface` (`vcan0`), `ip_address` (`192.168.0.34`), `port` (`4000`), `model` (`ax140900`), `tcp_nodelay` (`true`) and `autostart` (`true`).
A launch file cannot handle lifecycle events, so `autostart` runs a `nav2_lifecycle_manager` that configures and activates the node.
With `autostart:=false` the caller makes the transitions.
Without the launch file, the node is `ros2 run axiomatic_adapter_ros axiomatic_bridge`, a lifecycle node with the same parameters.
Configure opens the SocketCAN interface and connects to the converter, and activate starts the reception threads.
