# loadman_ros
Driver for Loadman Load Sensor taking input from an Axiomatic Serial-Eth Device or a ROS-based serial stream

# loadman_driver

Driver for the Loadman scale.
The scale prints its load and total on a serial port, and an Axiomatic AX142100A forwards that serial data over TCP.
The driver reads that serial data either by connecting to the AX142100A itself, or from the `raw_data` topic of `axiomatic_adapter_ros`,
which lets one converter carry both the scale and the robot's CAN bus over its one TCP connection.

## Features

- Decodes the scale's serial print from `source:=tcp`, through `axiomatic_adapter` with the `ax142100a` model, or from `source:=topic`, the `raw_data` topic, a `std_msgs/msg/UInt8MultiArray`.
  Only one client can hold the converter's TCP connection, so use `topic` when something else needs it.
- Publishes `load` and `total` of each print as `std_msgs/msg/Float64`, always in kilograms.
  The scale prints in `LB` or `KG`; both are converted, so the topics never carry pounds.
- Handles prints split across TCP reads and ignores lines it does not recognise.

## Diagnostics

While active, the node publishes a `diagnostic_msgs/msg/DiagnosticStatus` named `diagnostic_name` on `/diagnostics` every `stale_timeout_s / 2`.
It is WARN when no reading arrives within `stale_timeout_s` (2.5 s), counting from activation, and OK otherwise.

## Usage

Connecting to the converter directly:

```bash
ros2 run loadman_driver loadman_driver_node --ros-args -p ip_address:=192.168.1.20 -p port:=4000
```

Reading the serial data from `axiomatic_adapter_ros`, which also bridges the converter's CAN frames:

```bash
ros2 run axiomatic_adapter_ros axiomatic_bridge --ros-args -p ip_address:=192.168.1.20 -p model:=ax142100a
ros2 run loadman_driver loadman_driver_node --ros-args -p source:=topic
```

Both are lifecycle nodes, and the bridge must be active before the driver.
With `source:=tcp`, configure connects to the AX142100A and activate starts reading.
With `topic`, activate starts the subscription.
See `nodl/loadman_driver_node.nodl.yaml` for its parameters and topics.
