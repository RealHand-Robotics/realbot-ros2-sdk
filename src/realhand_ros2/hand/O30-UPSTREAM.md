# O30 ROS 2 integration

The joint order, raw ROS `float64` command conversion and raw state representation
follow the [Linkerbot Hand ROS 2 SDK](https://github.com/linker-bot/linkerbot-hand-ros2-sdk/tree/e4b11888161ecf017c90f8a23d5090254e51b248).
The adapter uses the RealHand Python SDK for the O30 protocol, with the existing
`realhand_ros2` package, launch files and topics.
