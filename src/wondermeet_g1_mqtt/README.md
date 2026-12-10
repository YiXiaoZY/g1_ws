# wondermeet_g1_mqtt

ROS2 Humble / C++17 standalone package. Identical sources run on the platform
computer (x86_64) and G1 onboard computer (aarch64).

- `g1_mqtt_node`: subscribes to G1 LowState / BmsState / SportModeState; publishes signed telemetry.
- `mqtt_receiver_node`: subscribes to MQTT; emits JSON lines over stdout to its
  supervising WonderMeet backend. It has no database or HTTP credentials.

## Build

Install `libmosquitto-dev nlohmann-json3-dev libssl-dev`, source ROS2 and the
Unitree workspace that provides `unitree_hg`, then use this repository's
bridge/ros2_ws workspace (including both packages in src/). From that workspace run:

```bash
bash build.sh
source install/setup.bash
```

## Robot

Put the same 32+ character shared secret as the backend in
`~/.config/wondermeet/bridge_token`, permissions `600`. Do not commit this file.
Alternatively export `WONDERMEET_BRIDGE_TOKEN`.

```bash
ros2 launch wondermeet_g1_mqtt g1_mqtt.launch.py
# Or use an external YAML:
ros2 launch wondermeet_g1_mqtt g1_mqtt.launch.py config:=/absolute/path/g1.yaml
```

Parameters are documented by their names in `config/g1.yaml`. Topic identity
must match a registered real G1 in WonderMeet. The default interval is one
second, QoS 1, retain=false. A frozen tick / stale LowState stops publication;
stale BMS data yields a null battery value. SportModeState expires independently
after 3 seconds. The backend maps fsm_id/fsm_mode to official controller labels;
mode_machine is hardware configuration, never operating state.
Health/fault decoding remains unknown until diagnostics are implemented. No robot command publisher is
created. Each physical robot must have its own isolated DDS state source.

## Platform receiver

WonderMeet's `bash start.sh` supervises this executable when configured with
`WONDERMEET_MQTT_TRANSPORT=cpp_ros2`. Standalone transport diagnostic:

```bash
ros2 run wondermeet_g1_mqtt mqtt_receiver_node --ros-args \
  -p mqtt_host:=192.168.1.113 -p mqtt_port:=1883
```

This prints transport events / signed payloads, not database updates. The
FastAPI parent validates and stores messages; run the full platform for ingestion.

## Wire format

MQTT topic: `wondermeet/robot/<device_number>/state`. Outer JSON has `payload`
(UTF-8 serialized JSON string) and `signature` (lowercase hex HMAC-SHA256 over
exact payload bytes). Inner JSON uses `schema=wondermeet.g1.v1`, `brand=unitree`,
`model=G1`, `device_number`, and `state`. Do not reserialize before verification.
The key is never sent. HMAC authenticates telemetry; Broker authentication and
TLS are separate configurations.

## G1 SportModeState compatibility (2026-11-17)

This repository includes a unitree_hg overlay under ../unitree_hg, copied from
the locally installed Unitree ROS2 message package. It adds only the four-field
SportModeState.msg documented in the official G1 sport_services_interface.
Build the workspace with bridge/ros2_ws/build.sh and source its install/setup.bash
on both hosts; do not overwrite the robot's vendor workspace. The default topic
is /sportmodestate. The robot also advertises /lf/sportmodestate under two types;
avoid that ambiguous topic. If the vendor package changes, compare every original
message layout before updating this overlay. Use the complete src tree, not just
the wondermeet_g1_mqtt directory, when deploying to an older vendor installation.

See ../../../../docs/g1-diagnostics-plan.md for definitions and diagnostic phases.
