# g1_ws: robot-side workspace for the Unitree G1

English | [简体中文](README.zh-CN.md)

Robot-side ROS2 workspace that connects the Unitree G1 humanoid robot to the [WonderMeet](https://github.com/YiXiaoZY/wondermeet) control platform.
**Upstream**, it reports signed telemetry over MQTT. **Downstream**, it executes motion and state commands from the platform through Unitree SDK2.

- Environment: ROS2 Humble · C++17 · Unitree SDK2 · Mosquitto · OpenSSL
- The same source builds and runs on both the platform computer (x86_64) and the G1 onboard computer (aarch64)

## Architecture

```text
                         MQTT (HMAC-SHA256 signed)
  WonderMeet platform  <───────────────────────────>  G1 onboard computer
                                                     │
   wondermeet/robot/<number>/state     <── g1_mqtt_node <── /lowstate, /lf/bmsstate, /sportmodestate
   wondermeet/robot/<number>/control   ──> g1_control_node ──> Unitree SDK2 LocoClient ──> G1
   wondermeet/robot/<number>/control/ack <──┘
```

## Packages

| Package | Purpose |
|---|---|
| `wondermeet_g1_mqtt` | `g1_mqtt_node`: subscribes to the G1's LowState, battery (BMS) and motion state, and publishes signed telemetry once per second. When data is stale, it stops reporting or sets the battery level to null. `mqtt_receiver_node`: platform-side receiver that passes signed messages to the backend for verification and storage |
| `wondermeet_g1_control` | Control node: receives platform commands and calls SDK2 to execute `move` (forward / backward, left / right, rotate), `state` (damping, stand up, squat, zero torque) and `stop` |
| `unitree_hg` | Compatibility overlay for Unitree's official message package. It only adds `SportModeState.msg` as defined in the official documentation and does not change the vendor's existing messages |

## Control channel safety

The control node drives a real robot directly, so it has several layers of protection:

- **Signature check**: every command is verified with HMAC-SHA256; the key is never sent over the network
- **Session and sequence number**: commands must carry a `session_id` and an increasing `sequence`; expired or replayed commands are rejected (`stale_sequence`)
- **Motion watchdog**: if no new move heartbeat arrives within `move_watchdog` (0.5 s by default), `StopMove` is called automatically
- **Emergency stop on disconnect**: an emergency stop is executed as soon as the MQTT connection drops
- **stop has priority**: stop can interrupt other queued actions, and a stop is always executed before a state change
- **Every command is acknowledged**: results are published to `.../control/ack`, so the platform sees success, failure and the reason for failure
- **Parameter validation**: speeds must be positive and the watchdog must be between 0.2 and 2.0 s; the node refuses to start with invalid settings

## Build

Dependencies: `libmosquitto-dev`, `nlohmann-json3-dev`, `libssl-dev`, plus installed copies of `unitree_ros2` and `unitree_sdk2`.

```bash
bash build.sh        # reads ~/unitree_ros2/setup.sh by default; override with UNITREE_ROS_SETUP
source install/setup.bash
```

## Run

First prepare the shared key (it must match the platform backend, be at least 32 characters long, and **never be committed to the repository**):

```bash
mkdir -p ~/.config/wondermeet
# Write the key to the file below, or export the environment variable WONDERMEET_BRIDGE_TOKEN
chmod 600 ~/.config/wondermeet/bridge_token
```

Then adjust the device number, MQTT address, network interface and speed parameters in `src/*/config/g1.yaml` as needed, and start:

```bash
bash start.sh        # starts telemetry and control together; if either exits, both stop. Uses a single-instance lock
```

### Start on boot (systemd)

```bash
sudo cp wondermeet-g1.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now wondermeet-g1
journalctl -u wondermeet-g1 -f      # view logs
```

The service restarts automatically 5 seconds after an abnormal exit.

## Main parameters (`wondermeet_g1_control/config/g1.yaml`)

| Parameter | Default | Description |
|---|---|---|
| `device_number` | `G1-001` | Must match the device number registered on the platform |
| `network_interface` | `eth0` | Network interface that connects the onboard computer to the robot's DDS |
| `forward_speed` / `lateral_speed` / `yaw_speed` | 0.5 / 0.2 / 0.5 | Forward / backward and lateral speed (m/s), and rotation speed (rad/s) |
| `move_watchdog` | 0.5 s | Stops automatically when no heartbeat arrives in time |
| `velocity_duration` | 0.25 s | How long each velocity command stays valid at the low level |
| `rpc_timeout` | 1.0 s | SDK RPC call timeout |

## Caution

- For the first run on a real robot, keep people clear of the area and the physical emergency stop within reach
- Each robot needs its own DDS state source; do not subscribe to `/lf/sportmodestate`, whose type is ambiguous
- When upgrading Unitree's message package, compare the message definitions one by one first; do not simply overwrite `unitree_hg`
