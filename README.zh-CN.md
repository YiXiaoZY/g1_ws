# g1_ws：宇树 G1 机器人端接入工作空间

[English](README.md) | 简体中文

把宇树 G1 人形机器人接入 [WonderMeet](https://github.com/YiXiaoZY/wondermeet) 总控平台的机器人端 ROS2 工作空间：
**向上**以 MQTT 上报带签名的遥测，**向下**通过 Unitree SDK2 执行平台下发的运动和状态指令。

- 环境：ROS2 Humble · C++17 · Unitree SDK2 · Mosquitto · OpenSSL
- 同一份源码可在平台电脑（x86_64）和 G1 机载电脑（aarch64）上编译运行

## 系统结构

```text
                         MQTT（HMAC-SHA256 签名）
  WonderMeet 平台  <───────────────────────────────>  G1 机载电脑
                                                     │
   wondermeet/robot/<编号>/state     <── g1_mqtt_node <── /lowstate、/lf/bmsstate、/sportmodestate
   wondermeet/robot/<编号>/control   ──> g1_control_node ──> Unitree SDK2 LocoClient ──> G1
   wondermeet/robot/<编号>/control/ack <──┘
```

## 功能包

| 包 | 作用 |
|---|---|
| `wondermeet_g1_mqtt` | `g1_mqtt_node`：订阅 G1 的 LowState、电池（BMS）、运动状态，每秒上报一次签名遥测；数据过期时停止上报或将电量置空。`mqtt_receiver_node`：平台侧接收器，把签名消息交给平台后端校验入库 |
| `wondermeet_g1_control` | 控制节点：接收平台指令，调用 SDK2 执行 `move`（前后、左右、旋转）、`state`（阻尼、站起、蹲起、零力矩）、`stop` |
| `unitree_hg` | 宇树官方消息包的兼容覆盖层，仅新增官方文档定义的 `SportModeState.msg`，不改动厂商原有消息 |

## 控制通道的安全设计

控制节点直接驱动真实机器人，因此做了多层保护：

- **签名校验**：每条指令都校验 HMAC-SHA256 签名，密钥不在网络上传输
- **会话与序列号**：指令必须带 `session_id` 和递增的 `sequence`，过期或重放的指令直接拒绝（`stale_sequence`）
- **运动看门狗**：超过 `move_watchdog`（默认 0.5 秒）没收到新的 move 心跳，自动 `StopMove`
- **断线急停**：MQTT 连接断开时立即执行急停
- **stop 优先**：stop 指令可以打断队列中的其他动作；切换状态前先执行一次停止
- **每条指令都有回执**：结果发布到 `.../control/ack`，平台可以看到成功、失败和失败原因
- **参数校验**：速度必须为正，看门狗时间限制在 0.2–2.0 秒，非法配置直接拒绝启动

## 编译

依赖：`libmosquitto-dev`、`nlohmann-json3-dev`、`libssl-dev`，以及已安装的 `unitree_ros2` 和 `unitree_sdk2`。

```bash
bash build.sh        # 默认读取 ~/unitree_ros2/setup.sh，可用 UNITREE_ROS_SETUP 指定
source install/setup.bash
```

## 运行

先准备共享密钥（与平台后端一致，至少 32 个字符，**不要提交到仓库**）：

```bash
mkdir -p ~/.config/wondermeet
# 把密钥写入下面这个文件，或者导出环境变量 WONDERMEET_BRIDGE_TOKEN
chmod 600 ~/.config/wondermeet/bridge_token
```

然后按需修改 `src/*/config/g1.yaml` 里的设备编号、MQTT 地址、网卡和速度参数，再启动：

```bash
bash start.sh        # 同时启动遥测和控制；任意一个退出时整体停止，并带单实例锁
```

### 开机自启（systemd）

```bash
sudo cp wondermeet-g1.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now wondermeet-g1
journalctl -u wondermeet-g1 -f      # 查看日志
```

服务异常退出后会在 5 秒后自动重启。

## 主要参数（`wondermeet_g1_control/config/g1.yaml`）

| 参数 | 默认值 | 说明 |
|---|---|---|
| `device_number` | `G1-001` | 必须与平台登记的设备编号一致 |
| `network_interface` | `eth0` | 机载电脑连接机器人 DDS 的网卡 |
| `forward_speed` / `lateral_speed` / `yaw_speed` | 0.5 / 0.2 / 0.5 | 前后、左右（m/s）和旋转（rad/s）速度 |
| `move_watchdog` | 0.5 s | 超时没有心跳就自动停止 |
| `velocity_duration` | 0.25 s | 每条速度指令在底层的有效时长 |
| `rpc_timeout` | 1.0 s | SDK RPC 调用超时 |

## 注意

- 首次上机调试时请保证周围无人，物理急停在手边
- 每台机器人需要独立的 DDS 状态源；不要订阅类型有歧义的 `/lf/sportmodestate`
- 升级宇树消息包时，先逐个比对消息定义，不要直接覆盖 `unitree_hg`
