# Quest 3S 连接 xr_teleoperate 指南（实体机器人）

## 整体网络拓扑

实体机器人场景下有三个设备、两段网络：

```
                  ┌──── WiFi 192.168.1.x（同一局域网）────┐
                  │                                       │
            Quest 3S                                  Host PC
          (浏览器 WebXR)                    wlp2s0: 192.168.1.2 (WiFi)
                                         enp0s31f6: 192.168.123.99 (以太网)
                                                       │
                                                 以太网 192.168.123.x
                                                       │
                                                 Unitree Robot
                                              ├── PC2 (192.168.123.164)
                                              │    └── teleimager 图像服务
                                              └── 运动控制器 (DDS)
```

- Host PC 有**两个网络接口**：
  - `enp0s31f6`（以太网）：`192.168.123.99` → 连机器人内网
  - `wlp2s0`（WiFi）：`192.168.1.2` → Quest 3S 通过这个 IP 连接
- Quest 3S 连的是 Host PC 的 **WiFi IP `192.168.1.2`**（不是 `192.168.123.x`）
- Host PC 通过以太网和机器人通信（DDS）

## 数据流向

```
PC2 (相机图像)  ──ZMQ/WebRTC──▶  Host PC  ──WebSocket──▶  Quest 3S（显示画面）
Quest 3S（手部姿态）──WebSocket──▶  Host PC  ──IK求解──▶  DDS 发关节指令──▶  机器人
```

共三路通信：

| 通路 | 协议 | 网络 |
|---|---|---|
| Quest 3S ↔ Host PC | HTTPS/WebSocket, 端口 8012 | WiFi 局域网 |
| Host PC ↔ PC2 | ZMQ 图像传输 或 WebRTC | 192.168.123.x 以太网 |
| Host PC ↔ 机器人 | CycloneDDS 关节控制 | 192.168.123.x 以太网 |

## 操作步骤

### 第一步：生成 SSL 证书（一次性）

WebXR API 强制要求 HTTPS，所以必须有 SSL 证书。Quest 3S 用简单自签名证书即可（不需要像 Apple Vision Pro 那样搞完整 CA 链）。

在 Host PC 上：

```bash
cd ~/xr_teleoperate/teleop/televuer
openssl req -x509 -nodes -days 365 -newkey rsa:2048 -keyout key.pem -out cert.pem
# 提示的字段可全部回车跳过
```

放到搜索路径（推荐用户配置目录）：

```bash
mkdir -p ~/.config/xr_teleoperate/
cp cert.pem key.pem ~/.config/xr_teleoperate/
```

证书搜索优先级：环境变量 `XR_TELEOP_CERT`/`XR_TELEOP_KEY` > `~/.config/xr_teleoperate/` > `teleop/televuer/`

### 第二步：拷贝证书到 PC2

PC2 上的 teleimager WebRTC 服务也需要同一套证书：

```bash
scp ~/xr_teleoperate/teleop/televuer/cert.pem ~/xr_teleoperate/teleop/televuer/key.pem unitree@192.168.123.164:~/teleimager/

# SSH 到 PC2，放到搜索路径
ssh unitree@192.168.123.164
mkdir -p ~/.config/xr_teleoperate/
cp ~/teleimager/cert.pem ~/teleimager/key.pem ~/.config/xr_teleoperate/
```

### 第三步：启动 PC2 上的图像服务

SSH 到 PC2：

```bash
ssh unitree@192.168.123.164
cd ~/teleimager

# 确认 cam_config_server.yaml 中摄像头配置正确
# 启动图像服务
python -m teleimager.image_server
# 或
teleimager-server
```

### 第四步：确认网络 & 防火墙

在 Host PC 上：

```bash
# WiFi IP 已确认：192.168.1.2（wlp2s0）

# 确认能 ping 通 PC2
ping 192.168.123.164

# 开放防火墙
sudo ufw allow 8012
```

### 第五步：启动 teleop 程序

```bash
cd ~/xr_teleoperate/teleop/

# 示例：G1_29 + Dex3 灵巧手
python teleop_hand_and_arm.py --arm=G1_29 --ee=dex3

# 指定以太网接口（你的接口名是 enp0s31f6）
python teleop_hand_and_arm.py --arm=G1_29 --ee=dex3 --network-interface=enp0s31f6
```

终端会打印：

```
🟢  Press [r] to start syncing the robot with your movements.
```

此时 Vuer HTTPS/WebSocket 服务器已在 `0.0.0.0:8012` 上监听。

### 第六步：Quest 3S 信任 WebRTC 证书（首次）

> 仅在 `cam_config_server.yaml` 中 `head_camera.enable_webrtc: true` 时需要。

在 Quest 3S 浏览器中打开：

```
https://192.168.123.164:60001
```

> **注意**：Quest 3S 通过 WiFi 网络能否直接访问 `192.168.123.164` 取决于你的网络配置。如果不可达，需要在 Host PC 上配置 IP 转发，或改用 `enable_zmq: true` + `enable_webrtc: false` 让 Host PC 中转图像。

出现安全警告 → 点击 **Advanced** → 点击 **Proceed to ... (unsafe)**。确认能看到摄像头画面即可。此步只需做一次。

### 第七步：Quest 3S 连接 Vuer 主服务

在 Quest 3S 的 Meta Quest Browser 中打开：

```
https://192.168.1.2:8012/?ws=wss://192.168.1.2:8012
```

1. 出现安全警告 → **Advanced** → **Proceed to ... (unsafe)**
2. 页面加载后，点击 **"Virtual Reality"** 按钮
3. 允许所有权限弹窗（手部追踪等）

Host PC 终端会显示连接成功：

```
websocket is connected. id:xxx-xxx-xxx
default socket worker is up, adding clientEvents
Uplink task running. id:xxx-xxx-xxx
```

### 第八步：开始遥操作

1. 将手臂摆到机器人初始姿态（双臂自然下垂微弯）
2. 在 Host PC 终端按 **r** → 开始追踪
3. 按 **s** 开始/停止录制（需加 `--record` 参数）
4. 退出前先把手臂摆回初始姿态，然后按 **q** 退出

## 快速参考表

| 步骤 | 做什么 | 在哪做 |
|---|---|---|
| 1 | 生成 SSL 证书 | Host PC |
| 2 | 拷贝证书到 `~/.config/xr_teleoperate/` | Host PC + PC2 |
| 3 | 启动 teleimager 图像服务 | PC2 (SSH) |
| 4 | `sudo ufw allow 8012` | Host PC |
| 5 | 启动 `teleop_hand_and_arm.py` | Host PC |
| 6 | 浏览器打开 `https://PC2_IP:60001` 信任证书（首次） | Quest 3S |
| 7 | 浏览器打开 `https://192.168.1.2:8012/?ws=wss://192.168.1.2:8012` | Quest 3S |
| 8 | 点 Virtual Reality → 允许权限 | Quest 3S |
| 9 | 终端按 **r** 开始遥操作 | Host PC |

## README 易混淆点澄清

| README 中的内容 | 说明 |
|---|---|
| Step 3 的 `https://192.168.123.164:60001` | PC2 上 WebRTC 图像服务地址，用来让 Quest 信任证书。用 ZMQ 模式传图像则不需要这步 |
| Step 4 的 `https://192.168.123.2:8012` | Host PC 的 Vuer 服务地址，你的实际 WiFi IP 是 `192.168.1.2` |
| 为什么有两个 URL | 第一个（:60001）是信任 WebRTC 证书；第二个（:8012）才是真正的 VR 控制界面 |
| Apple Vision Pro 的复杂证书步骤 | Quest 3S 不需要 CA 链，用简单 `openssl req -x509 ...` 即可 |
| `192.168.123.x` vs WiFi IP | 前者是机器人以太网内网；后者是 Quest 3S 通过 WiFi 能访问到的地址 |
| `--display-mode` | `immersive`=全VR沉浸视角；`ego`=透视+小窗FPV；`pass-through`=仅XR透视 |

## 网络方案参考

**方案 A：双网卡（推荐，本文默认）**
- Host PC：以太网连机器人，WiFi 连路由器
- Quest 3S：WiFi 连同一路由器
- Quest 3S 用 Host PC 的 WiFi IP 连接

**方案 B：机器人 WiFi AP**
- 机器人自带 WiFi AP（某些 Unitree 机型支持）
- Quest 3S 和 Host PC 都连机器人 WiFi
- 所有设备在 `192.168.123.x` 网段，无需双网卡
