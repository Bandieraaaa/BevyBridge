# BevyBridge

## 1. 模块作用

`BevyBridge` 是对接 `bevy_robomaster_simulator` 仿真器的 XRobot 模块。构造后会在后台线程自动连接仿真器共享内存，按仿真时间戳同步读取彩色图像、云台姿态和裁判状态，并在指定的 LibXR 话题域下发布；同时订阅云台控制话题，校验数值有限性后转发回仿真器。本仓库内的 `TalosIpc.hpp` 不依赖 LibXR 或 Eigen，也可以单独被直连程序包含使用。

`BevyBridge` is an XRobot module that bridges `bevy_robomaster_simulator` over shared memory. Once constructed, a background reader thread connects to the simulator, reads synchronized RGB8 images, gimbal poses and referee states, publishes them as LibXR topics under the configured domain, and forwards finite gimbal commands back to the simulator. `TalosIpc.hpp` has zero LibXR/Eigen dependencies and can also be included standalone by direct-connection programs.

所有共享内存数据、话题数据与坐标约定统一使用右手坐标系：**原点在相机位置，x 轴向前、y 轴向左、z 轴向上**。云台 `yaw_deg` 向左转（俯视逆时针）为正，`pitch_deg` 水平为 0、抬头为负、低头为正。

## 2. 构造接口

```cpp
explicit BevyBridge(
    const Param& param = {
        .meta_path = "/tmp/talos_ipc_meta",
        .image_pool_path = "/tmp/talos_ipc_image_pool",
        .domain = "bevy",
        .quat_topic = "gimbal_quat",
        .gyro_topic = "gimbal_gyro",
        .accl_topic = "gimbal_accl",
        .imu_topic = "imu",
        .camera_topic = "camera_frame",
        .referee_topic = "referee",
        .cmd_topic = "gimbal_cmd",
        .referee_period_ms = 50,
    });
```

依赖参数 / Dependencies:

无 / None

配置参数 / Configuration（`BevyBridge::Param`）:

- `meta_path`: 仿真器元数据共享内存文件路径，默认 `"/tmp/talos_ipc_meta"`。
- `image_pool_path`: 仿真器图像池共享内存文件路径，默认 `"/tmp/talos_ipc_image_pool"`。
- `domain`: LibXR 话题域名称，默认 `"bevy"`。
- `quat_topic`: 云台姿态四元数话题名，默认 `"gimbal_quat"`。
- `gyro_topic`: 云台角速度话题名，默认 `"gimbal_gyro"`。
- `accl_topic`: 重力加速度话题名，默认 `"gimbal_accl"`。
- `imu_topic`: 打包惯导数据话题名，默认 `"imu"`。
- `camera_topic`: 彩色图像帧指针话题名，默认 `"camera_frame"`。
- `referee_topic`: 裁判与发射机构状态话题名，默认 `"referee"`。
- `cmd_topic`: 云台控制与开火指令话题名，默认 `"gimbal_cmd"`。
- `referee_period_ms`: 裁判状态周期发布间隔（毫秒，发弹计数变化时会立即补发），默认 `50`。

公开成员类型别名（方便下游模块引用）:

- `BevyBridge::CameraCalibration`
- `BevyBridge::CameraFrame`
- `BevyBridge::CameraFramePtr`（`const CameraFrame*`）
- `BevyBridge::ImuData`
- `BevyBridge::GimbalCommand`
- `BevyBridge::RefereeState`
- `BevyBridge::ImuVector`（`Eigen::Matrix<float, 3, 1>`）
- `BevyBridge::ImuQuaternion`（`LibXR::Quaternion<float>`）

## 3. Topic

所有话题均位于 `param.domain`（默认 `bevy`）下：

| Topic（默认名）                  | Direction（模块视角） | Type                         | Meaning                                                                   |
| -------------------------------- | --------------------- | ---------------------------- | ------------------------------------------------------------------------- |
| `quat_topic`（`gimbal_quat`）    | Publish               | `LibXR::Quaternion<float>`   | 云台姿态四元数（x 前、y 左、z 上）                                        |
| `gyro_topic`（`gimbal_gyro`）    | Publish               | `Eigen::Matrix<float, 3, 1>` | 云台机体角速度（rad/s）                                                   |
| `accl_topic`（`gimbal_accl`）    | Publish               | `Eigen::Matrix<float, 3, 1>` | 机体坐标系下的重力加速度（m/s²）                                          |
| `imu_topic`（`imu`）             | Publish               | `BevyBridge::ImuData`        | 打包的帧序号、纳秒时间戳、姿态、角速度和加速度                            |
| `camera_topic`（`camera_frame`） | Publish               | `BevyBridge::CameraFramePtr` | RGB8 彩色图像 + 内参 + 纳秒时间戳                                  |
| `referee_topic`（`referee`）     | Publish               | `BevyBridge::RefereeState`   | 弹速、当前热量、热量上限、冷却速率、能否开火、发弹数和默认目标信息        |
| `cmd_topic`（`gimbal_cmd`）      | Subscribe             | `BevyBridge::GimbalCommand`  | 云台目标角、目标有效标志（`tracking`）、开火请求和可选角速度前馈          |

## 4. 配置示例

在 BSP 的 `Modules/sources.yaml` 中加入索引 `https://raw.githubusercontent.com/Bandieraaaa/xrobot-modules/main/index.yaml`，再执行：

```bash
xrobot module add Bandieraaaa/BevyBridge@same-or-dev
xrobot setup
xrobot instance add Bandieraaaa/BevyBridge --id bevy_bridge
xrobot gen -c User/xrobot.yaml
```

生成的 `User/xrobot.yaml` 实例片段如下：

```yaml
modules:
  - module: Bandieraaaa/BevyBridge
    id: bevy_bridge
    args:
      - param:
          meta_path: "/tmp/talos_ipc_meta"
          image_pool_path: "/tmp/talos_ipc_image_pool"
          domain: "bevy"
          quat_topic: "gimbal_quat"
          gyro_topic: "gimbal_gyro"
          accl_topic: "gimbal_accl"
          imu_topic: "imu"
          camera_topic: "camera_frame"
          referee_topic: "referee"
          cmd_topic: "gimbal_cmd"
          referee_period_ms: 50
```

## 5. 依赖与硬件

模块依赖 / Module dependencies:

无 / None（仅依赖公开的 `LibXR` 与 `Eigen`）

硬件 / Hardware:

无 / None（仅运行在支持 POSIX 共享内存的 Linux 宿主环境中，对接 `bevy_robomaster_simulator`）
