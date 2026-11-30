# 视觉行走 Mod

`com.bxi.normal_depth` 将 `bxi_elf3_ws_lite` 的 `g1_25`、`3624` 和 `3624_final`
接入 Mod API v4。三个模型都输出 ELF3 的 29 个关节动作。Mod 随
`bxi_example_py_elf3` 自动发现、安装，所选模型首次进入时异步加载。

## 使用

在已经配置好本工程依赖的工作空间中重新构建并加载安装环境：

```bash
colcon build --merge-install --packages-select bxi_depth_camera bxi_example_py_elf3
source install/setup.bash
ros2 launch bxi_example_py_elf3 example_launch_demo.py
```

另一终端使用现有遥控器节点，例如：

```bash
source install/setup.bash
ros2 launch remote_controller remote_controller_keyboard.launch.py
```

完成原有启动流程、进入普通行走后：

| 操作 | 手柄 | 键盘 |
| --- | --- | --- |
| 进入视觉行走；再次按下回普通行走 | RT + X | `0` |
| 返回普通行走 | RB + X | `1` |

界面也会显示“视觉行走”。没有有效 `CameraInfo` 和新鲜深度图时拒绝进入。
图像超过 0.5 秒未更新或推理失败时，当帧改用普通步态的零速度目标，进入
“视觉行走失联驻足”。相机恢复后不会自动走动；按 `0`/RT+X 重新进入，
或按 `1`/RB+X 明确返回普通行走。零力矩、PD 制动及现有倾倒保护仍可使用。
倾倒、本体观测无效或普通步态回退失败时，当帧发送有限的零增益、零力矩目标并
转入零力矩状态；持续无效的位置值也不会作为 NaN 电机目标发出。

## 相机与配置

`mod.yaml` 的 `states.normal_depth.params` 可配置 `camera_name`、
`hardware_camera_name`、`depth_timeout_s` 和 `uint16_scale`。仿真默认订阅：

```text
/simulation/body_depth_camera/depth/image_rect_raw
/simulation/body_depth_camera/depth/camera_info
```

硬件运行时由控制器的 `/topic_prefix` 自动切换为 `/hardware/`，并使用
`hardware_camera_name: head_depth_camera`，对应现有驱动的默认单相机名称：

```text
/hardware/head_depth_camera/depth/image_rect_raw
/hardware/head_depth_camera/depth/camera_info
```

`hardware_camera_name` 省略或留空时沿用 `camera_name`，只覆盖硬件订阅，
不会改变仿真的相机名称或驱动发布的话题。
支持 `16UC1`/`mono16`（默认每单位 0.001 米）和 `32FC1`（米），
订阅使用 best-effort、队列深度 1。重复的非零时间戳不会延长有效期。

同一组 `params` 下的 `model` 默认使用上游最新模型 `3624_final`。
可设为 `g1_25` 或 `"3624"` 选择其他模型。

本策略沿用源工程选择的**腰部相机**配置，相对 `torso_link`：

- 位置：`(0.08599, 0.0175, -0.20651)` 米；俯角 65°、相机局部 Z 旋转 −90°。
- WXYZ 四元数：`(0.6903455271, 0.1530459187, -0.1530459187, -0.6903455271)`。
- 仿真深度流：`848×480`、30 Hz、竖直视场角 `58.605976°`。

共享仿真文件 `data/mujoco_simulation/sensors/body_depth_camera_camera.xml`
已切到上述位姿，标准仿真入口直接使用它。视场角和安装俯角是两个不同参数。

硬件 demo 启动器已经启动 `bxi_depth_camera`。部署时需确认实际腰部相机的逻辑名称，
并在 `hardware_camera_name` 中填写；若驱动已映射为 `body_depth_camera`，则将该参数
设为 `body_depth_camera` 或留空。`elf3-117` 的腰部 D435i（序列号 `261222077736`）
目前使用默认逻辑名 `head_depth_camera`，该名字不表示物理安装在头部。
不能直接把头部相机作为腰部图像使用。映射方法见 `src/bxi_depth_camera/README.md`。
物理安装、深度单位和上游 SDK 滤波配置仍需在实际机器人上核对。

### 真机滤波基准

三个模型使用 `bxi_elf3_ws_lite` 同一套 D435i 深度处理。两个硬件 demo 入口
`example_demo_hw.launch.py` / `example_launch_demo_hw.py` 默认加载
`config/depth_camera_lite.yaml`，关闭 SDK 空间滤波、时间滤波和两次独立补洞，
同时关闭降采样、距离阈值滤波、软件深度矫正及彩色对齐。

该配置启用 `realsense.preserve_device_settings`：保留设备当前的预设、发射器、
激光功率、曝光和 ROI 设置，只在支持时将深度 `frames_queue_size` 设为 1，
与原项目一致。驱动按 SDK 的实际深度单位换算成毫米 `16UC1`，采用 float32
乘法、最接近偶数舍入及饱和处理；设备为 1 毫米单位时直接复制。

后续在 Mod 内执行 FOV 裁剪和最近邻缩小、NS 补洞（小于 0.2 米，半径 3 像素）、
毫米量化及接收端投影，再进入策略的 3×3 Gaussian、0.2–2 米限距、归一化和
按模型裁剪。原工程发布端的小图处理移到了 Mod，运算顺序保持一致。
RGB 采集沿用框架配置，供现有视频功能使用。

单独启动框架相机时也需指定此配置：

```bash
ros2 launch bxi_depth_camera cameras.launch.py \
  config_file:="$(ros2 pkg prefix --share bxi_example_py_elf3)/config/depth_camera_lite.yaml"
```

硬件 demo 的 `camera_config` 参数可指定其他部署配置；覆盖后需自行保持上述输入契约。

## 模型契约

- 策略 50 Hz；相机按 20 Hz 选取最新图，控制周期内复用缓存。
- `obs_history[1,960]`：10 帧，每帧为角速度 3、重力方向 3、速度命令 3、
  相对关节位置 29、关节速度 29、上一动作 29，按旧到新排列。
- 第一帧用当前测量填满历史；关节使用框架按名称映射的 ELF3 Isaac 顺序，
  默认姿态、KP/KD、action scale 复用 `ELF3_ISAAC_PARAMETERS`，与源策略一致。
- 命令范围：前进 `[0,0.8]` m/s，侧向 `[-0.5,0.5]` m/s，
  转向 `[-1.57,1.57]` rad/s。
- 深度按水平 `45.2°`、竖直 `58.0616969°` 的 FOV 规则中心裁剪，最近邻缩放为
  宽 36、高 48。硬件路径复现源 D435i 小图的 NS 补洞与毫米量化；仿真保留无效像素。
- 策略使用 3×3、sigma=1 Gaussian，限距 0.2–2.0 米，归一化到 `[-0.5,0.5]`，
  然后按下表裁剪。资源加载时核对裁剪后的尺寸与 ONNX 输入，裁剪后直接送入模型。
- 输出 `actions[1,29]`，无外部循环隐状态。预热及 `advance=False` 不提交历史或上一动作。

| `model` | 裁剪行 | `depth_data` 形状 |
| --- | --- | --- |
| `g1_25` | `[12:48]` | `[1,36,36]` |
| `3624` | `[24:48]` | `[1,24,36]` |
| `3624_final`（默认） | `[24:48]` | `[1,24,36]` |

推理复用项目的 RKNN → OpenVINO → ONNX Runtime 后端选择。本轮验证的是
ONNX Runtime CPU；没有生成或验证 RKNN 模型。

## 离线验证

在工作空间根目录执行：

```bash
PYTHONPATH="src/bxi_example_py_elf3:$PYTHONPATH" python3 -m pytest -q \
  src/bxi_example_py_elf3/test/test_normal_depth_policy.py \
  src/bxi_example_py_elf3/test/test_normal_depth_camera.py \
  src/bxi_example_py_elf3/test/test_normal_depth_state.py
```

测试包含实际模型 CPU 推理、关节映射、历史与非推进采样、图像格式/单位/裁剪、
时间戳与超时，以及失联当帧输出和手动恢复。三个模型各用 100 帧与上游离线对照，
观测、深度张量和关节目标逐值相同。完整仿真行走和实机运动待验证。

## 来源

策略来自 `MelodyAI/bxi_elf3_ws_lite` 提交 `a00e8a7` 的 `models/depth.py`、
`models/depth_camera.py`、`models/depth_projection.py` 和 `d435i_filters.py`；
模型文件位于上游 `policy/depth_walk/`，裁剪及相机配置取自 `model_config.py`。
模型没有导出关节或相机外参元数据，这些约定来自源配置。本次未更改或重新导出权重。
源文件未附独立的模型许可说明，继续沿用其原始来源及使用条件。

```text
SHA256(g1_25.onnx) = b57fccab09485d7d5dfb330da921f00b421fcf1283fa00e179a77323cac75ca5
SHA256(3624.onnx) = 5af336152d9edbc1dcfdee9ef0aaa2083076d6d4bf4f6c387b7df534d45d1cf8
SHA256(3624_final.onnx) = 060a00228f7d2a0ab77a0b30f145c47e4019bda6fd008a298b43f3cc52013df3
```
