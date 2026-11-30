# 后空翻

`com.bxi.back_flip` 是一个完整的 ELF3 Mod，包含策略模型、参考动作、状态和 App 入口。依赖 Mod API 4.x 和 `com.bxi.basic_actions >=1,<2`，由框架自动发现，无需额外注册。保留 `visibility: protected`，不随公开发布包分发。

## 操作

| 操作 | 输入 | 行为 |
| --- | --- | --- |
| 进入后空翻 | 走路状态下，手柄 **LT+X** 或键盘 **6** | `btn_10=1` → `activate` → `back_flip` |
| 正常结束 | 自动 | 混合返回 `com.bxi.basic_actions/normal` |
| 零力矩退出 | 手柄 **RB+A** | 立即进入 `com.bxi.basic_actions/zero_torque` |

手柄组合需释放其他肩键和扳机，绑定来自 `remote_controller/config/xbox_default.yaml`。当前默认键盘配置没有零力矩事件绑定。App 在 Advanced 分组展示“后空翻”并要求确认后方 3 米无障碍物。没有注册暂停、普通返回或 PD 中途切换；零力矩会撤掉支撑，不能视为自动落地或姿态恢复。

## 回放契约

- `plugin.py` 使用 `context.asset()` 定位 `assets/back_flip.npz` 和 `assets/back_flip.onnx`；资源按需异步加载，首次请求期间来源状态继续运行，准备失败时不进入后空翻。
- 复用 `DanceMotionPolicyGravityIsaaclab` 和 `MotionReplayState`，不创建额外节点。ONNX 输入为 `obs [1,157]`、`time_step [1,1]`，动作输出为 `actions [1,29]`。
- 使用模型元数据校验的 IsaacLab 29 关节具名布局；KP/KD 来自公共 `ELF3_ISAAC_PARAMETERS`。模型元数据中的增益为零，不能改成直接使用这些零增益。
- 参考动作共 175 帧、50 Hz。保留 `start_frame=40`，`end_frame_trim=30`；50 Hz 下执行参考帧 40～144 后请求返回走路，随后进行 0.45 秒线性动态混合，混合时继续采样来源策略。
- 进入采用 `soft_switch`（当前系统配置为保持 0.02 秒）；完成采用 `dual_running_blend`。这两个 profile 由宿主 `elf3_state_machine.yaml` 提供。零力矩出口显式使用 `instant`，不继承宿主默认过渡。
- 每次准备通过宿主 `preheat_model()` 重置和非推进预热；预览 `advance=False` 不推进游标。状态输出具名的完整 MIT 帧，速度和前馈力矩为零。
- 31/N 关节机器人由框架按名称映射；新增硬件关节需要平台显式提供 `JointCommandDefaults`，不能按“前 29 关节”接线。

## 构建与验证

在工作区根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select bxi_example_py_elf3 --symlink-install --merge-install
source install/setup.bash
PYTHONDONTWRITEBYTECODE=1 \
PYTHONPATH="$PWD/src/bxi_example_py_elf3${PYTHONPATH:+:$PYTHONPATH}" \
ELF3_PACKAGE_SHARE="$PWD/src/bxi_example_py_elf3" \
python3 -m pytest -q -p no:cacheprovider \
  src/bxi_example_py_elf3/mods/com.bxi.back_flip/tests
```

测试需要宿主 ROS 依赖、NumPy、PyYAML、pytest 和可用的 ONNX 推理后端。`ELF3_PACKAGE_SHARE` 显式指定包含 `config/`、`mods/` 的宿主包目录；省略时通过 ament index 查找安装包。整个 Mod 目录可移动到兼容安装的 `mods/` 或额外 `mod_paths` 下，宿主须保留基础动作依赖及上述过渡 profile。

离线推理和状态测试只验证软件接入，不能证明物理翻转及落地稳定性。实际动作仍需先在仿真验证进入、落地、返回及零力矩中断，再进行真机分阶段验证。
