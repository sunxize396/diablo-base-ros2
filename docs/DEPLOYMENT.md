# 运行路径与迁移说明

整理日期：2026-12-23。资料来自已连接的 VS Code Remote SSH 文件窗口；当前直接 SSH 命令通道需要另行认证，未据旧记录推断当前磁盘余量。

## 不改动已有运行环境

原运行目录 `/root/diablo_ws`、`/root/diablo_probe_ws`、`/root/diablo_rl_venv` 和原模型目录继续保留。发布副本的候选模型目录改为 `rl_deploy/policy_probe`，不使用日期目录名。Python 脚本与原始 JSON 文件名中的日期作为实验溯源保留。

原包内 README 和 JSON 保留了历史路径与实验叙述，不能把它们都当成新目录的启动命令。新仓库模型路径为 `/root/diablo-base-ros2/rl_deploy/policy_probe/integrated_policy_3k.pt`；影子与状态脚本位于 `/root/diablo-base-ros2/rl_deploy/diablo_probe_ws/`。通过显式 `--model` 传入新路径，勿依赖脚本的旧默认值。

RL 虚拟环境是依赖安装位置，不应进入 Git。已有环境直接使用 `/root/diablo_rl_venv/bin/python`；ROS 节点仍需先 source Foxy 和底盘工作空间安装结果。相机节点保持其现有系统 Python/NumPy 依赖，不因 RL 整理而升级系统 NumPy。

## 只做离线验证

```bash
cd /root/diablo-base-ros2/rl_deploy/diablo_probe_ws/diablo_ros2_rl_port
/root/diablo_rl_venv/bin/python -m unittest test_control_core test_joint_protocol
```

上述测试不连接 ROS/串口。`src/diablo_telemetry_probe` 是独立 ROS2 包，构建需先 source 底盘工作空间；它会配置遥测和串口，不能与 control node 共占串口。影子脚本没有运动发布者，但真实运行仍依赖正确的反馈和观测映射。

## 来源与重建边界

`docs/source_manifest.json` 记录每个原始文件复制前的板端路径、发布路径、长度和 SHA256，便于核对没有改坏源码。构建产物、两份 pyc 缓存、虚拟环境、日志、私密配置均未收录。候选模型与三个 SDK 文档图片作为小型必要资产保留。

本次只运行本地离线测试及语法/凭据检查，没有在 X3 启动任何运动、关节切换、SDK 或模型进程。已有实机结果属于先前实验。
