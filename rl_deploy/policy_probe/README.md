# X3 纯推理验证包

此包验证 ARM64 上现有 PyTorch 能否加载并运行部署仓库的一份 TorchScript 模型。不连接机器人，不导入 ROS，不打开串口，不发布控制消息。

模型来源：`L-SY/diablo_rl_deploy`，提交 `5f00793d15195ca8590c3dcca4350cfabd0551d3` 的 `diablo/models/integrated_policy_3k.pt`。它是仓库自带候选模型，不代表用户此前训练模型已经完成部署或验收。压缩包中的 SHA256SUMS 可供核对。

## 操作

1. 在 Windows 解压验证包。
2. 通过 MobaXterm 左侧 SFTP，在 X3 新建 `/root/diablo_policy_probe`，上传解压后的文件。
3. 在 X3 执行：

```bash
cd /root/diablo_policy_probe
sha256sum -c SHA256SUMS
python3 diablo_policy_probe_20261023.py integrated_policy_3k.pt
```

脚本使用 CPU、单计算线程、30 次预热、300 次推理。输入为合成的全零张量 `[1,25]` 和 `[1,125]`，只用于数值兼容测试，不代表机器人的站立姿态。检查输出为两个有限值张量 `[1,6]` 和 `[1,4]`，最后打印 JSON 结果与仅模型前向的耗时。

- `PASS_NUMERIC_ONLY`：当前模型能够加载与推理；不是实机闭环通过。
- `failed_stage: torch_import`：包虽然存在，但实际导入失败，先按具体报错修复；不预先重装。
- `failed_stage: torchscript_load`：需按模型格式、运行时版本或算子报错处理。
- 其他阶段失败：保留完整 JSON 继续定位。

可选比较两个 CPU 线程：

```bash
python3 diablo_policy_probe_20261023.py integrated_policy_3k.pt --threads 2
```

耗时不包括 ROS、传感器、预处理、观测历史更新、控制器与串口；小于 10 ms 也不能直接确认完整 100 Hz 闭环通过。后续应换成已核对训练配置的自有导出模型，并在联合负载下测量完整周期。

## 后续部署边界

原仓库是 ROS1 Noetic/ros_control，需要适配当前 ROS2 Foxy。原 launch 引用的 `integrated_policy_ff_1k3.pt` 不在当前仓库中，且 `send_command` 参数未在推理代码中读取，不可用它实现禁止发送命令。

当前 `MotionCtrl` 的 `forward/left/up/roll/pitch/leg_split` 是车体指令，六个字段不能与六关节动作一一对应。策略原始输出需按配置形成四腿关节位置目标与两轮速度目标，再经过控制器和经过确认的关节协议执行。现有 control node 可控证明车体控制链路可用，关节协议兼容性仍须独立核对。

本包未修改现有 `/root/diablo_ws`、驱动、ROS 或 PyTorch 安装。
