# ROS2 策略影子推理：接入验收，未接执行器

本脚本订阅现有 SDK 发布的 Imu、LegMotors、RobotStatus，构造当前25维观测和125维历史，再在 CPU 单线程运行已验证的 TorchScript。没有运动/策略命令发布者、不打开串口、不切换底盘模式。原有唯一 SDK 节点继续负责串口和原厂运控。

这是 ROS2 前端的诊断移植，不是 ROS1/ros_control/关节硬件接口的完整移植。模型之前完成的是合成输入测试；这一步验证真实反馈进入模型的链路与耗时。

## 用户本轮反馈与候选映射

2026-10-24 用户确认采集姿态为趴下静止。20秒收到 IMU855帧/42.72Hz、电机871帧/43.54Hz、状态200帧/10Hz。IMU和电机最长接收间隔分别63.32/65.57ms，时间戳未发现零值/重复/倒退，数据无非有限值，四元数范数约1。状态首末帧ctrl_mode=1、robot_mode=2、error/warning=0；原采集脚本未保存完整故障码时间序列，不能据首末帧断言全程无报警。

`DiabloHW.h` 的参考相位零位可等价写为四腿 `[1.12,2.8,1.12,2.8]`，方向均为-1，按最短角差处理相位。对当前首帧得到候选 `[0.04681,-0.01319,0.05000,0.01000] rad`。这个结果接近趴下参考姿态，但单一静态样本不能证明机构、零位、转向或 IMU 轴已标定。六关节速度参考顺序为左hip/knee/wheel、右hip/knee/wheel，符号 `[-1,-1,+1,-1,-1,+1]`。

模型观测顺序：角速度3×0.25、由xyzw四元数得到重力方向3、目标指令3×[2,0.25,5]、腿关节位置4、关节速度6×0.05、上一动作6。输入截断±100，历史按旧到新排列，初始化及数据中断后重复首个有效观测。

当前使用作者参考映射，仅供影子诊断，必须显式传 `--allow-reference-mapping`。IMU轴/角速度单位仍需动作对照验证。加速度静态约1，疑似g而非SI，但此模型不直接使用线加速度。

影子模式的“上一动作”是上一帧模型预测，并未真的执行；原厂控制器仍控制机器人，因此这不是仿真中的闭环观测，也不能拿输出证明模型能站立或平衡。

## 上传和运行

将新的 `diablo_ros2_shadow_20261024.py` 上传至板端 `/root/diablo_probe_ws/`，与此前 state_probe 文件不同，需要单独上传。模型复用板端已有的文件，不需要新下载或安装依赖。

保持当前正常 SDK 节点运行、机器人保持现有静止姿态，在第二个终端执行：

```bash
source /opt/ros/foxy/setup.bash
source /root/diablo_ws/install/setup.bash
/root/diablo_rl_venv/bin/python /root/diablo_probe_ws/diablo_ros2_shadow_20261024.py --model /root/diablo_x3_policy_probe_20261023/integrated_policy_3k.pt --allow-reference-mapping --seconds 20 | tee /root/diablo_probe_ws/rl_shadow_result.json
```

默认输入目标 `[vx=0,wz=0,height=0.30m]`，高度只作为模型数值输入，不发送站立、升降或速度指令。

可选离线检查采集文件的候选观测，不导入Torch/ROS、不连接任何设备：

```bash
/root/diablo_rl_venv/bin/python /root/diablo_probe_ws/diablo_ros2_shadow_20261024.py --inspect-state /root/diablo_probe_ws/rl_state_probe.json
```

## 数据有效性与时间解释

- 请求策略计时器100Hz，但实际推理频率由结果测量，不能只看配置值。
- 最新IMU/电机接收年龄超过100ms、状态超过500ms、两路接收时刻相差超过50ms、时间戳无效、姿态四元数非法、状态报错/警告等，会跳过推理并重置历史。有效策略回调间隔超过50ms也会重置历史。
- 这些是本次诊断阈值，不是已标定的实机控制安全阈值。上层接收年龄和接收时刻差也不能证明MCU采样新鲜或硬件同步。
- 传感器约43Hz、策略请求100Hz，会重复使用反馈；结果记录重复使用次数。尚未验收延迟/低采样率下的真实控制表现，不擅自降低实机策略频率替代验证。
- 输出包含纯前向耗时、有效回调工作耗时、有效推理间隔、收到的反馈数量、跳过原因、历史重置次数、首末预测。没有串口或执行器延迟，不能当作完整控制周期。
- `scaled_reference_targets` 仅按四腿×0.5、两轮×10转换，是参考位置/速度目标，未经过实机PD/前馈/限幅，不是力矩。
- 结果 `SHADOW_RUN_REQUIRES_CALIBRATION` 只表示有有效数据进入模型并完成诊断，不表示sim2real已通过。

本机Windows已完成Python3.8语法、实际采集JSON离线观测、相位环绕不变性及重力变换检查。没有本机Torch/ROS运行环境，尚未实测这份新脚本的在线推理；板端结果是下一验收依据。

## 已验收优化路径与同名脚本更新

用户板端500次对照：原始no_grad平均6.453ms、P99 22.770ms、max50.408ms；optimized_inference_mode平均0.633906ms、P99 1.061486ms、max1.377174ms，500次无前向超过10ms。十组测试输入的最大数值误差为0，真实首帧重放误差也为0。该结果仅证明这些输入上的等价与纯前向耗时，不是ROS2或实机控制闭环验收。

本同名脚本现在新增 `--runtime optimized`，在内存执行 `freeze + optimize_for_inference`，预热和实际前向使用 inference_mode。未改变观测、历史、目标高度或数据门槛，不覆盖pt文件、不保存设备特定的优化模型。优化失败会显式报错，不静默回退。旧的默认 `--runtime original` 保留用于对照。

先将更新脚本覆盖上传板端同名文件，再执行：

```bash
source /opt/ros/foxy/setup.bash
source /root/diablo_ws/install/setup.bash
/root/diablo_rl_venv/bin/python /root/diablo_probe_ws/diablo_ros2_shadow_20261024.py --model /root/diablo_x3_policy_probe_20261023/integrated_policy_3k.pt --allow-reference-mapping --runtime optimized --seconds 60 | tee /root/diablo_probe_ws/rl_shadow_optimized_result.json
```

报告应含 `runtime: optimized` 和 `runtime_revision: 20261024-optimized-v1`，否则检查是否上传了更新文件。新增有效回调间隔超过15/20/50ms的计数，辅助判断调度波动。这些计数不是硬实时保证。
