# DIABLO 底盘与 ROS2 RL 部署资料

本仓库整理 X3 板端的底盘 ROS2 源码、遥测工具和 RL 部署验证资料。系统环境为 Ubuntu 20.04 / ARM64、ROS2 Foxy、Python 3.8。它是从现有工作空间复制出的独立发布副本，原工作空间与原安装目录保持不变。

## 目录与当前进度

| 目录 | 内容 | 当前状态 |
|---|---|---|
| `diablo_ws/src/diablo_ros2` | 底盘串口 SDK、消息、传感器发布与车体控制节点 | 用户已验证原板端 control node 可控；此次整理未重新运行硬件 |
| `diablo_ws/src/system_monitor` | 状态发布及早期视觉运动示例 | 旧代码保留，已知入口和外部依赖问题见下文 |
| `rl_deploy/diablo_probe_ws` | 遥测 ROS2 包、状态/影子采集、协议、控制数学组件、实测 JSON | 真实反馈影子推理、协议离线检查已做；关节闭环待做 |
| `rl_deploy/policy_probe` | 候选 TorchScript 模型、纯推理脚本和校验和 | X3 CPU 推理已验证；不是自训练模型完成实机部署 |
| `docs` | 来源、目录映射、当前路径与已知问题 | 本次整理说明 |

## 首次阅读与构建

先阅读 [运行与迁移说明](docs/DEPLOYMENT.md) 和 [来源说明](docs/UPSTREAM.md)。仓库不包含虚拟环境、已安装 ROS、相机 SDK、build/install/log；克隆后需要在板端构建。原 `/root/diablo_ws/install` 仍供现有运行使用。

```bash
source /opt/ros/foxy/setup.bash
cd /root/diablo-base-ros2/diablo_ws
colcon build --packages-up-to diablo_ctrl diablo_teleop --executor sequential --cmake-args -DBUILD_TESTING=OFF
```

上述为后续复现参考，本次整理未在 X3 重编译或启动控制器。`system_monitor` 不在这个默认构建目标中。任何串口相关程序必须保证唯一串口所有者。

## RL 实测结论

同一 X3、PyTorch 2.4.1、CPU 单线程、每种路径 500 次：原始 no_grad 平均 6.453 ms、P99 22.770 ms；`freeze + optimize_for_inference + inference_mode` 平均 0.634 ms、P99 1.061 ms。测试输入上最大误差为 0。这里只计模型前向，不能据此宣布完整 100 Hz 实机控制通过。

候选模型 SHA256：`c4a1fa8bb698fbcf17e5b671c45a9263c20168bd691ad3121a2418b4598b7467`。实测原件见 `rl_deploy/diablo_probe_ws/diablo_ros2_rl_port/runtime_benchmark.json`。下一步是标定关节与 IMU、完成 ROS2 执行端、验证关节握手与反馈、超时限幅，再做有支撑的闭环和负重验证。

## 已知旧代码问题

`system_monitor/setup.py` 两条 console_scripts 之间缺少逗号；`yolozkrotate.py` 依赖未随本仓库提供的 `yolo_realsense_cpp.msg.DetectionResult`，且会发布车体运动指令。这是历史视觉运动示例，不是当前 SLAM Toolbox / Nav2 方案，未设为默认入口。本次归档保留原码，不把它视为已通过重建。

高德网关、H5、相机、GNSS、雷达、SLAM/Nav2、PC 视觉和问答服务分别维护，不混入底盘仓库。统一项目入口仓库留作后续工作。
