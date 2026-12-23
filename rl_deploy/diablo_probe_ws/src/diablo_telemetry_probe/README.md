# DIABLO 遥测独立入口（待板端编译验收）

此小包复用现有 diablo_utils、diablo_body，仅拆出原 diablo_ctrl_node 中的串口/遥测初始化和四类传感器发布器。不修改已有 /root/diablo_ws 源码或安装目录。按用户桌面 ROS2 SDK 源码编写；板端库/头文件是否一致，需要实际编译确认。

## 范围与限制

- 本包不订阅 MotionCtrl、不运行控制心跳、不调用申请控制权/车体运动/站立/跳跃命令，不加载 RL 策略。
- **不是串口被动监听**：复用 SDK 会发送遥测激活、频率配置与连接保活；Vehicle 析构时 Movement_Ctrl 析构函数还会发送释放 SDK 控制权请求。不能与其他底盘 SDK 程序同时使用同一串口。
- 复用 SDK 的线程、共享数据和遥测确认行为，未改变其实现。源码 activate 返回值不足以证明收到有效 ACK；启动日志也不证明真实传感器数据有效。须通过订阅确认频率、时间戳、四元数与电机值。
- 桌面现有发布器只在有订阅者时发布数据；仅看 topic list 不能验收取数。header 使用发布时刻，不能当作硬件采样时间或多传感器严格同步证据。
- 已有主机是 Windows，未在本机做 ROS2/ARM64 编译，也未连接机器人或运行此入口。

## 板端编译（不打开串口）

先将整个包目录上传到 `/root/diablo_probe_ws/src/diablo_telemetry_probe`。
新开一个未激活 RL venv 的终端，执行：

```bash
source /opt/ros/foxy/setup.bash
source /root/diablo_ws/install/setup.bash
cd /root/diablo_probe_ws
colcon build --packages-select diablo_telemetry_probe --executor sequential --event-handlers console_direct+ --cmake-args -DBUILD_TESTING=OFF
```

若报找不到现有包、头文件或库，保留完整输出，按板端实际安装修正。不要顺带重建或替换整套底盘工作空间。

## 启动前仍需确认

核对板端原 control node 的实际源码、串口路径/波特率，以及是否有其他进程占用串口。桌面源码写死 `/dev/ttyS3`、HAL 默认460800，但本包不默认采用串口路径，以免套用错误设备。当前阶段先编译，不启动此节点。

编译通过、板端源码与端口核对完成后，再给出具体启动及订阅测量命令。
