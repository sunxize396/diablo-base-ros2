# DIABLO ROS2 RL 移植：协议组件与运行时实验

基础仓库：L-SY/diablo_rl_deploy，审查提交 `5f00793d15195ca8590c3dcca4350cfabd0551d3`。这是该仓库的关节执行链路移植准备，不是另找一套关节接口；当前尚不是完整 ROS2 实机控制器。

## 当前影子推理结果

用户在X3采集20秒，完成1846次有效预测；有效区间约92.70Hz，回调间隔P99=24.77ms、max=54.81ms；前向mean=6.79ms、P99=19.50ms、max=48.42ms；有效回调工作mean=8.07ms、P99=23.30ms、max=50.31ms。566次重复使用了同一对反馈；历史重置4次。没有 stale_feedback 跳过，但有3次接收偏差过大、1次策略间隔过长，不能写成实时100Hz已通过。

首末机器人状态为趴下、SDK控制、错误/警告0；末帧参考腿位置仍接近0，但模型缩放目标的两个膝关节约2.89/3.31rad，两轮约-3.88/+6.02rad/s。这些只是预测，不得直接写入电机。当前输入目标高度0.30m、实际趴下，而且上一预测动作未真的执行，不能据此判定策略实机失稳，也不能判定可正常站立。

## 已抽出的关节链路

原链路：`rl_interface` 100Hz策略 -> 4腿位置/2轮速度目标 -> `WheeledBipedalRLController` PD/重力前馈 -> 6力矩 -> `DiabloHW::write` -> `SerialHandle::create_package/send_commond` -> 串口。

`joint_protocol.py` 是可独立用于后续ROS2执行端的纯Python协议组件：

- 65字节反馈、18字节六力矩帧，`AA BB`头、uint16帧号、CRC16初值0/反射多项式0xA001。
- 按原仓库比例解码反馈；6力矩按655.34量化，匹配C++float32乘法/截断。应用层限幅必须由调用方显式传入；源码50上限只是编码范围，不是本机安全力矩额定值。
- 支持分片收包、CRC错误后重同步，不复用原代码的100字节未初始化尾部拷贝；原始值与参考缩放值同时保留。
- 包含原库模式切换头的确定性零初始化编码。原 start_joint_sdk 只赋部分字段，其余栈字节未初始化；此处保持已赋值字段、其余清零。没有凭空计算新的模式包CRC。
- **该模式头不是作者实机抓包，更不是本机已确认的握手。** 需要对齐原C++结构并在后续受控硬件阶段验证；不在本包自动发送。

`joint_ctrl_protocol.h` 从原仓库原样复制。`verify_wire_layout.cpp` 仅在内存中生成模式头/样例力矩包，检查ARM64 GCC的位域、字节序与打包尺寸；不会打开串口。验证样例中的26只是测试值，不是下发指令或安全阈值。

原库硬件循环目标500Hz、策略目标100Hz，但均不是本机已验收的实际反馈频率。现有车体SDK约43Hz的Topic不是未来关节协议反馈速率的证明。原库ROS1/ros_control依赖、RobotStateHandle注册缺口、useVMC未初始化、空动作处理及超时/最终限幅仍需在ROS2执行端移植时处理。

## 板端离线字节验证

将压缩包上传到X3 `/root/`，解压：

```bash
/usr/bin/python3 -m zipfile -e /root/diablo_ros2_rl_port_20261024.zip /root/diablo_probe_ws
cd /root/diablo_probe_ws/diablo_ros2_rl_port
g++ -std=c++14 verify_wire_layout.cpp -o verify_wire_layout
./verify_wire_layout > wire_layout.json
/root/diablo_rl_venv/bin/python joint_protocol.py --verify-layout-json wire_layout.json | tee wire_check_result.json
/root/diablo_rl_venv/bin/python -m unittest -v test_joint_protocol
```

预期 CPP_PYTHON_WIRE_MATCH。仅证明字节编码与目标编译器布局一致，**不证明主控接受了模式切换/力矩协议**。

## 模型浮点优化对照

`benchmark_policy_runtime.py` 比较原模型no_grad、原模型inference_mode、freeze、optimize_for_inference四种CPU单线程路径。每种独立加载模型，检查同输入输出一致后测500次前向。重放真实影子首帧，还使用首末观测重复历史和少量固定随机扰动，后者不等于真实完整历史。

```bash
cd /root/diablo_probe_ws/diablo_ros2_rl_port
/root/diablo_rl_venv/bin/python benchmark_policy_runtime.py --model /root/diablo_x3_policy_probe_20261023/integrated_policy_3k.pt --shadow-report /root/diablo_probe_ws/rl_shadow_result.json | tee runtime_benchmark.json
```

不导入ROS、不打开串口，不修改/保存优化模型，不做量化。优化只在内存中进行；个别优化不支持或数值不一致会单独标为FAILED。测试集上一致不等于真实控制表现已验证，纯前向耗时也不等于完整控制周期。

## 下一集成阶段

1. 根据板端结果选择浮点推理路径，复测真实ROS输入的计时，必要时分离ROS接收与策略线程/进程；不直接把策略降成43/50Hz当作已验证部署。
2. 在原厂控制方式下核对多姿态反馈、关节顺序/符号/零位与IMU轴。
3. 完成ROS2关节执行节点、PD/VMC、唯一串口所有者与有效命令超时/限制，再进行模式切换及六关节接管验收。

本包无串口传输程序，也无任何动作发布者。Windows本地只完成CRC与原表对照、协议解析/边界测试；ARM64位域、Torch运行时优化仍须上述板端结果确认。

## 2026-10-24 板端验证补充

用户已在X3 GCC上通过 CPP_PYTHON_WIRE_MATCH：65B/18B/12B尺寸、模式头和样例力矩包均一致。仅验证编码/ABI，不证明模式包已被底盘接受。

PyTorch2.4.1 单线程、每路径500次中，优化路径mean0.633906ms/P99 1.061486ms/max1.377174ms，无前向超过10ms；相同十组输入与原始输出误差0。已将此路径加入ROS2影子脚本显式 `--runtime optimized`，下一步在真实ROS反馈下复测60秒。

## PD/VMC 数学核心

新增 `control_core.py`，无ROS、无串口、无定时循环。移植2×2串联腿雅可比、J转置虚拟力映射、原ROS1调用形式的误差差分PD、动作惯性、轮速控制与电机方向变换。积分增益原配置均0，未引入积分器。新增输入检查、几何奇异拒绝、显式每电机限幅与过期拒绝；不会把过期自动转换成“零力矩安全停机”，实际停机/模式回退仍需执行监督器和底盘实测。

误差差分D项在目标突变时可能产生首步冲击，测试明确保留并揭示这一行为；不能因协议编码能限幅就认为可直接上机。该控制核未与原control_toolbox二进制逐位对照，也未接执行器，最终需与训练控制律和本机标定统一。

本地雅可比有限差分、虚功一致性、PD保持/目标跳变、饱和/过期/异常拒绝测试通过；共8项协议/控制测试通过。X3运行循环、关节反馈与模式切换均仍待集成实测。

进一步对照用户训练仓库 `wheeled_bipedal_gym/envs/base/wheeled_bipedal.py::_compute_torques`，腿部训练D项为负测量速度阻尼，与原ROS1误差差分D项不同。因此控制核显式支持 `leg_d_mode="error_difference"`（原ROS1调用形式，默认，仅参考）和 `"measured_velocity"`（训练形式）。默认不悄悄改变参考实现；上机前必须按最终策略来源明确选择。新增训练形式数值测试后共9项测试通过，两种形式均未连接执行器。
