# 来源、许可与原始资料

- 底盘 ROS2 SDK 上游：https://github.com/DDTRobot/diablo_ros2 。复制自当前板端工作空间副本，未将本地状态冒充某个已核实的上游提交。SDK 内保留原 Apache-2.0 LICENSE。
- RL 参考上游：https://github.com/L-SY/diablo_rl_deploy ，本次参考提交 `5f00793d15195ca8590c3dcca4350cfabd0551d3`；候选模型原路径为 `diablo/models/integrated_policy_3k.pt`。
- RL Python 协议、控制数学组件和探针是 ROS2 适配准备及验证资料，原作者协议头和出处已保留。未把 SDK 的许可自动套用到其他来源文件；使用、再分发各来源文件时需遵守相应权利与许可条件。
- 高德与 GNSS 服务另仓维护：https://gitee.com/xianzhe114/amap_nacigation_ws 。不属于本次底盘源码发布范围。

实测资料的原始日期位于文件名、README、JSON 和 source_manifest 中，目录采用稳定名称。README 中的历史“待验收”描述可能早于后来实测 JSON，当前状态以顶层 README 和可核查结果共同判断。
