# 遥操作跟手与减抖技术对照

日期：2026 年 12 月 3 日。本文承接 [11 月 19 日的遥操作研究](teleoperation-research-and-recovery-2026-11-19.md)，聚焦连续抓放中的快移滞后、慢移波动和换目标前减速。

同类项目普遍让手部输入和机器人运动执行分别运行。手部输入更新意图，持续运行的控制层接收目标并保持运动状态。输入滤波、轨迹接续和视觉反馈分别解决不同问题。就 VR4Arm 当前数据而言，更值得验证的是机器人侧怎样接续速度，以及主机何时能稳定给出新目标。

## 项目的实际做法

| 项目 | 实现与证据 | 对 VR4Arm 的参考 |
| --- | --- | --- |
| DROID | Franka 的非阻塞遥操作更新正在运行的 Polymetis 控制策略中的期望关节角。相对手部位姿转换成目标，持续执行由机器人适配层负责。 [手柄输入](https://github.com/droid-dataset/droid/blob/main/droid/controllers/oculus_controller.py) · [执行源码](https://github.com/droid-dataset/droid/blob/main/droid/franka/robot.py) | 每次输入可以改变目标，运动状态由持续控制器维持。我们已做到发送新目标无需等旧目标到位。乐白接口对速度接续的保证需要单独查证。 |
| Open Teach | 论文报告 Quest 手部跟踪 90 Hz、遥操作链路最高 90 Hz。Franka 操作者源码有可选位置加权平均和四元数插值，以及独立的 `arm_control` 接口。 [论文](https://arxiv.org/html/2403.07870) · [Franka 操作者](https://github.com/aadhithya14/Open-Teach/blob/main/openteach/components/operators/franka.py) | 手部采样、目标转换和硬件执行分别计时。论文的最高频率属于其实现和平台，无法直接推算 LM3 的跟手延迟。 |
| Open-TeleVision | 用 SE(3) 插值平滑目标位姿，再以闭环逆运动学计算关节角。头部随动的立体画面主要帮助看清接触区域，减少操作者为观察而中断动作。 [论文 §III–IV](https://arxiv.org/html/2407.01512) | 位姿抖动宜在输入或逆解处识别。改变画面能影响操作体验，机械速度起伏仍需从运动反馈核验。本轮网页和头显交互沿用冻结版。 |
| GELLO | 用和目标机器人同构的机械主手直接给关节量，能感受姿态约束。作者对双臂任务做了与 VR 控制器、3D 鼠标的用户对照。 [论文](https://arxiv.org/abs/2309.13037) · [项目用户研究](https://wuphilipp.github.io/gello_site/#user-study) | 映射的可预测性也影响跟手。GELLO 的关节映射依赖专门主手，我们的半圆映射仍以现有操作冻结版为基准。 |
| UR 与 Franka | UR 的 `servoj` 用前瞻时间平滑在线关节目标，UR ROS 文档直接说明更长前瞻与更高延迟的取舍。Franka FCI 的实时运动接口提供滤波和速度导数限制，底层状态以 1 kHz 发送。 [UR 手册](https://www.universal-robots.com/manuals/EN/HTML/SW5_24/Content/prod-scriptmanual/all_scripts/servoj_qavt0-008lookahead_time.htm) · [UR ROS 参数](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/jazzy/doc/ur_robot_driver/ur_robot_driver/doc/hardware_interface_parameters.html) · [Franka FCI](https://frankarobotics.github.io/docs/doc/libfranka/docs/overview.html) | 这些控制回路可以在两次外部目标更新之间继续执行。频率和前瞻参数依赖其硬件接口，不能直接套给乐白的 `towardj`。 |
| MoveIt Servo 与 Ruckig | MoveIt Servo 将目标转换为连续控制指令，可使用限加速度和平滑插件。Ruckig 可以从当前位置、速度、加速度在线生成通往带非零速度目标的轨迹，并约束加加速度。 [MoveIt Servo](https://moveit.picknik.ai/main/doc/examples/realtime_servo/realtime_servo_tutorial.html) · [Ruckig 论文](https://arxiv.org/abs/2105.04830) | 如果减速源于反复接近位置终点，保留速度的运动参考更直接。需要硬件执行通道能够及时消费参考，还要验证原撤权和停止语义。 |

## 区分噪声、执行滞后与视觉滞后

- **输入有噪声时，按速度调整滤波。** 1€ Filter 接近静止时加强滤波，移动加快时减弱滤波以降低响应滞后。慢速噪声若确实来自手部输入，可以在同段录制中先比较静止抖动、反向延迟和边界退回。当前频繁出现的旧目标末端降速更接近执行层现象，一律加重输入滤波可能加大跟随滞后。 [1€ Filter 作者说明](https://gery.casiez.net/1euro/)
- **延迟要按来源拆开。** UMI 在策略执行中分别测量视觉观测、机器人反馈和执行延迟，用目标与实测轨迹的时间对齐来估计后者，同时丢弃已过期的动作。模仿式遥操作的人因实验也把运动开始前的滞后和执行速度不足分开。VR4Arm 当前记录的下发间隔、输入收到至 SDK 入场、反馈速度和 TCP 跟随滞后应分别报告。 [UMI 论文附录 A](https://arxiv.org/html/2402.10329#A1) · [HRI 延迟实验](https://graphics.cs.wisc.edu/Papers/2020/RMG20/rmg-hri2020.pdf)

## 对当前半圆 Grip 的结论

目前正式后端继续使用原来的 100 ms 规划节拍、自适应预读和小目标去重，仿真实测下发中位数约 110 ms。局部提前的目标仍是有限位置。乐白文档说明 `towardj` 会跟踪最新目标，但没有承诺换目标时速度连续。此次同段回放说明只对较快运动提前也受制于反馈准备和旧目标临近条件，无法作为稳定的减抖手段。 [乐白 `towardj` 文档](https://help.lebai.ltd/sdk/motion.html#关节跟随运动) · [本项目对照](project-status.md#12-月-3-日-仅较快同向运动时提前下发)

根据操作者此前的实测反馈，PVAT 从后续仿真和部署候选中移除。继续沿用 `towardj`，把输入到达、SDK 下发和末端速度变化分别对齐。离线对照以恒速同向和反向为主，记录响应时间、速度波动、TCP 轨迹误差及松手余程。其他项目的伺服方案只作为解释和测量手感的参考。 [项目现场记录](project-status.md)
