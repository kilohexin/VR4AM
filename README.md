# VR4Arm — 网页与VR机械臂控制

更新于 **2026 年 12 月 30 日**。当前工作分支为 `codex/ar60-continuity`。

本机手动入口 [AR200-start.cmd](AR200-start.cmd) 保留 [V1.1 动态分步现场基线](docs/v11-console-rejoin.md) `2fb74db8b14c`。上一次现场操作因姿态偏差终止。[V1.1 RC1](docs/v11-rc1.md) 独立组装，仅供离线验证。下文中的 AR60 为原冻结版。

**先看[交接清单、阻塞项和后续任务](HANDOFF.md)**，再看 [AR60 固定版本、重建与连续操控](docs/ar60-continuity.md)。 真机 AR 已完成轻物体抓取、搬运和放置。当前优先解决回位中断和短暂断流后的控制恢复，再优化高速跟随。

统一网页按环境提供 Docker VR 或真机 AR。Git 冻结点为 `1a30cd4`。AR60 已在真机触发多轴高速追赶。本分支收录 12 月 22 日的回位与断流修复，当前只完成离线验证。下方旧版脚本用于历史实验，不能用于识别或启动最新现场候选。

## 从这里开始

- [固定抓取姿态操作和仿真验收](docs/docker-fixed-grasp-2026-11-19.md)
- [11月19日外部遥操作调研与收敛建议](docs/teleoperation-research-and-recovery-2026-11-19.md)：DROID、OpenTeach、WebXR及同型号源码对照，当前瓶颈、终点跟随和降级方案。
- [11月19日开发现状报告](docs/project-development-report-2026-11-19.md)：本地／GitHub基线、源码集成缺口、当天定向回归、现存风险和分阶段交付建议；本轮未修改控制代码。
- [当前项目总览与接续说明](docs/project-overview-2026-11-06.md)：目标、能力、架构、入口、问题和开发顺序。
- [终点跟随候选及实际证据](docs/endpoint-follow-2026-11-06.md)：三次towardj更新、末点到位与保持。
- [难点、延迟及解决方案](docs/project-difficulties-and-latency-2026-11-05.md)：计算、调度、停止与真实端到端测量的区别。
- [完整时间线](docs/project-status.md)：最新记录在顶部，较早结论保留其历史边界。
- [仓库执行规则](AGENTS.md)。

## 架构与验证范围

| 层 | 职责 | 状态 |
| --- | --- | --- |
| 网页/WebXR | 半圆 Grip、伸缩升降、姿态切换、工具自转、X/Y 夹爪 | Docker VR 和真机 AR。真机夹爪长按预览、正常松键提交一次 |
| 最新端点邮箱 | 合并未发送目标、单在途、松手后保留最后已接受目标、未知隔离 | 已实现并有定向回归 |
| 原厂 towardj | 控制器规划连续更新的目标 | 真机已完成轻物体抓放，高速跟随与断流恢复仍在验证 |
| 笛卡尔PVAT | 整段路径与减速尾段规划、控制器所有权和反馈 | 研究/诊断保留，实时性能及完整实体执行未通过 |
| 自研模型/Fake | 显示和确定性故障测试，独立于官方Docker | 已有；接触物理引擎和负载效果未交付 |
| 真实机械臂 | 实体工具、夹爪、路径和停止验收 | 新连接/动作须具体范围及当天现场批准 |

原厂towardj不保证TCP直线运动。终点跟随中的松手表示停止更新并完成有限目标，不保证立即停在松手位置。诊断中的`holding`也不代替实际到位验证。

## 环境准备

Python **3.11+**；Node.js **22+**及npm；Windows实验室环境使用PowerShell。以下操作只安装或构建，不连接机器人：

```powershell
python -m venv .venv
.venv/Scripts/python.exe -m pip install -e "./backend[dev,real]"
Set-Location web
npm ci
node node_modules/vite/bin/vite.js build --config vite.teleop.config.ts --configLoader runner --outDir .tmp/v11-rc1-ui
Set-Location ..
```

`real` 是原厂 SDK 依赖组名称，安装不等于连接。上面的命令只生成候选网页。重建历史运行包还需[恢复两个冻结网页](docs/v11-console-rejoin.md#从本次归档恢复网页)，请勿覆盖现场包的 dist。编译运动学实验另需可选 `reference-speed` 依赖。

## 历史终点实验入口与验证

固定姿态 VR 入口使用 `--fixed-grasp-vr`，启动方式见[操作说明](docs/docker-fixed-grasp-2026-11-19.md)。以下是另一个独立的历史终点诊断，默认只预览。它需要已核对、独立、无映射端口、挂载或设备的固定原厂镜像实例。

```powershell
.venv/Scripts/python.exe scripts/check_docker_endpoint_follow.py --container <独立容器ID> --output .tmp/endpoint-check
```

加`--run`会驱动虚拟机械臂：一次虚拟准备、最多三次towardj、到位/保持检查及最多一次异常停止。它不接受真实地址；通过不代表真人VR、真实夹爪或大范围路径通过。

无需Docker的最近终点相关回归：

```powershell
.venv/Scripts/python.exe -m pytest backend/tests/control/test_endpoint_follow.py backend/tests/scripts/test_docker_endpoint_follow.py backend/tests/control/test_cartesian_pose_input.py backend/tests/control/test_vr_pose_reference.py -q -p no:cacheprovider
```

上述组合最近结果为46项通过。其他模块按改动运行定向测试；前端在`web`目录运行`npm test`、`npm run build`。

历史网页服务`run_lmaster_docker.py`、`start_docker_web.ps1`及其8773/8443入口仍保留，但**不自动使用新towardj方案**。`--pose-follow-vr`仍在连接前拒绝；不要去掉封锁恢复旧模式。原README中的详细命令和参数见[历史档案](docs/archive/README-before-endpoint-2026-11-06.md)。

## 源码导航

| 目录/文件 | 用途 |
| --- | --- |
| `backend/app/control/endpoint_follow.py` | 最新端点所有权；无SDK、IK或执行许可 |
| `backend/app/control/cartesian_*` | 笛卡尔参考、尾段、工具绑定及输入/主机调度研究 |
| `backend/app/robots/` | 原厂/Fake/Docker适配与读取、写入及故障隔离 |
| `backend/app/digital_twin/` | 仿真运行时和官方Docker身份检查 |
| `backend/app/commissioning/` | 有界诊断、路径与现场范围支持 |
| `web/src/ui/`、`web/src/xr/` | 网页和WebXR交互 |
| `scripts/check_docker_endpoint_follow.py` | 最新终点Docker独立诊断 |
| `scripts/real_robot_*`、`scripts/real_pvat_*` | 实体预览/诊断；不是默认体验入口 |
| `docs/` | 当前总览、时间线、设计计划及证据索引 |

## 数据与交付边界

源码、通用配置、测试和脱敏说明进入Git。真实本地配置、授权材料、原始日志、精确现场工具数据、TLS私钥、`.tmp`、虚拟环境和依赖目录保留本机，不上传。原始证据在说明中以本机路径及SHA256引用。

历史 `stop_unverified` 和未知结果不能用刷新、晚到回执或一次 IDLE 清除。不自动重试、复位或恢复 `stop_sys` 升级。已有轻物体抓放记录，尚无可保证的不同负载制动距离和端到端延迟上界。
