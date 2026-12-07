# LM3 真机部署与首次实验流程

## 仿真与真机共用连续跟随（2026-12-02）

统一网页的 `/teleop/` 提供「官方仿真」和「真机」两个入口，入口页本身不建立控制连接。两个选项加载同一构建。仿真入口转发至本机 8780，真机入口转发至本机 8769。真机服务仍用独立的现场批准材料启动。在头显打开真机页面，点击「连接真机」取得控制权，再进入现场 AR。浏览页面本身不占用控制权。

真机 `--continuous-sweep` 接入 Docker 的同一跟随循环。现场 AR、Grip 握持归零、半圆左右扫动、伸缩和升降同时可用。松手停止更新，已接收的最后目标到位后可重握。相同网页提供关节速度、加速度和 0.5–2.0 倍的手柄倍率，步进 0.1 倍，默认 1 倍。速度和加速度档位按现场配置上限显示，默认分别为 1.5 rad/s 和 5 rad/s²，低于默认的现场上限优先。

真机用实测工具 TCP、保存的准备姿态和现场绝对工作区。保存姿态定义半圆工作区和工具朝向。第一次 A 只解锁。经批准的 `--prepare-to-ready` 会话在第二次 A 下发一次固定准备位 `movej`，请求 0.05 rad/s、0.2 rad/s²。到位容差为 0.001 rad，任务须完成、控制器须处于 IDLE，实际和目标反馈须持续满足静止判据至少 300 ms，之后才开放 Grip。没有选用该模式时，第二次 A 仍只确认已经到位。受限方向可以沿边调整或向内退。

回位模式绑定本轮零写入采集的起点与原保存目标，预览和下发前均核对模型路径。首次 SDK 连接须在批准材料有效期内，同一连续会话没有固定时长。回位额度为一次，夹爪额度为零。回位或到位确认失败时 Grip 保持锁定，沿用原停止和未知结果处理。模型仅核对 TCP 与关节包络，现场须确认整段连杆、工具和线缆净空。前后监测仍用同一网页、半圆 Grip 和参数选项。

连续真机入口立即发送原 `stop_move`，等待回执最多 1000 ms。收到回执后，在原 500 ms 窗口内核对连续 300 ms 的停稳反馈。退出会话时给现有停止收尾最多 2 秒，以容纳两段检查。超时继续保留原故障锁存，其他真机入口仍使用各自原期限。

从仓库根目录生成只读的启动预览：

```powershell
.venv/Scripts/python.exe scripts/run_finite_position_web.py --continuous-sweep --config <现场连续跟随配置> --reference-survey <只读雅可比结果> --ready-pose <批准的准备位快照> --web-directory <共享网页构建目录> --output .tmp/<新会话结果目录>
```

若该轮明确批准第二次 A 回准备位，离线预览和随后启动都加入 `--prepare-to-ready`，只读参考使用该轮实际起点的结果。批准语句使用 `I_APPROVE_ONE_READY_MOVEJ_AND_REAL_TOWARDJ_GRIP_SESSION`。

从仓库根目录核对并启动共享网页。实验电脑使用有现成入站 TCP 规则的 Node，代理也需要访问实验室网卡的进程权限。无 `-Start` 时只核对文件和构建哈希。既有代理在用时，应先核对占用者和会话状态。头显从同一站点的 `/teleop/` 选择运行环境。

```powershell
.\scripts\start_lab_teleop_proxy.ps1 -LanAddress <实验电脑内网IP> -WebDirectory <共享网页构建目录> -LogDirectory <本轮日志目录> -Start
```

离线检查使用注入的 SDK 替身覆盖了同握持多个目标、持续变化的输入与并发网页状态观察、混合轴动作、边界横移和回退、松手后到位。测量对象为软件链路和模型。实体控制器的目标接收、负载表现和松手后的实际位移须在现场确认。

### 操作者确认净空后回准备位（2026-12-07 离线候选）

在本轮获准使用简化回位时，预览增加 `--operator-confirmed-ready-return`。该选项与旧回位模式及 35 ms 订阅互斥。操作者确认整条回位路径净空后，第一次 A 解锁，第二次 A 请求回保存的准备位。程序从当前静止姿态发一次 `movej`，由控制器规划关节运动。Grip 的 TCP 工作区仅在准备完成、开放 Grip 时核验。已在准备位时，第二次 A 只读核对，持续确认停稳至少 300 ms 再开放 Grip。

回位时按 B 走现有停止验证。同一会话只有停稳确认通过、操作者重新按两次 A，才会收到新的回位请求。原有未知结果故障仍保留。离线预览不建立连接，也不沿用历史批准材料。

### 下一轮 AR 顿挫验收与零新增查询采样

到场确认后先按本页只读预检核对当前状态、工具和准备位。使用已确认的统一网页构建与现场配置生成新的 `--continuous-sweep` 预览，并按本轮明确批准的准备方式选择回位选项。选择旧固定路径模式时，使用刚采集的反馈核对至原准备位的路径。省略 `--record-kinematics`，预览应只有一个连接、无额外运动学订阅。现场确认后才生成有效期内的批准材料并启动。AR 地址按实验电脑到场时的网卡地址核验，继续使用 8446。

操作者使用统一网页的「真机」选项并进入现场 AR。准备完成后，用现有 Grip 操作观察慢速同向移动、连续扫动、反向和松手重握，可记下最明显顿挫的方向与先后。参数沿用确认版。停稳与断连的原有收尾规则继续适用。

会话结束后，从 `web-result.json` 取本轮 `log_session_dir`，对已关闭的 `session.jsonl` 导出逐次明细：

```powershell
.venv/Scripts/python.exe scripts/align_sweep_kinematics.py --owned-feedback <本轮-session.jsonl> <本轮结果目录>/towardj-owned-feedback.csv
```

导出保留每次 SDK 下发和回执边界，按完整读取窗口与任务 ID 选取下发前后的进度反馈，优先使用原有 `get_kin_data` 的起止标记。每份反馈包含六关节实际速度、目标速度及到上一个已回执同次握持目标的 TCP 和关节距离。样本缺失、无旧目标和未确认的写入会在表里保留对应行和空值。旧日志缺少精确 RPC 时间时标记为整组读取窗口。该工具仅在会话外读取日志。

### 真机 AR 完整抓取候选（2026-12-04）

在连续跟随预览中额外选择 `--grasp-controls`，采用只更新了真机 XR 输入接线的统一网页构建。它保留一个 SDK 连接，与 35 ms 订阅互斥。批准材料单独绑定本轮夹爪、自转和切换权限。原夹爪额度为 100 个目标，使用现场配置中不超过 30% 的力。姿态切换最多 12 次 `movel`，沿用原故障收尾与未知结果锁存。

| 原头显操作 | 真机候选行为 |
| --- | --- |
| 右 Grip | 当前位置归零，按原半圆映射与节拍扫动、伸缩、升降 |
| 左 X / Y | 渐进打开／闭合。松开 Grip 并等手臂停稳后操作，可随时松开按键停止更新夹爪目标 |
| 长按右扳机 | 单向工具轴自转。按原 `towardj` 节拍续发，局部逆解补偿偏心 TCP，松开完成末次已接收目标 |
| 按右摇杆 | 在正前方附近、手臂停稳且模型判定可达时，原地切换水平侧抓与垂直下抓 |

原保存准备位在归档工具模型上无法完成整段原地切换。保留原准备位、初始工具滚转与工作区，在正前方的内侧找到了模型上可双向切换的位置。切换到任一抓取预设时，将夹爪对齐为左右开合。现场实际切换点需按当前工具、台面及连杆净空确认。每次切换先校验连续的局部逆解、原厂逆解的中点与终点分支及新鲜起点，然后一次固定 TCP 的笛卡尔 `movel`。监测离开已验证姿态路径、关节分支或 TCP 漂移时沿用原异常收尾。闭爪与手臂动作串行，松手重握后继续搬运，不要求重新选择抓取姿态。

替身整链已跑过侧抓切下抓、闭爪、自转、重握平移、开爪和切回。现场实机仍需先空载确认开合方向、旋转和切换，再确认轻物体抓取与搬运效果。模型计算不验证外部碰撞、物体持握或制动。逐次 `towardj` 日志区分平移和工具自转，采样沿用现有控制读数。

实际验收中，从下发到控制器首次报告 `FINISHED` 约 7.2 秒，到开放 Grip 约 53.3 秒。用原日志回放，放宽后的判据约在 7.7 秒通过。独立回位以控制器任务完成、IDLE、实际关节距准备位 ≤0.005 rad、目标关节距准备位 ≤0.001 rad、反馈速度 ≤0.02 rad/s 和 300 ms 内相对首样本关节漂移 ≤0.001 rad 判定停稳。适用于 `--bind-ready-return-path`，首写仍绑冻结起点，沿途仍核对路径和模型。最终开 Grip 前用同一静止基准复查漂移。

真机抓取候选在夹爪 SDK 入口后等待同一调用回执。回执耗时随所有权日志记录，松键只撤销后续请求。页面等待状态读数期间，WebSocket 仍能处理其他消息。显式停止或退出时若已下发的夹爪结果仍不可知，保留未知结果并沿用停止处理。只剩夹爪结果未知时，页面保留末次反馈的原始时间和故障，实际停止核验仍读取控制器。停止日志分别记录机械臂静止反馈和阻止整机确认的未知方法。实测故障中第二次夹爪调用触发了应用的 200 ms 期限，`stop_move` 回执约 4.5 ms，程序仍无法确认夹爪结果。该原始故障保持原判。

### 连续扫动的工作区边界与重复停止

连续真机跟随在现场 TCP 配置边界内留 4 mm 指令余量。手柄继续向外时该方向的目标夹在操作边界，切向移动和回退继续计算。实际反馈已在余量内时，目标可沿边或向内，重握的零位不会额外生成向内目标。原配置边界仍用于实际反馈及关节插值检查。现场曾记录目标临近下限时实际 TCP 最大低出旧下限 2.26 mm。余量在该次观测基础上选取，其现场表现待验收。

同一已确认的停止事务再次检查时沿用原回执。如果控制器当前仍报告静止，但位置相对旧静止样本有小幅改变且原窗口已过期，使用这次的首个静止样本重新观察。不追加停止写入。原持续静止要求、速度判据、已锁存故障和未知结果继续生效。

### 回位时各轴可独立推进

现场降低 Z 下限后的验收已打开 8446 并执行一次回位。在下发后约 1.235 秒，控制器实际关节位置离共同比例关节插值约 0.00515 rad，超过旧路径判据的 0.005 rad。程序触发停止并确认停止，随后一轮状态读取超时导致会话退出。该轮 Grip 和夹爪写入为零。

下一次有回位的预览可在 `--bind-ready-return-path` 上增加 `--independent-return-progress`。每个关节可在冻结起终点之间独立推进。预览先用理论 TCP 位移上界核验整个关节区间，任何未核验的部分都会拒绝预览。运行时核对实际和目标关节、TCP 与模型的一致性，并保留到位和静止检查。已确认停止且当前无运动义务时，短暂头显断流只撤销本地操控权限。冻结日志的 22 组回位反馈均通过新路径核验，最后一组在旧路径判据下失败。现场回位和抓放仍待验证。

第二次 A 先读取当前准备位。当前实际和目标反馈已满足准备位条件时，只核对并开放 Grip。如果需要回位且会话额度尚可用，才检查冻结起点并下发唯一一次回位。后续在同一会话重新解锁时会重新读取准备位，并用开放 Grip 前的又一次新鲜反馈复核。一次回位已进入 SDK 后，离开准备位会拒绝第二次回位，保持 Grip 关闭。

同轮离线准备了真机 XR 夹爪长按候选。目标变化由约每秒 15% 调到 45%，每个增量最多 6 个百分点，同时仍只等待一条夹爪调用的回执。实际速度和顿挫取决于控制器反馈与回执，这个候选需要头显实测。

## 半圆 Grip 首轮候选（2026-12-02）

Docker 基线对应标签 `docker-vr-20261202`。真机候选在独立的 `run_finite_position_web.py --arm-sweep` 入口使用相同的手柄角度、伸缩和升降映射，倍率 1×。每次握持以当前位置开始，三个方向可同时输入。松开只完成已经进入 SDK 的有限步，下一次握持重新取零。每次下发前重新核对最新方向、连接、授权和反馈。

首轮保持工具相对机械臂的俯仰及滚转，随底座一起转向。已核对的现场 TCP 盒和软关节限位决定可动范围。每步最多 2 mm，关节速度和加速度沿用既有有限位置上限，分别为 0.05 rad/s 和 0.2 rad/s²。解锁后的准备按钮只读核对保存姿态。每次握持最多一步，总计最多 7 步、会话最多 5 分钟。规划估算上限 3.5 秒，实际到位期限 5 秒。夹爪目标和姿态切换留到对应的现场阶段。

### 到场只读预检

现场确认机械臂与夹爪静止、控制器 IDLE、工具和标定状态、其他控制端已退出，操作者和观察员可触及急停。首次动作范围应覆盖准备及每个测试方向的连杆、工具与夹爪净空。先用本机私有只读配置生成预览。运动学预览沿用 0.05 rad/s、0.2 rad/s² 的配置上限和 0.01–0.08 s 的接口配置范围。

```powershell
.venv/Scripts/python.exe scripts/real_robot_readonly_state.py --config <只读配置> --include-velocity-factor
.venv/Scripts/python.exe scripts/real_robot_readonly_kinematics.py --config <只读配置> --survey jog-jacobian --output .tmp/<新只读结果目录>
```

状态预览列出允许的方法和配置摘要。运动学预览绑定源码、配置、SDK、目标和输出范围，可以取得后续执行入口所需的 13 次 FK、工具与雅可比证据。只有现场批准后才生成有效期内的执行材料。收尾确认返回完整、未知读写为零、工具与关节反馈一致、SDK 连接释放，并由现场人员确认全程静止。若参考姿态、速度比例或工具匹配失败，先保留结果并查明原因。

### 独立头显入口预览

读取现场批准的准备位快照，使用刚完成的只读雅可比报告及同目录的 `admission.json`，再以现场实测参数生成真机预览。头显使用已构建的此版本网页和单独核对的现场 HTTPS 入口。仿真继续由其独立服务提供。

```powershell
.venv/Scripts/python.exe scripts/run_finite_position_web.py --arm-sweep --config <现场有限位置配置> --reference-survey <只读雅可比结果> --ready-pose <批准的准备位快照> --web-directory <独立真机网页构建目录> --output .tmp/<新真机结果目录>
```

预览绑定站点配置、源码、模型、网页文件和作用域。现场根据只读结果确认首次动作范围，再单独批准运动。连接后先检查空载静态状态和准备，再分别测试左右、伸缩、升降、合成动作和松手。首次实机验收记录实际反馈、到位和断连收尾；历史停止未确认仍保留。

头显连接已批准的真机半圆入口后，选择「进入现场 AR」。透视画面沿用 Docker 演练时的界面，右下角标明「真机反馈」并同步关节和夹爪的回传状态。按 A 解锁、再按 A 只读确认准备位，右 Grip 操作沿用该会话的动作范围。

### 首轮 Grip 日志与离线修复

首轮动作记录中，最后一帧握持到 `position_input_expired` 为约 109 ms，未收到对应的松手帧。原日志在有限位置分支未记录头显心跳，因此无法从该轮区分 XR 渲染、网络和后端调度。唯一完成规划的尝试从首个移动输入到规划记录用了 469 ms，31 ms 后松手撤销了目标，当轮原厂 `movej` 为零。

只读规划继续核对作用域、连接、记录状态和反馈，并保留原厂 IK、五点 FK 和写前重读。文件身份扫描集中到实际写入之前，已下发动作的观察阶段沿用完整检查。规划日志新增快照、IK、五点 FK、路径核验和写前重读各段耗时。收齐两个有效移动样本后才开始首步规划，减少起手的短暂偏向造成的撤权。

短暂的网页反馈空档不再中断已有且跟踪有效的握持。起步仍需新鲜网页反馈，下发仍需新鲜手柄和 SDK 反馈。仅在同一头显心跳有效、控制器报告空闲、无已进入的动作且无未知结果时，有限输入过期才转为「请松开后重新按住」。运动中确认的输入过期进入原故障流程，随后到达的松手帧不能覆盖该故障。日志新增握持和头显心跳各自的年龄。

使用原握持序列、理论模型和注入延迟的 SDK 替身回放。旧扫描频率下三次均在松手前未下发，新版三次均只下一步，从首个非零输入到替身 SDK 入口为 414–440 ms，松手后到位。提前松手为零动作。该时间尚未在真机测量。

现场已批准启动后，HTTPS 可使用现有 Vite 预览配置转发 `/ws` 到本机 8769。使用预览锁定的同一构建目录。从 `web` 目录执行，`<实验电脑内网 IP>` 由现场确认，头显浏览器需信任该站点以启用 WebXR。

```powershell
$env:VITE_TELEOP_PROXY_PORT = '8769'
npm exec vite -- preview --outDir <真机网页构建目录> --host <实验电脑内网 IP> --port 8446 --strictPort
```

本文用于乐白 LM3、原厂 LMG-90 夹爪和 Meta Quest 3 的首次真机接入。默认运行模式仍是模拟器；只有本地配置、环境确认、后端预检、WebXR Grip 松开门和单控制端所有条件同时满足，真机才可能接收运动命令。

首次实验不要求眼在手外相机，也不要求相机标定。相机与时间同步接口继续保留，完成安全、稳定的遥操作后再接入 Gemini 330。

当 LM3 或 Quest 暂不可用时，推荐先完成 [无真机离线实验演练](offline-rehearsal.md)，用 `LEBAI_FAKE / SIMULATION` 复核当前软件路径。离线报告始终是 `hardware_verified=false`，不替代本流程中的真实 SDK、方向、延迟、停止距离、急停和夹爪负载检查，也不授权直接进入 `control`。到达现场后仍从第 2 节的 `mode: readonly` 和第 4 节的零写入只读预检开始。

当前 Task 9 冻结点的完整 PC 浏览器演练仍为 **pending/failed**：Fake 准备位姿已在 `11.488 s` 内通过，但平移阶段的一次 `399.063 ms` 帧空洞触发了预期的 stale 停止，后续阶段未完成。该状态不改变现场流程；即使未来离线浏览器演练通过，也仍必须从 `readonly` 开始并完成全部八项真机检查。

2026-09-23 更新：`virtual-lm3`、`LEBAI_FAKE` 与离线聚合验收门已在主机端运行通过；三份报告的 `hardware_verified` 均为 `false`，聚合报告 `browser_smoke=pending`。实验室 R44 Quest + Fake 演练确认 XR 控制链，但以 `singular_configuration` 和 `control_overrun` 故障收尾；R45 真机只读链路阻止了运动、夹爪指令，也再次记录 `control_overrun`。两轮均不覆盖运动后的停止异常，不得填作 VR 真机运动通过。

## 0. 必须遵守的边界

- 不在无人值守、急停不可达或工作区不清空时运行真机。
- 首次只读预检必须先于 control 模式。
- `real-robot.local.yaml`、机器人 IP 和现场测得参数不得提交到 Git。
- 不猜测 TCP、Home、软关节限位、启动 TCP 包络或夹爪幅值方向。
- 每次 smoke 进程只测试一个轴，观察员确认方向和停止后才能测试下一轴。
- Quest 控制时关闭 PC 控制网页，保持单一控制连接。
- 测试结果只有实际操作者可以在验收报告中勾选；自动测试不能代替真机验收。
- 离线演练通过也不能勾选任何真机待验证项；`hardware_verified` 必须保持 `false`，直到现场清单由实际操作者完成。

## 1. 从私有 GitHub 仓库部署

以下 `<...>` 都是必须由操作者替换的占位符，不可原样执行。私有仓库需要先在服务器配置 GitHub 登录或 SSH/令牌凭据。

Linux：

```bash
git clone https://github.com/kilohexin/VR4AM.git
cd VR4AM
git checkout codex/offline-rehearsal
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -e "./backend[dev,real]"
cd web
npm ci
npm run build
```

PowerShell：

```powershell
git clone https://github.com/kilohexin/VR4AM.git
Set-Location VR4AM
git checkout codex/offline-rehearsal
py -3.11 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -e ".\backend[dev,real]"
Set-Location web
npm.cmd ci
npm.cmd run build
```

若该功能分支之后已合并到主分支，应将 `git checkout` 的值替换为实验负责人确认的分支或提交号，并把实际提交号写入验收报告。

## 2. 建立现场本地配置

从仓库根目录复制模板：

```powershell
Copy-Item .\config\real-robot.example.yaml .\config\real-robot.local.yaml
```

首次保持：

```yaml
backend: lebai
real_robot:
  mode: readonly
```

必须在 L Master、官方 SDK 只读结果和机械臂铭牌/说明中核实并填写：

- LM3 局域网 IP；
- 原厂 LMG-90 的 `get_tcp()` 六个值；
- 经现场批准的 `home_q`；
- 经现场批准、无碰撞且避开 J3/J5 零位的 `teleop_ready_q`；
- 六轴软限位和限位余量；
- 当前初始姿态允许的 TCP 三轴启动包络；
- TCP 对比容差；
- IK 相邻解连续性阈值与跟踪误差包络；
- 夹爪开/闭幅值方向。

LM3 的 IP 写在 `config/real-robot.local.yaml` 的 `real_robot.ip`，该文件只保留在实验室电脑，不提交 Git。当前乐白 Python SDK 连接入口只接收机器人 IP，项目没有额外配置“机械臂端口”；`8000` 是本项目 FastAPI/WebSocket 后端端口，`5173` 是本项目 HTTPS 前端端口，二者都不是 LM3 控制端口。

真机控制页面显示的是 SDK 状态驱动的 3D 机械臂模型、TCP、关节和诊断数据；当前版本没有接入相机视频，也不是 Quest 透视 MR。首次现场测试应由操作者直接观察真机，并安排独立观察员守在急停旁。MR 透视与外部/腕部相机叠加属于后续阶段，不能作为当前安全观察手段。

`expected_tcp` 是工具 TCP 配置，不是当前末端实时位置。LMG-90 虽是标配，也必须用 `get_tcp()` 核对，不可凭外观猜测。

`home_q` 与 `teleop_ready_q` 的职责不同：Home 是安全回位点，可以不是笛卡尔遥操作的理想起点；`teleop_ready_q` 是进入平移/旋转测试前由操作者显式执行的准备姿态。程序不会在连接真机时自动移动。配置加载会拒绝距离 J3 或 J5 零位小于 5° 的准备姿态。2026-09-01 现场已验证的候选值为 `[0.0004, -1.5681, 0.2520, -1.5722, 0.4017, -0.0011]`，再次使用前仍须由现场操作者确认周围无碰撞风险。

确认本地文件不会进入提交：

```powershell
git status --short
```

## 3. 现场网络与物理准备

1. LM3、实验服务器和 Quest 3 位于同一可信局域网；关闭访客网络和 AP/客户端隔离。
2. 记录机器人、服务器和 Quest IPv4；从服务器 ping 机器人并记录延迟。
3. 确保 LM3 急停按钮可立即触及，并安排一名独立观察员。
4. 清空机械臂最大可达空间；首轮不放置易碎、尖锐或较重物体。
5. 首轮把 TCP 速度、加速度、相对平移和相对转角保持为模板中的保守值。
6. 启动姿态应位于填写的软关节限位和 TCP 启动包络内。

## 4. 零写入只读预检

从仓库根目录运行：

```powershell
$env:VR4ARM_CONFIG = "D:\path\VR4AM\config\real-robot.local.yaml"
python .\scripts\real_robot_preflight.py `
  --config $env:VR4ARM_CONFIG `
  --output ".\logs\preflight.json"
```

Linux：

```bash
export VR4ARM_CONFIG="/path/to/VR4AM/config/real-robot.local.yaml"
python scripts/real_robot_preflight.py \
  --config "$VR4ARM_CONFIG" \
  --output "./logs/preflight.json"
```

合格条件：

- 进程退出码为 0；
- 报告中 `complete` 为 `true`；
- `preflight_ready` 为 `false` 且原因是 `real_robot_readonly`；
- TCP 对比通过，机器人为 IDLE，无运行任务和急停原因；
- 实际关节和 TCP 位于配置的启动安全范围；
- 报告包含实际 q/qd/qdd、TCP、夹爪、能力和 SDK 延迟；
- 机器人、夹爪没有动作。

只读模式本来就不能显示为“允许运动”。不要为了让 `preflight_ready` 变成 `true` 而把只读模式改成 control。

保持只读模式运行后端进行五分钟观察：

```powershell
$env:VR4ARM_CONFIG = "D:\path\VR4AM\config\real-robot.local.yaml"
Set-Location backend
python -m uvicorn app.main:app --host 127.0.0.1 --port 8000
```

打开 `http://127.0.0.1:8000/health`，应看到：

- `backend: "LEBAI"`；
- `real_robot_mode: "readonly"`；
- `real_robot_enabled: false`；
- `preflight_reason: "real_robot_readonly"`。

## 5. 切换 control 与当前 `+roll 1°` smoke

只有验收报告中“只读阶段”和物理安全项全部通过后，才把本地 YAML 的 `mode` 改为 `control`。

PowerShell：

```powershell
$env:VR4ARM_REAL_ROBOT_CONFIRM = "I_UNDERSTAND_REAL_ROBOT_MOTION"
python scripts/real_robot_smoke.py prepare --config $env:VR4ARM_CONFIG --confirm I_UNDERSTAND_REAL_ROBOT_MOTION
python scripts/real_robot_smoke.py rotate --config $env:VR4ARM_CONFIG --axis roll --angle-deg 1 --confirm I_UNDERSTAND_REAL_ROBOT_MOTION
```

Linux：

```bash
export VR4ARM_REAL_ROBOT_CONFIRM="I_UNDERSTAND_REAL_ROBOT_MOTION"
python scripts/real_robot_smoke.py prepare --config "$VR4ARM_CONFIG" --confirm I_UNDERSTAND_REAL_ROBOT_MOTION
python scripts/real_robot_smoke.py rotate --config "$VR4ARM_CONFIG" --axis roll --angle-deg 1 --confirm I_UNDERSTAND_REAL_ROBOT_MOTION
```

当前现场动作严格限定为两个独立进程：先执行一次 `prepare` 并核对实际关节到达
`teleop_ready_q`，再只执行一次 `+roll 1°`。保存完整日志后立即停止本轮并把配置
改回 `readonly`，不得接着测试 `-roll`、`±pitch`、`±yaw`、`+z`、Quest 真机
连续遥操作、速度提升或 PVAT 频率调整。只有主机端复核新会话后，才会给出下一
个单动作指令。

截至 2026-09-02，`+x/-x/+y/-y/-z` 平移已取得现场通过记录；`+z` 仍因准备
位形接近工作空间/IK 边界而暂停。此前 `+roll 1°` 日志暴露的是完整 IK 目标相对
实际关节的跟踪积压，不是机械臂单帧实际跳动相同角度。本次复测用于验证新的
连续性/跟踪分离与回压策略，不能扩展为多轴验收。

脚本仍会拒绝超出配置边界、确认词错误、readonly 配置、非 IDLE、TCP/Home
缺失或预检失败的运动请求。

平移/旋转成功输出额外包含 `requested_displacement`、`reached_displacement`、`settled_displacement` 和单位，用于区分“满足释放条件”与松开 Grip、稳定停止后的最终位移。平移动作还输出 `reached_cross_axis_drift_m`、`settled_cross_axis_drift_m` 和 `max_cross_axis_drift_m`。释放前必须同时满足目标轴误差与两个正交轴漂移不超过 `0.5 mm`，并且已有运动学日志中的 `max(|actual_qd|)` 不超过配置的 `home_velocity_tolerance_radps`（默认 `0.02 rad/s`），以上条件连续保持 `home_stable_ms`（默认 `300 ms`）。若目标轴曾经到达但正交轴在超时前始终没有收敛，命令以 `smoke_cross_axis_not_settled` 失败；位置已经收敛但关节速度未在超时前持续稳定，则以 `smoke_velocity_not_settled` 失败。两种情况都不会把运动中的中间姿态记为成功。`max_cross_axis_drift_m` 仅记录路径中的峰值，本次修复不会把关节空间路径改成笛卡尔直线。

若准备姿态未执行或当前 J3/J5 过于接近零位，笛卡尔预检会以 `singular_configuration` 拒绝且不发送 IK/PVAT；只有显式 `prepare` 和 `home` 可在其他安全检查全部通过时从该状态执行关节运动。

真机快照读取与命令新鲜度使用同一预算关系：完整 SDK 快照读取最多 `300 ms`，命令发送门槛再保留一个状态采样周期（`state_hz=25` 时总计 `340 ms`）。读取、锁等待与 IK 的短时抖动在该范围内不会误报 stale；在发送 IK/PVAT 前超过总门槛仍会以 `robot_state_stale` 拒绝，不会取消陈旧状态保护。

现场本地配置不会随 Git 更新。拉取本次代码后，必须手动在
`real_robot.control` 中确认以下两项同时存在：

```yaml
max_joint_step_rad: 0.05
max_joint_tracking_error_rad: 0.25
```

缺少新字段、跟踪包络小于连续性阈值或大于 `0.50 rad` 时配置会失败关闭。
`max_joint_step_rad` 现在只表示相邻两个完整 IK 解的最大轴差，用于识别解分支
跳变；`max_joint_tracking_error_rad` 表示完整 IK 解相对最新实际关节的最大允许
积压。`0.25 rad` 不代表关节可以一次跳动 `0.25 rad`。

实际 PVAT 点仍先按 `max_joint_speed_radps=0.15` 对完整六轴速度向量同比例
缩放，再按 `max_joint_acceleration_radps2=0.5` 对速度修正向量同比例缩放。
以 `pvat_horizon_s=0.08`、静止起步为例，第一个 PVAT 点最大只前进
`0.0032 rad`。该方式保持关节向量方向，但不承诺 TCP 路径是严格笛卡尔
直线。

每次 `pvat_sent` 的 `pvat_mode` 有三种：`advance` 表示完整请求已安全推进；
`interpolated_advance` 表示原请求的相邻解不连续，经过最多两次 Cartesian
插值重求解后推进了较近目标；`catch_up` 表示新目标连续但真机积压过大，本
周期只追赶最后已接受完整解，不推进 TCP/IK 历史。`catch_up` 会伴随 best-
effort 的 `ik_tracking_backpressure` 诊断，并在 HUD 复用“运动连续性边界”软
提示；它不累计 `ik_failure_persistent`。

当候选被关节限位、真实解分支跳变或关节速度保护拒绝时，`session.jsonl`
仍会写入 `ik_candidate_rejected`。日志中的 `solution_step_rad` 应与
`tracking_error_rad` 分开解释，不得再把 `solution_q-actual_q` 全部当作单帧
关节跳变，也不得仅凭一次离线整角度 IK 探针继续放宽阈值。

当前准备姿态的 `+z` 方向仍需单独处理：现场记录显示该方向接近工作空间/IK
边界，不得通过继续放大任一 IK 阈值来掩盖。

若方向错误、抖动、意外转动或停止不完整：

1. 立即按急停或使用现场批准的停止方式；
2. 不运行下一轴；
3. 将 YAML 改回 `readonly`；
4. 保存会话日志并在验收报告记录现象。

## 6. Quest 真机遥操作

本节是后续阶段说明，**不是当前的真机运动授权**。截至 2026-09-23，现场已在运动后 Grip 松开停止和静止 `IDLE` 下单次 `stop_sys` 两种场景分别记录到毫米级非预期位移；随后恢复 `IDLE` 的只读预检通过，也没有消除历史物理偏移。连续 Quest 真机遥操作会反复经过 Grip 松开停止路径，因此不能用只读预检通过或 Fake 演练通过代替该路径的受控验证。此时可继续使用 Quest 控制仿真机械臂。

后端仍只监听服务器回环地址：

```powershell
$env:VR4ARM_CONFIG = "D:\path\VR4AM\config\real-robot.local.yaml"
$env:VR4ARM_REAL_ROBOT_CONFIRM = "I_UNDERSTAND_REAL_ROBOT_MOTION"
Set-Location backend
python -m uvicorn app.main:app --host 127.0.0.1 --port 8000
```

第二个终端：

```powershell
Set-Location web
npm.cmd run dev -- --host 0.0.0.0
```

Quest 打开 `https://<SERVER-LAN-IP>:5173/`。Vite 通过同源 `wss` 把 `/ws` 代理到同机 `127.0.0.1:8000`；不要把后端 8000 暴露到局域网。

首次访问会出现开发证书警告。只有确认地址确为本实验服务器后才接受证书。Windows 防火墙仅允许可信专用网络访问 TCP 5173；Linux 可按现场网段限定来源，例如：

```bash
sudo ufw allow from <QUEST-SUBNET-CIDR> to any port 5173 proto tcp
```

`<SERVER-LAN-IP>` 和 `<QUEST-SUBNET-CIDR>` 必须替换为现场值。

操作顺序：

1. 关闭 PC 控制网页，只保留 Quest 页面。
2. 确认 HUD 显示 LEBAI/control、预检通过且没有故障。
3. 完全松开 A、B、Grip 和 Trigger。
4. 短按 A 请求解锁，等待后端确认。
5. 按住 Grip 在当前手柄/TCP 姿态建立零位，再缓慢平移。
6. 松开 Grip，机械臂必须停止；重新按住 Grip 会从当前 TCP 重锚定。
7. 先验收平移，再单独验收 roll/pitch/yaw，最后才做轻物体夹取。
8. B 的第一次操作用于停止；Home 只能在停止且 Grip 松开后请求。

## 7. 失联、停止和关机

下列事件必须停止并锁定：Grip 松开、Quest 页面关闭/刷新、XR 隐藏、跟踪丢失、WebSocket 断开、Wi-Fi 丢失、后端关闭或记录器不可用。

正常结束：

1. 松开 Grip；
2. 等待 HUD 显示已停止；
3. 退出 VR 并关闭 Quest 页面；
4. 在后端终端按 `Ctrl+C`；
5. 等待后端完成 stop、disconnect 和日志关闭后再断电。

当前生产策略仅自动请求 `stop_move`，不再因停止未确认而自动升级调用 `stop_sys`。若停止确认失败，后端仍保持故障锁定并拒绝新运动；`stop_move` 迟到返回不等于机械臂已停稳。若机械臂仍在运动，现场必须按原厂安全规程使用独立于本软件链路的停止手段，不得依赖网页刷新或等待软件自动补救。历史轮次曾记录 `stop_sys` 后非预期位移，该事实不代表当前策略仍会自动调用它；也不得把 `STOP` 状态字或 `target−actual` 归零单独当作物理静止的证明。

## 8. 日志与反馈材料

每个真机会话位于：

```text
logs/commissioning/<session-id>/
  session.jsonl
  summary.json
  commissioning-report.md
```

实验后保留：

- `logs/preflight.json`；
- 完整会话目录；
- 填写完成的 `commissioning-report.md`；
- 必要的视频或照片；
- 后端终端输出。

不要上传包含密码、令牌或未批准网络信息的文件。首次实验反馈至少给出 Git 提交、配置哈希/参数版本、预检报告、会话目录、异常时间点和现场观察。

## 9. 当前变更回滚

若 `+roll 1°` 出现突跳、抖动、异常平移、停止失败或日志无法解释，立即停止并
将本地配置改回 `readonly`。代码回滚基线为诊断提交 `5e49d3a`；切换后必须
重新运行第 4 节只读预检，不得在旧版本下保留 control 模式继续试错。新增的
`max_joint_tracking_error_rad` 会被旧提交忽略，但可保留在未跟踪的本地 YAML
中。回滚和预检结果都要写入验收报告。
