import * as THREE from 'three';
import type {Pose, RealRobotMode, RuntimeBackend, TargetControlStatus,FinitePositionStatus} from '../protocol/messages';
import type {ArmSafetySnapshot} from '../ui/armPanel';
import {finiteHoldTitle} from '../ui/finitePositionFeedback';
import {isStopFailure, readableConstraint, readableFault, readableTargetControl} from '../ui/hud';

const CONTROL_FOOTER = 'A解锁 B停止/Home · 右Grip末端 · 左X长按打开 Y长按闭合 · 左摇杆平台/按下归零 · 左Grip+摇杆升降' as const;

export interface RobotRuntimeSummary {
  backend: RuntimeBackend | null;
  realRobotMode: RealRobotMode | null;
  actualTcp: Pose | null;
  gripper: number | null;
  latencyMs: number | null;
  robotFeedbackAgeMs?: number | null;
  arFeedback?: 'waiting' | 'stale' | 'live';
  hardwareVerified: false;
  targetControl?: TargetControlStatus | null;
  finitePosition?: FinitePositionStatus | null;
}

const EMPTY_RUNTIME_SUMMARY: RobotRuntimeSummary = {
  backend: null,
  realRobotMode: null,
  actualTcp: null,
  gripper: null,
  latencyMs: null,
  hardwareVerified: false,
};

export interface VrSafetyPresentation {
  title: string;
  instruction: string;
  footer: string;
  statusLine: string;
  tone: 'cyan' | 'amber' | 'red' | 'muted';
  shape: 'shield' | 'stop' | 'warning';
}

type VrSafetyCore = Omit<VrSafetyPresentation, 'statusLine'>;

export function describeVrSafety(
  state: ArmSafetySnapshot,
  controllerSupported: boolean | null,
  summary: RobotRuntimeSummary = EMPTY_RUNTIME_SUMMARY,
): VrSafetyPresentation {
  const core = describeSafety(state, controllerSupported);
  const target = summary.targetControl;
  if (target) {
    core.footer = CONTROL_FOOTER.replace('B停止/Home', 'B停止');
    if (target.phase === 'fault' && core.tone !== 'red' && !state.fault) {
      core.title = '分段控制已中止';
      core.instruction = '保持 Grip 松开，运动状态未确认';
      core.tone = 'red';
      core.shape = 'warning';
    } else if (state.phase === 'active' && core.tone === 'cyan' && !state.fault
        && target.phase.startsWith('awaiting_')) {
      core.title = '分段控制';
      core.instruction = `${readableTargetControl(target)} · 松开 Grip 请求停止`;
      core.tone = 'amber';
    }
  }
  if (state.preparationRequired) {
    core.footer = CONTROL_FOOTER.replace('A解锁 B停止/Home', 'A解锁/再按A准备 B停止');
  }
  const finite=summary.finitePosition;
  const poseFollow=summary.backend==='LEBAI_DOCKER'&&finite?.policy==='finite_position_docker'
    &&finite.pose_follow_enabled===true;
  if(poseFollow)core.footer=core.footer.replace('右Grip末端','右Grip按一次跟随/再按结束');
  if(finite&&core.tone==='cyan'&&!state.stopPending){
    const boundary=finiteHoldTitle(finite);
    if(boundary){
      core.title=boundary;core.instruction=poseFollow?'松开按钮后，再按 Grip 重新对齐或换方向':'松开 Grip 后重新握持，反向或更换方向调整';core.tone='amber';core.shape='warning';
    }else if(['planning','executing','draining'].includes(finite.phase)){
      core.title=poseFollow
        ?finite.phase==='planning'?'正在对齐位姿':finite.phase==='draining'?'正在结束位姿跟随':'位姿跟随中'
        :finite.phase==='planning'?'正在规划小步':finite.phase==='draining'?'正在完成当前小步':'小步执行中';
      core.instruction=poseFollow?'手停时目标固定 · 再按 Grip 结束跟随 · B 请求停止'
        :'松开 Grip 后完成当前小步 · B 请求停止';
      if(poseFollow&&finite.reason==='pvat_target_saturated'){
        core.title='已到本次平移范围';core.instruction='平移目标已限幅 · 向内退回或重新对齐';core.tone='amber';
      }
      if(poseFollow&&finite.reason==='pvat_rotation_saturated'){
        core.title='已到朝向范围';core.instruction='朝向目标已限幅，转回范围内可继续跟随';core.tone='amber';
      }
      if(poseFollow&&finite.reason==='pvat_kinematic_saturated'){
        core.title='已到当前姿态可达边界';core.instruction='未追加不可达目标 · 手柄向内退回可继续跟随';core.tone='amber';
      }
    }else if(state.phase==='armed'){
      if(poseFollow)core.title='可操纵 · 位姿跟随';
      core.instruction=poseFollow?'按 Grip 对齐并跟随：平移1倍、工具局部转腕1倍 · 左X/Y夹爪'
      :finite.policy==='finite_position_docker'
      ?'Grip：前后左右上下，手腕抬低/扭转 · 回中心停止 · 左X打开/Y闭合'
      :finite.pitch_enabled?'Grip 控制平移和手腕俯仰 · 左X打开/Y闭合':'Grip 控制平移 · 左X打开/Y闭合';
    }
  }
  if(finite?.policy==='finite_position_web'&&finite.arm_sweep){
    core.footer='A解锁/确认准备位 · B停止 · 按住右 Grip 扫动';
    if(core.tone==='cyan'&&!state.stopPending&&state.phase==='armed'&&finite.phase==='ready')
      core.instruction='按住右 Grip 从当前位置开始扫动、伸缩和升降';
    if(finite.continuous_sweep&&core.tone==='cyan'&&!state.stopPending){
      if(finite.phase==='executing'){
        core.title='连续跟随';
        core.instruction='左右扫动、伸缩和升降 · 松开 Grip 停止更新目标';
        if(finite.reason==='grasp_workspace_limit'){
          core.title='已到平移边界';core.instruction='可以沿边移动或向内退回';
        }else if(finite.reason==='grasp_kinematic_limit'){
          core.title='当前方向不可达';core.instruction='稍微退回或换个方向';
        }
      }else if(finite.phase==='draining'){
        core.title='正在到位';core.instruction='等待最后目标到位，再重新握持';
      }
    }
  }
  if(finite?.grasp_pose){
    const pose=finite.grasp_pose==='side'?'水平侧抓':'垂直下抓';
    core.footer='A解锁/准备 · B停止 · 右Grip跟随 · 右摇杆切姿态 · 左X/Y夹爪';
    if(finite.arm_sweep)core.footer='A解锁/准备 · B停止 · 右Grip扫动 · 右扳机自转 · 右摇杆切姿态 · 左X/Y夹爪';
    if(finite.arm_sweep&&finite.bidirectional_spin)core.footer='A解锁/准备 · B停止 · Grip扫动 · 左右扳机自转 · 右摇杆切姿态 · X/Y夹爪';
    if(finite.grip_xyz)core.footer='A解锁/准备 · B停止 · 按住右Grip平移 · 右摇杆切姿态 · 左X/Y夹爪';
    if(core.tone==='cyan'&&!state.stopPending){
      core.title=finite.phase==='draining'?'正在到位':finite.phase==='planning'?'正在检查目标':pose;
      core.instruction=finite.phase==='ready'
        ?'右 Grip 开始平移 · 按下右摇杆切换侧抓/下抓'
        :finite.phase==='executing'?'前后左右上下平移 · 再按 Grip 结束跟随':'等待机械臂到位';
      if(finite.arm_sweep){
        if(finite.phase==='ready')core.instruction='按住右 Grip 从当前位置开始扫动、伸缩和升降';
        if(finite.phase==='executing')core.instruction='手臂左右扫动 · 松开 Grip 后保持';
        if(finite.reason==='mixed_transfer_pending')core.instruction='伸缩和升降收尾中，保持握持可接续横扫';
      }
      if(finite.grip_xyz){
        if(finite.phase==='ready')core.instruction='按住右 Grip 从当前位置开始跟随';
        if(finite.phase==='executing')core.instruction='手柄前后左右上下 · 松开 Grip 后保持';
      }
      if(finite.reason?.startsWith('grasp_switch_')){
        core.title='当前位置无法切换姿态';core.instruction=finite.arm_sweep?'先沿弧移回前方，再切换姿态':'可平移至工作区中间再尝试';
        if(finite.reason==='grasp_switch_unreachable')core.instruction='向内退回，停稳后再切换';
        if(finite.reason==='grasp_switch_cancelled'||finite.reason==='grasp_switch_requires_release'){
          core.title='切换已取消';core.instruction='松开 Grip 和两侧扳机，再选择姿态';
        }
        if(finite.reason==='grasp_switch_start_changed'||finite.reason==='grasp_switch_feedback_expired'){
          core.title='起点状态有变化';core.instruction='等待反馈更新并停稳后重新选择';
        }
      }
      if(finite.phase==='executing'){
        if(finite.reason==='grasp_workspace_limit'){
          core.title='已到平移边界';core.instruction='可以沿边移动或向内退回';
        }else if(finite.reason==='grasp_kinematic_limit'){
          core.title='当前方向不可达';core.instruction='稍微退回或换个方向';
        }else if(finite.reason==='grasp_feedback_wait'||(summary.robotFeedbackAgeMs??0)>=100){
          core.title='正在等待机械臂反馈';core.instruction='反馈恢复后继续跟随';
        }
      }
    }
  }
  if (summary.backend==='LEBAI' && summary.arFeedback) {
    core.footer='A 解锁/准备 · B 停止 · 右 Grip 半圆跟随 · 左 X/Y 预览夹爪，松键发送';
  }
  if (finite?.phase === 'hold' && finite.reason === 'grasp_workspace_limit' && !state.stopPending && !state.fault) {
    core.title = '已到平移边界';
    core.instruction = '停稳后松开 Grip，再握持向内退回';
  }
  const statusLine = formatRuntimeSummary(summary)
    + (summary.robotFeedbackAgeMs == null ? '' : ` · 反馈 ${Math.round(summary.robotFeedbackAgeMs)} ms`)
    + (target ? ' · 分段候选 · 未真机验收' : '');
  return {...core, statusLine};
}

function describeSafety(
  state: ArmSafetySnapshot,
  controllerSupported: boolean | null,
): VrSafetyCore {
  const lastStopWarning = isStopFailure(state.fault);
  const connectionInstruction = lastStopWarning
    ? '上次停止未确认，保持 Grip 松开并检查现场'
    : '保持 Grip 松开';
  if (state.connectionState === 'occupied') {
    return presentation('控制端已被占用', lastStopWarning ? connectionInstruction : '请关闭电脑端网页后重试', 'red', 'warning');
  }
  if (state.connectionState === 'unreachable') {
    return presentation('后端不可达', connectionInstruction, 'red', 'warning');
  }
  if (state.connectionState === 'disconnected') {
    return presentation('连接已中断', connectionInstruction, 'red', 'warning');
  }
  if (state.connectionState === 'reconnecting') {
    return presentation('正在重连', connectionInstruction, 'red', 'warning');
  }
  if (!state.connected) {
    return presentation('连接已中断', connectionInstruction, 'red', 'warning');
  }
  if (lastStopWarning) {
    return presentation(readableFault(state.fault), '保持 Grip 松开，确认现场静止；异常按急停', 'red', 'warning');
  }
  if (state.homePending || (state.recoveryPhase && !state.preparationRequired)) {
    return presentation('正在返回 Home', '请保持 Grip 松开', 'red', 'warning');
  }
  if (state.faultResetPending) {
    return presentation('复位中', '等待仿真确认', 'red', 'warning');
  }
  if (state.faultRecoverable && state.fault) {
    return presentation(readableFault(state.fault), '松开 Grip，按 B 复位并回 Home', 'red', 'warning');
  }
  if (state.fault === 'position_input_expired') {
    const instruction = state.stopPending ? '正在确认停止，保持 Grip 松开' : '跟随已中断，保持 Grip 松开';
    return presentation(readableFault(state.fault), instruction, 'red', 'warning');
  }
  if (state.fault) {
    if(state.fault==='grasp_orientation_drift'||state.fault==='grasp_switch_feedback_left_validated_path')
      return presentation('工具姿态偏离','松开 Grip，确认停稳并检查工具标定，不能在线复位','red','warning');
    if(state.fault==='grasp_workspace')
      return presentation('实际位置超出工作区','确认停稳，检查 TCP 位置，不能在线复位','red','warning');
    if(/^(sdk_timeout|snapshot_rpc_result_unknown|sdk_call_failed)/.test(state.fault))
      return presentation('控制器通信未确认','松开 Grip，核实现场静止并检查连接，勿重复下发','red','warning');
    return presentation('无法在线复位', '保持安全距离，检查 L Master/急停', 'red', 'warning');
  }
  if (state.mode === 'STALE') {
    return presentation('数据陈旧', '保持 Grip 松开，停止状态未确认', 'red', 'warning');
  }
  if(state.stopPending){
    return presentation('正在确认停止','保持 Grip 松开，等待收尾；暂不能解锁','amber','stop');
  }
  if (controllerSupported === false) {
    return presentation('手柄不受支持', '当前配置不支持 A/B 安全控制', 'red', 'warning');
  }
  if (state.phase === 'disconnected') {
    return presentation('连接已中断', '保持 Grip 松开', 'red', 'warning');
  }
  if (state.phase === 'fault') {
    return presentation('无法在线复位', '保持安全距离，检查 L Master/急停', 'red', 'warning');
  }
  if (state.preparationRequired && state.recoveryPhase) {
    const title = state.recoveryPhase === 'homing' ? '正在前往准备位'
      : state.recoveryPhase === 'stabilizing' ? '正在确认到位' : '正在准备';
    return presentation(title, '保持 Grip 松开 · B 请求停止', 'cyan', 'shield');
  }
  if (state.phase === 'pending') {
    if (state.preparationPending) {
      return presentation('正在准备', '等待到位确认 · B 请求停止', 'cyan', 'shield');
    }
    return presentation('解锁中', '等待仿真确认', 'cyan', 'shield');
  }
  if (state.constraint) {
    return presentation(
      readableConstraint(state.constraint),
      constraintInstruction(state.constraint),
      'amber',
      'warning',
    );
  }
  if (state.preparationRequired && state.preparationUnlocked) {
    return presentation('待进入准备姿态', '保持 Grip 松开，再按 A 进入准备位', 'muted', 'shield');
  }
  if (state.phase === 'active') {
    return presentation('运动中', '松开 Grip 请求停止 · B 请求停止', 'cyan', 'shield');
  }
  if (state.phase === 'armed') {
    return presentation(state.preparationRequired ? '可操纵' : '已解锁', '按住 Grip 移动', 'cyan', 'shield');
  }
  if (state.phase === 'stopped') {
    return presentation('等待重新解锁', '松开 Grip，等待连接就绪后按右手 A 解锁', 'muted', 'shield');
  }
  return presentation('未解锁', '松开 Grip 后按 A', 'muted', 'shield');
}

function presentation(
  title: string,
  instruction: string,
  tone: VrSafetyCore['tone'],
  shape: VrSafetyCore['shape'],
): VrSafetyCore {
  return {
    title,
    instruction,
    footer: CONTROL_FOOTER,
    tone,
    shape,
  };
}

function constraintInstruction(constraint: NonNullable<ArmSafetySnapshot['constraint']>): string {
  if (constraint === 'workspace_boundary') return '保持 Grip 向反方向退回';
  if (constraint === 'ik_boundary') return '保持 Grip 退回上一个位置';
  if (constraint === 'joint_boundary') return '保持 Grip 反向退回';
  if (constraint === 'motion_continuity_boundary') return '运动变化过快，保持 Grip 放慢或反向退回';
  if (constraint === 'tracking_lag') return '减小位移或旋转，等待跟随';
  return '将手柄移回可达区域，无需复位';
}

function formatRuntimeSummary(summary: RobotRuntimeSummary): string {
  if (summary.arFeedback) {
    const label = summary.arFeedback === 'waiting' ? '等待反馈'
      : summary.arFeedback === 'stale' ? '反馈过期 · 显示末次姿态' : '姿态同步';
    const source = summary.backend === 'LEBAI' ? '真机反馈'
      : summary.backend === 'LEBAI_DOCKER' ? 'Docker 仿真' : '等待连接';
    return `现场 AR · ${source} · ${label}`;
  }
  const tcp = summary.actualTcp
    ? summary.actualTcp.p.map((value) => value.toFixed(3).replace('-', '−')).join('/')
    : '—';
  const latency = summary.latencyMs === null ? '—' : `${Math.round(summary.latencyMs)} ms`;
  if (summary.backend === 'LEBAI') {
    const mode = summary.realRobotMode === 'control'
      ? 'CONTROL'
      : summary.realRobotMode === 'readonly'
        ? 'READONLY'
        : '模式未确认';
    const gripper = summary.gripper === null || !Number.isFinite(summary.gripper)
      ? '—'
      : `${Math.round(summary.gripper * 100)}%`;
    return `真机已连接 · ${mode} · TCP ${tcp} · 夹爪闭合度${gripper} · ${latency}`;
  }
  if (summary.backend === 'LEBAI_DOCKER') return `原厂Docker仿真 · TCP ${tcp} · ${latency}`;
  if (summary.backend === 'LEBAI_FAKE') return `仿真已连接 · TCP ${tcp} · ${latency}`;
  return `SIMULATOR · TCP ${tcp} · ${latency}`;
}

export class VrSafetyPanel {
  readonly sprite: THREE.Sprite;
  private readonly canvas: HTMLCanvasElement;
  private readonly context: CanvasRenderingContext2D;
  private readonly texture: THREE.CanvasTexture;
  private readonly material: THREE.SpriteMaterial;
  private lastKey = '';

  constructor(parent: THREE.Object3D) {
    this.canvas = document.createElement('canvas');
    this.canvas.width = 1024;
    this.canvas.height = 256;
    const context = this.canvas.getContext('2d');
    if (!context) throw new Error('无法创建 VR 安全状态牌');
    this.context = context;
    this.texture = new THREE.CanvasTexture(this.canvas);
    this.texture.colorSpace = THREE.SRGBColorSpace;
    this.material = new THREE.SpriteMaterial({
      map: this.texture,
      transparent: true,
      depthTest: false,
    });
    this.sprite = new THREE.Sprite(this.material);
    this.sprite.position.set(-0.82, 1.52, -0.72);
    this.sprite.scale.set(1.15, 0.2875, 1);
    this.sprite.renderOrder = 1000;
    this.sprite.visible = false;
    parent.add(this.sprite);
  }

  update(
    state: ArmSafetySnapshot,
    controllerSupported: boolean | null,
    summary: RobotRuntimeSummary = EMPTY_RUNTIME_SUMMARY,
  ): void {
    const view = describeVrSafety(state, controllerSupported, summary);
    const key = `${view.title}|${view.statusLine}|${view.instruction}|${view.footer}|${view.tone}|${view.shape}`;
    if (key === this.lastKey) return;
    this.lastKey = key;
    this.draw(view);
    this.texture.needsUpdate = true;
  }

  setVisible(visible: boolean): void {
    this.sprite.visible = visible;
  }

  dispose(): void {
    this.sprite.removeFromParent();
    this.texture.dispose();
    this.material.dispose();
  }

  private draw(view: VrSafetyPresentation): void {
    const context = this.context;
    const accent = view.tone === 'cyan'
      ? '#32d7ff'
      : view.tone === 'amber'
        ? '#ffb84a'
      : view.tone === 'red'
        ? '#ff3347'
        : '#8ca5b6';
    context.clearRect(0, 0, 1024, 256);
    context.fillStyle = 'rgba(7, 19, 30, 0.96)';
    context.fillRect(0, 0, 1024, 256);
    context.strokeStyle = '#315064';
    context.lineWidth = 4;
    context.strokeRect(2, 2, 1020, 252);
    this.drawShape(view.shape, accent);
    context.fillStyle = '#ffffff';
    context.font = "700 50px 'Microsoft YaHei', 'Noto Sans SC', sans-serif";
    context.fillText(view.title, 150, 62);
    context.fillStyle = '#c9d8e2';
    context.font = "500 26px 'Microsoft YaHei', 'Noto Sans SC', sans-serif";
    context.fillText(view.statusLine, 150, 102);
    context.fillStyle = accent;
    context.font = "500 32px 'Microsoft YaHei', 'Noto Sans SC', sans-serif";
    context.fillText(view.instruction, 150, 150);
    context.strokeStyle = '#315064';
    context.lineWidth = 2;
    context.beginPath();
    context.moveTo(40, 174);
    context.lineTo(984, 174);
    context.stroke();
    context.fillStyle = '#c9d8e2';
    context.font = "500 20px 'Microsoft YaHei', 'Noto Sans SC', sans-serif";
    context.fillText(view.footer, 52, 220);
  }

  private drawShape(shape: VrSafetyPresentation['shape'], accent: string): void {
    const context = this.context;
    context.save();
    context.translate(82, 82);
    context.strokeStyle = accent;
    context.fillStyle = accent;
    context.lineWidth = 8;
    if (shape === 'stop') {
      context.strokeRect(-32, -32, 64, 64);
    } else if (shape === 'warning') {
      context.beginPath();
      context.moveTo(0, -38);
      context.lineTo(40, 34);
      context.lineTo(-40, 34);
      context.closePath();
      context.stroke();
      context.fillRect(-4, -14, 8, 26);
      context.fillRect(-4, 20, 8, 8);
    } else {
      context.beginPath();
      context.moveTo(0, -40);
      context.lineTo(36, -25);
      context.lineTo(30, 18);
      context.quadraticCurveTo(0, 44, -30, 18);
      context.lineTo(-36, -25);
      context.closePath();
      context.stroke();
    }
    context.restore();
  }
}
