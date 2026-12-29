import type {
  BackendState,
  ConstraintKind,
  RealRobotMode,
  RecoveryPhase,
  RuntimeBackend,
  TeleopMode,
  TargetControlStatus,
} from '../protocol/messages';
import type {TeleopConnectionStatus} from '../transport/teleopSocket';
import type {XRSessionStatus} from '../xr/session';

const DESKTOP_INPUT_HELP='3D 视图：鼠标左键拖动旋转视角 · 滚轮缩放';
const XR_INPUT_HELP='右 Grip 控制末端平移/俯仰/自转 · 左 X 长按打开、Y 长按闭合，松开保持 · 左摇杆平移平台 · 左 Grip+摇杆调高度';

export interface ControllerHudState {
  tracking: boolean;
  grip: boolean;
  trigger: number;
}

export interface RobotHudState {
  mode: TeleopMode;
  backendState: BackendState;
  sampleAgeMs: number | null;
  fault: string | null;
  constraint: ConstraintKind | null;
  recoveryPhase: RecoveryPhase | null;
  targetControl?: TargetControlStatus | null;
  preparationRequired?: boolean;
  preparationUnlocked?: boolean;
  poseFollow?: boolean;
  armSweep?: boolean;
  gripXYZ?: boolean;
}

export class Hud {
  private xrInputState: XRSessionStatus['state'] = 'idle';
  private armSweep = false;
  private gripXYZ = false;
  readonly sceneContainer: HTMLElement;
  readonly actionContainer: HTMLElement;
  readonly rehearsalBanner: HTMLElement;
  readonly settingsContainer: HTMLElement;
  readonly diagnosticsContainer: HTMLElement;
  readonly desktopControlContainer: HTMLElement;

  private readonly modeValue: HTMLElement;
  private readonly runtimeIdentityValue: HTMLElement;
  private readonly brandHeading: HTMLElement;
  private readonly backendStateValue: HTMLElement;
  private readonly connectionValue: HTMLElement;
  private readonly trackingValue: HTMLElement;
  private readonly gripValue: HTMLElement;
  private readonly gripShape: HTMLElement;
  private readonly triggerValue: HTMLElement;
  private readonly triggerFill: HTMLElement;
  private readonly sampleAgeValue: HTMLElement;
  private readonly currentLatencyValue: HTMLElement;
  private readonly p95LatencyValue: HTMLElement;
  private readonly faultValue: HTMLElement;
  private readonly faultRow: HTMLElement;
  private readonly constraintValue: HTMLElement;
  private readonly constraintRow: HTMLElement;
  private readonly sceneNotice: HTMLElement;
  private readonly targetControlValue: HTMLElement;
  private readonly inputHelpValue: HTMLElement;
  private lastFault: string | null = null;
  private lastController: ControllerHudState | null = null;

  constructor(root: Element) {
    root.classList.add('operator-console');
    root.innerHTML = `
      <header class="top-bar">
        <div class="brand-lockup">
          <h1>LM3 遥操作</h1>
          <div class="simulator-label">运行环境未确认</div>
        </div>
        <div class="command-actions-host"></div>
      </header>
      <div class="offline-rehearsal-banner" role="note" style="position: fixed; top: 0; left: 0; right: 0; z-index: 20;">运行环境未确认，禁止控制</div>
      <main class="console-main">
        <section class="simulation-viewport" aria-label="LM3 三维仿真场景">
          <div class="scene-canvas"></div>
          <div class="scene-notice" role="status" hidden></div>
        </section>
        <aside class="status-rail" aria-label="遥操作安全状态">
          <div class="mode-heading" data-tone="muted">
            ${icon('shield')}
            <strong data-field="mode">DISCONNECTED · 未连接</strong>
          </div>
          <div class="desktop-control-host"></div>
          ${statusRow('robot', '机器人', '<span data-field="backend-state">DISCONNECTED</span>')}
          ${statusRow('target', '控制方式', '<span data-field="target-control">未确认</span>', 'target-control-row')}
          ${statusRow('link', '连接', '<span data-field="connection">未连接</span>')}
          ${statusRow('target', '追踪', '<span data-field="tracking">无效</span>')}
          <div class="status-row" data-row="grip">
            ${icon('hand')}
            <span class="status-label">Grip</span>
            <span class="status-value" data-field="grip">松开</span>
            <span class="grip-shape" data-field="grip-shape" aria-hidden="true"></span>
          </div>
          <div class="status-row trigger-row" data-row="trigger">
            ${icon('trigger')}
            <span class="status-label">Trigger</span>
            <span class="status-value" data-field="trigger">0%</span>
            <span class="trigger-meter" aria-hidden="true"><span data-field="trigger-fill"></span></span>
          </div>
          ${statusRow('clock', 'VR 输入帧龄', '<span data-field="sample-age">— ms</span>')}
          <div class="status-row latency-row" data-row="latency">
            ${icon('gauge')}
            <span class="status-label">延迟</span>
            <span class="latency-values"><span data-field="latency-current">— ms</span><small>P95</small><span data-field="latency-p95">— ms</span></span>
          </div>
          <div class="status-row fault-row" data-row="fault">
            ${icon('warning')}
            <span class="status-label">故障</span>
            <span class="status-value" data-field="fault">无</span>
          </div>
          <div class="status-row constraint-row" data-row="constraint">
            ${icon('target')}
            <span class="status-label">边界/恢复</span>
            <span class="status-value" data-field="constraint">无</span>
          </div>
          <div class="simulation-settings-rail" aria-label="仿真操作设置"></div>
          <div class="diagnostics-rail" aria-label="LM3 diagnostics"></div>
        </aside>
      </main>
      <footer class="help-strip">
        ${icon('info')}
        <span data-field="input-help">${DESKTOP_INPUT_HELP}</span>
      </footer>
    `;

    this.sceneContainer = requireElement(root, '.scene-canvas');
    this.actionContainer = requireElement(root, '.command-actions-host');
    this.rehearsalBanner = requireElement(root, '.offline-rehearsal-banner');
    this.settingsContainer = requireElement(root, '.simulation-settings-rail');
    this.diagnosticsContainer = requireElement(root, '.diagnostics-rail');
    this.desktopControlContainer = requireElement(root, '.desktop-control-host');
    this.modeValue = requireElement(root, '[data-field="mode"]');
    this.runtimeIdentityValue = requireElement(root, '.simulator-label');
    this.brandHeading = requireElement(root, '.brand-lockup h1');
    this.backendStateValue = requireElement(root, '[data-field="backend-state"]');
    this.connectionValue = requireElement(root, '[data-field="connection"]');
    this.trackingValue = requireElement(root, '[data-field="tracking"]');
    this.gripValue = requireElement(root, '[data-field="grip"]');
    this.gripShape = requireElement(root, '[data-field="grip-shape"]');
    this.triggerValue = requireElement(root, '[data-field="trigger"]');
    this.triggerFill = requireElement(root, '[data-field="trigger-fill"]');
    this.sampleAgeValue = requireElement(root, '[data-field="sample-age"]');
    this.currentLatencyValue = requireElement(root, '[data-field="latency-current"]');
    this.p95LatencyValue = requireElement(root, '[data-field="latency-p95"]');
    this.faultValue = requireElement(root, '[data-field="fault"]');
    this.faultRow = requireElement(root, '[data-row="fault"]');
    this.constraintValue = requireElement(root, '[data-field="constraint"]');
    this.constraintRow = requireElement(root, '[data-row="constraint"]');
    this.sceneNotice = requireElement(root, '.scene-notice');
    this.targetControlValue = requireElement(root, '[data-field="target-control"]');
    this.inputHelpValue = requireElement(root, '[data-field="input-help"]');
  }

  setXRInputState(state: XRSessionStatus['state']): void {
    this.xrInputState = state;
    this.inputHelpValue.textContent = state === 'active' ? (this.gripXYZ
      ? '按住右 Grip 平移，松开保持 · 左 X 打开、Y 闭合 · 右摇杆切姿态' : this.armSweep
      ? '按住右 Grip 扫动 · 松开 Grip 后长按右扳机自转 · 左 X 打开、Y 闭合 · 右摇杆切姿态' : XR_INPUT_HELP)
      : state === 'starting' ? 'VR 输入切换中，请保持鼠标左键和手柄 Grip 松开'
      : DESKTOP_INPUT_HELP;
  }

  setConnectionStatus(status: TeleopConnectionStatus): void {
    const labels: Record<TeleopConnectionStatus['state'], string> = {
      connected: '已连接',
      occupied: '控制端已被占用，请关闭电脑端网页后重试',
      ended: '本次会话已结束',
      faulted: '后端故障已锁存，自动重连已停止',
      unreachable: '后端不可达',
      disconnected: '连接已中断',
      reconnecting: '正在重连',
    };
    this.connectionValue.textContent = labels[status.state];
    if(status.state==='faulted'||status.state==='ended')this.showSceneError(status.message);
    this.connectionValue.dataset.tone = status.state === 'connected' ? 'healthy' : 'muted';
    if (status.state !== 'connected') {
      this.setRuntimeIdentity(null, null);
      this.modeValue.textContent = 'DISCONNECTED · 未连接';
      this.modeValue.parentElement?.setAttribute('data-tone', 'muted');
      this.backendStateValue.textContent = 'DISCONNECTED';
      this.backendStateValue.dataset.tone = 'muted';
      this.sampleAgeValue.textContent = formatMilliseconds(null);
      this.setLatency(null, null);
      this.targetControlValue.textContent = '未确认';
      const stopWarning = isStopFailure(this.lastFault);
      this.faultValue.textContent = stopWarning
        ? `上次：${readableFault(this.lastFault)}，等待新的后端状态`
        : readableFault(null);
      this.faultRow.dataset.active = stopWarning ? 'true' : 'false';
      this.constraintValue.textContent = '无';
      this.constraintRow.dataset.active = 'false';
      this.setController({tracking: false, grip: false, trigger: 0});
    }
  }

  setRuntimeIdentity(
    backend: RuntimeBackend | null,
    realMode: RealRobotMode | null,
  ): void {
    this.runtimeIdentityValue.textContent = runtimeIdentityLabel(backend, realMode);
    this.runtimeIdentityValue.dataset.backend = backend ?? 'UNKNOWN';
    this.brandHeading.textContent = backend === 'LEBAI_FAKE' || backend === 'SIMULATOR' || backend === 'LEBAI_DOCKER'
      ? 'LM3 遥操作仿真'
      : 'LM3 遥操作';
    this.rehearsalBanner.textContent = backend === 'LEBAI'
      ? realMode === 'control'
        ? '真机控制模式，请确认现场安全'
        : realMode === 'readonly'
          ? '真机只读模式，运动指令已禁用'
          : '真机运行模式未确认，禁止控制'
      : backend === null
        ? '运行环境未确认，禁止控制'
        : backend === 'LEBAI_DOCKER' ? '原厂 Docker 机械臂仿真＋本地虚拟夹爪 · 无接触物理' : '仿真模式，不是真机';
  }

  setController(state: ControllerHudState): void {
    const trigger = clamp01(state.trigger);
    const last = this.lastController;
    if (last?.tracking === state.tracking && last.grip === state.grip && last.trigger === trigger) return;
    if (last?.tracking !== state.tracking) {
      this.trackingValue.textContent = state.tracking ? '有效' : '无效';
      this.trackingValue.dataset.tone = state.tracking ? 'healthy' : 'muted';
    }
    if (last?.grip !== state.grip) {
      this.gripValue.textContent = state.grip ? '按住' : '松开';
      this.gripValue.dataset.tone = state.grip ? 'active' : 'healthy';
      this.gripShape.dataset.grip = state.grip ? 'closed' : 'open';
    }
    if (last?.trigger !== trigger) {
      this.triggerValue.textContent = `${Math.round(trigger * 100)}%`;
      this.triggerFill.style.height = `${trigger * 100}%`;
    }
    this.lastController = {tracking: state.tracking, grip: state.grip, trigger};
  }

  setRobotState(state: RobotHudState): void {
    if (this.armSweep !== (state.armSweep === true) || this.gripXYZ !== (state.gripXYZ === true)) {
      this.armSweep = state.armSweep === true;
      this.gripXYZ = state.gripXYZ === true;
      this.setXRInputState(this.xrInputState);
    }
    this.targetControlValue.textContent = this.gripXYZ ? 'VR 按住 Grip · XYZ 1:1 跟随 · 松开保持' : this.armSweep
      ? 'VR 按住 Grip · 前方半圆跟随 · 松开保持'
      : state.poseFollow
      ? 'VR 单按Grip跟随/再按结束 · 平移1:1 / 工具局部朝向1:1'
      : state.targetControl
      ? `分段候选 · 未真机验收 · ${readableTargetControl(state.targetControl)}`
      : '默认控制';
    this.lastFault = state.fault;
    const displayFault = state.fault ?? (state.targetControl?.phase === 'fault' ? 'segment_control_fault' : null);
    const displayMode: TeleopMode = displayFault ? 'FAULT' : state.mode;
    const phaseLabel = !displayFault && state.recoveryPhase
      ? readableRecoveryPhase(state.recoveryPhase)
      : displayMode === 'READY' && state.preparationRequired && state.preparationUnlocked
        ? '已解锁，等待准备'
        : modeLabel(displayMode);
    this.modeValue.textContent = `${displayMode} · ${phaseLabel}`;
    this.modeValue.parentElement?.setAttribute('data-tone', modeTone(displayMode));
    this.backendStateValue.textContent = state.backendState;
    this.backendStateValue.dataset.tone = state.backendState === 'FAULT' ? 'fault' : 'healthy';
    this.sampleAgeValue.textContent = formatMilliseconds(state.sampleAgeMs);
    this.faultValue.textContent = readableFault(displayFault);
    this.faultRow.dataset.active = displayFault ? 'true' : 'false';
    this.constraintValue.textContent = state.recoveryPhase
      ? readableRecoveryPhase(state.recoveryPhase)
      : readableConstraint(state.constraint);
    this.constraintRow.dataset.active = state.recoveryPhase || state.constraint ? 'true' : 'false';
  }

  setLatency(current: number | null, p95: number | null): void {
    this.currentLatencyValue.textContent = formatMilliseconds(current);
    this.p95LatencyValue.textContent = formatMilliseconds(p95);
  }

  showSceneError(message: string): void {
    this.sceneNotice.textContent = message;
    this.sceneNotice.hidden = false;
  }

  clearSceneError(): void {
    this.sceneNotice.textContent = '';
    this.sceneNotice.hidden = true;
  }
}

function statusRow(iconName: IconName, label: string, value: string, rowClass = ''): string {
  return `<div class="status-row${rowClass ? ` ${rowClass}` : ''}">${icon(iconName)}<span class="status-label">${label}</span><span class="status-value">${value}</span></div>`;
}

function requireElement<T extends HTMLElement = HTMLElement>(root: Element, selector: string): T {
  const element = root.querySelector<T>(selector);
  if (!element) throw new Error(`界面缺少元素: ${selector}`);
  return element;
}

function clamp01(value: number): number {
  return Math.min(1, Math.max(0, value));
}

function formatMilliseconds(value: number | null): string {
  return value === null || !Number.isFinite(value) ? '— ms' : `${Math.round(value)} ms`;
}

function modeLabel(mode: TeleopMode): string {
  const labels: Record<TeleopMode, string> = {
    DISCONNECTED: '未连接',
    READY: '等待解锁',
    ARMED: '已解锁',
    ACTIVE: '遥操作中',
    HOLD: '保持',
    STALE: '数据陈旧',
    FAULT: '故障',
    DISARMED: '控制已锁定',
  };
  return labels[mode];
}

function modeTone(mode: TeleopMode): string {
  if (mode === 'FAULT') return 'fault';
  if (mode === 'DISCONNECTED' || mode === 'STALE' || mode === 'DISARMED') return 'muted';
  return 'healthy';
}

export function readableFault(fault: string | null): string {
  if (!fault) return '无';
  if (/^(sdk_timeout|snapshot_rpc_result_unknown|sdk_call_failed)(:|$)/.test(fault))
    return '控制器通信未确认，请核实现场静止并检查连接，勿重复发送';
  const labels: Record<string, string> = {
    grasp_orientation_drift: '工具方向偏差过大，请松开 Grip，确认停稳后检查工具与姿态',
    grasp_switch_unreachable: '当前点无法原地切姿，请向内移动后重试',
    grasp_switch_feedback_left_validated_path: '切姿偏离核验路径，请检查工具和实际姿态',
    mixed_transfer_pending: '等待伸缩和升降完成，再接续横扫',
    position_completion_timeout: '目标到位超时，请检查仿真速度倍率',
    position_not_finished: '目标尚未完成，请检查仿真速度倍率',
    position_reported_rate_limit: '反馈速度或加速度超过当前运行档位',
    position_recording_unavailable: '运行记录暂不可用',
    position_initial_not_stable: '起始姿态尚未稳定',
    position_endpoint_error: '目标到位误差超出当前容差',
    position_session_expired: '本次持按时限已到，请松开后重新操作',
    position_input_expired: '手柄输入超时',
    pvat_reference_limit: '本段轨迹触及范围限制，停止已确认，请重新准备',
    pvat_tcp_region: '本段位移超出计算区域，停止已确认，请重新准备',
    pvat_joint_region: '本段关节变化超出计算区域，停止已确认，请重新准备',
    protocol_error: '协议消息无效',
    tracking_lost: '追踪已丢失',
    input_stale: '控制输入已超时',
    control_overrun: '控制周期连续超时',
    invalid_numeric: '控制数据包含无效数值',
    workspace_violation: '目标超出工作空间',
    grasp_workspace: '工具超出工作区，请确认停稳并检查实际位置',
    joint_limit: '目标超出关节限制',
    joint_safety_window: '目标超出仿真关节安全范围',
    ik_joint_jump: '逆解关节变化过大',
    ik_failure_persistent: '逆解连续失败',
    stop_unverified: '停止状态未确认',
    stop_incomplete: '停止完成未确认',
    segment_feedback_expired: '本段反馈超时，控制已中止',
    segment_initial_not_settled: '本段起始反馈不满足准入条件',
    segment_full_endpoint_infeasible: '本段目标超出短段运动限制',
    segment_readiness_lost: '分段控制准入条件已失效',
    segment_authority_revoked: '分段运动权限已撤销',
    segment_acceptance_failed: '本段接受结果核对失败',
    segment_acceptance_changed: '本段接受目标已改变',
    segment_control_fault: '分段控制异常，运动状态未确认',
    finite_fk_timeout: '运动学核对回复超时',
    invalid_joint_count: '机器人关节数据无效',
    ik_unreachable: '目标不可达',
    ik_singular: '目标接近奇异位形',
    backend_disconnected: '仿真后端已断开',
    backend_fault: '仿真后端故障',
    real_robot_disabled: '第一里程碑禁用真机',
    stale_frame: '控制帧超时',
    backend_error: '仿真后端错误',
  };
  return labels[fault] ?? (/^[a-z][a-z0-9_]{0,79}$/.test(fault)?`控制故障（${fault}）`:'控制故障，请查看诊断');
}

export function readableTargetControl(status: TargetControlStatus): string {
  return {
    inactive:'运动权限已关闭', ready:'等待新的手部目标',
    awaiting_reply:'等待本段回执', awaiting_window:'等待本段时间窗口',
    awaiting_feedback:`等待本段反馈 ${status.samples_observed}/${status.samples_required}`,
    fault:'分段控制已中止',
  }[status.phase];
}

export function isStopFailure(fault: string | null): boolean {
  return fault === 'stop_unverified' || fault === 'stop_incomplete';
}

function runtimeIdentityLabel(backend: RuntimeBackend | null, realMode: RealRobotMode | null): string {
  if (backend === null) return '运行环境未确认';
  if (backend === 'LEBAI_DOCKER') return '原厂 Docker 仿真 · LEBAI_DOCKER';
  if (backend === 'LEBAI_FAKE') return '仿真 · LEBAI_FAKE';
  if (backend === 'LEBAI') {
    if (realMode === 'control') return '真机控制 · LEBAI';
    if (realMode === 'readonly') return '真机只读 · LEBAI';
    return '真机模式未确认 · LEBAI';
  }
  return '仅仿真 · SIMULATOR';
}

export function readableConstraint(constraint: ConstraintKind | null): string {
  if (!constraint) return '无';
  return {
    workspace_boundary: '已到达操作边界，保持 Grip 向反方向退回',
    ik_boundary: '当前姿态暂不可达，保持 Grip 退回上一个位置',
    joint_boundary: '已到达关节操作边界，保持 Grip 反向退回',
    motion_continuity_boundary: '运动变化过快，保持 Grip 放慢或反向退回',
    tracking_lag: '机械臂尚未跟上目标',
    self_collision: '机械臂接近自碰撞边界，请将手柄退回',
  }[constraint];
}

function readableRecoveryPhase(phase: RecoveryPhase): string {
  return {
    stopping: '正在确认停止',
    homing: '正在前往工作准备位',
    stabilizing: '正在确认到位与稳定',
  }[phase];
}

type IconName = 'shield' | 'robot' | 'link' | 'target' | 'hand' | 'trigger' | 'clock' | 'gauge' | 'warning' | 'info';

function icon(name: IconName): string {
  const paths: Record<IconName, string> = {
    shield: '<path d="M12 2 20 5v6c0 5.1-3.3 8.7-8 11-4.7-2.3-8-5.9-8-11V5l8-3Z"/><path d="m8.5 11.5 2.2 2.2 4.8-5"/>',
    robot: '<path d="M6 20h12M8 20v-6l3-3 4 2 2-5"/><circle cx="17.5" cy="6" r="2"/><path d="m10 12-2-4 4-3 3 2"/>',
    link: '<path d="m9 15-2 2a4 4 0 0 1-6-6l3-3a4 4 0 0 1 6 0M15 9l2-2a4 4 0 0 1 6 6l-3 3a4 4 0 0 1-6 0M8 16l8-8"/>',
    target: '<circle cx="12" cy="12" r="7"/><circle cx="12" cy="12" r="2"/><path d="M12 1v4M12 19v4M1 12h4M19 12h4"/>',
    hand: '<path d="M7 12V6a1.5 1.5 0 0 1 3 0v5-7a1.5 1.5 0 0 1 3 0v7-6a1.5 1.5 0 0 1 3 0v7-4a1.5 1.5 0 0 1 3 0v7c0 5-3 8-8 8-3 0-5-1.6-6.5-4L2 15a1.7 1.7 0 0 1 2.7-2Z"/>',
    trigger: '<path d="M3 7h8l2 2h6l2 2-2 4h-6l-2-3H7V9H3Z"/><path d="m12 13 2 7h-4l-2-8"/>',
    clock: '<circle cx="12" cy="12" r="9"/><path d="M12 6v6l4 2"/>',
    gauge: '<circle cx="12" cy="12" r="9"/><path d="M5 15a8 8 0 0 1 14 0M12 12l4-4"/>',
    warning: '<path d="m12 3 10 18H2L12 3Z"/><path d="M12 9v5M12 18v.1"/>',
    info: '<circle cx="12" cy="12" r="9"/><path d="M12 11v6M12 7v.1"/>',
  };
  return `<svg class="line-icon line-icon--${name}" aria-hidden="true" viewBox="0 0 24 24">${paths[name]}</svg>`;
}
