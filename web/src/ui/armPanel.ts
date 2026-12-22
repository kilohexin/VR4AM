import {
  PROTOCOL_VERSION,
  type ArmFeedbackMessage,
  type DisarmAckMessage,
  type ClientControlMessage,
  type ConstraintKind,
  type FaultResetRejectReason,
  type FaultResetResultMessage,
  type HomeRejectReason,
  type HomeResultMessage,
  type RecoveryPhase,
  type RuntimeBackend,
  type TeleopMode,
  type TargetControlStatus,
} from '../protocol/messages';
import type {XRSessionStatus} from '../xr/session';
import type {TeleopConnectionStatus} from '../transport/teleopSocket';

export type SendControl = (message: ClientControlMessage) => void;
export type ControlSource = 'desktop' | 'xr';
export type ArmConnectionState = TeleopConnectionStatus['state'];
export type ArmSafetyPhase =
  | 'disconnected'
  | 'fault'
  | 'locked'
  | 'pending'
  | 'armed'
  | 'active'
  | 'stopped';

export type ArmSafetySnapshot = Readonly<{
  phase: ArmSafetyPhase;
  connected: boolean;
  connectionState: ArmConnectionState;
  eligible: boolean;
  armed: boolean;
  pending: boolean;
  stopPending?: boolean;
  mode: TeleopMode;
  fault: string | null;
  faultRecoverable: boolean;
  faultResetPending: boolean;
  homePending?: boolean;
  preparationRequired?: boolean;
  preparationUnlocked?: boolean;
  preparationPending?: boolean;
  constraint: ConstraintKind | null;
  recoveryPhase: RecoveryPhase | null;
}>;

export const RECOVERABLE_FAULTS = new Set([
  'workspace_violation',
  'grasp_workspace',
  'ik_unreachable',
  'ik_singular',
  'joint_safety_window',
]);

const RESET_REJECTION_FEEDBACK: Readonly<Record<FaultResetRejectReason, string>> = {
  no_fault: '当前没有可复位故障。',
  stop_incomplete: '停止尚未完成，请稍后重试。',
  backend_moving: '机械臂仍在运动，请稍后重试。',
  unrecoverable_fault: '该故障无法在线复位，请重启后端并重新检查。',
  control_loop_unavailable: '控制循环不可用，请重启后端并重新检查。',
};

const HOME_REJECTION_FEEDBACK: Readonly<Record<HomeRejectReason, string>> = {
  fault_present: '存在未清除故障，请先完成故障复位。',
  grip_pressed: '请保持 Grip 松开后重试。',
  not_stopped: '机械臂尚未停止，请先停止后重试。',
  control_loop_unavailable: '控制循环不可用，请重启后端并重新检查。',
  home_failed: '无法返回 Home，请稍后重试。',
};

export class ArmPanel {
  readonly backendText = 'SIMULATOR';
  readonly prepareButton: HTMLButtonElement;
  private preparationRequired = false;
  private preparationUnlocked = false;
  private pendingPreparation = false;
  private preparationResultId: string | null = null;
  private readonly prepareLabel: HTMLElement;
  readonly armButton: HTMLButtonElement;
  readonly stopButton: HTMLButtonElement;
  readonly vrButton: HTMLButtonElement;
  readonly arButton: HTMLButtonElement;

  private armed = false;
  private eligible = false;
  private connected = true;
  private connectionState: ArmConnectionState = 'disconnected';
  private fault: string | null = null;
  private constraint: ConstraintKind | null = null;
  private segmentedCandidate = false;
  private recoveryPhase: RecoveryPhase | null = null;
  private requestSequence = 0;
  private pendingArmRequestId: string | null = null;
  private pendingFaultResetId: string | null = null;
  private pendingHomeRequestId: string | null = null;
  private awaitingArmedMode = false;
  private armFeedback: string | null = null;
  private resetFeedback: string | null = null;
  private homeFeedback: string | null = null;
  private gripPressed = true;
  private mode: TeleopMode = 'READY';
  private stopRequested = false;
  private pendingStopRequestId:string|null=null;
  private safetyPublishQueued = false;
  private automationActive = false;
  private vrStarting = false;
  private vrAllowed = true;
  private vrActive = false;
  private arAllowed = false;
  private arSelected = false;
  private homeAllowed = true;
  private readonly armLabel: HTMLElement;
  private readonly stopLabel: HTMLElement;
  private runtimeArmLabel = '解锁仿真';

  constructor(
    container: Element,
    private readonly sendControl: SendControl,
    onEnterVR: () => void = () => {},
    private readonly onSafetyChange: (snapshot: ArmSafetySnapshot) => void = () => {},
    onEnterAR: () => void = () => {},
  ) {
    container.classList.add('command-actions');
    container.innerHTML = `
      <button class="command-button command-button--arm" type="button" disabled>
        ${lockIcon()}<span>解锁仿真</span>
      </button>
      <button class="command-button command-button--prepare" type="button" disabled hidden>
        <span>进入准备姿态</span>
      </button>
      <button class="command-button command-button--stop" type="button">
        ${stopIcon()}<span>停止</span>
      </button>
      <button class="command-button command-button--vr" type="button">
        ${vrIcon()}<span>进入 VR</span>
      </button>
      <button class="command-button command-button--ar" type="button" hidden disabled>
        ${vrIcon()}<span>进入现场 AR</span>
      </button>
    `;

    this.prepareButton = requireButton(container, '.command-button--prepare');
    this.prepareLabel = requireElement(this.prepareButton, 'span');
    this.prepareButton.addEventListener('click', () => this.requestPrepare());
    this.armButton = requireButton(container, '.command-button--arm');
    this.stopButton = requireButton(container, '.command-button--stop');
    this.vrButton = requireButton(container, '.command-button--vr');
    this.arButton = requireButton(container, '.command-button--ar');
    this.armLabel = requireElement(this.armButton, 'span');
    this.stopLabel = requireElement(this.stopButton, 'span');

    this.armButton.addEventListener('click', () => this.requestArm('desktop'));
    this.stopButton.addEventListener('click', () => this.requestStopOrReset('desktop'));
    this.vrButton.addEventListener('click', () => {
      if (!this.vrButton.disabled) onEnterVR();
    });
    this.arButton.addEventListener('click', () => {
      if (!this.arButton.disabled) onEnterAR();
    });
  }

  get isArmed(): boolean {
    return this.armed;
  }

  get isArmPending(): boolean {
    return this.pendingArmRequestId !== null || this.awaitingArmedMode;
  }

  get isStopPending():boolean {return this.pendingStopRequestId!==null;}

  get feedbackText(): string {
    return this.resetFeedback ?? this.homeFeedback ?? this.armFeedback ?? '';
  }

  get safetyState(): ArmSafetySnapshot {
    const phase = this.safetyPhase();
    return Object.freeze({
      phase,
      connected: this.connected && this.mode !== 'DISCONNECTED',
      connectionState: this.connectionState,
      eligible: this.automationActive || phase === 'disconnected' || phase === 'fault'
        ? false
        : this.eligible,
      armed: (phase === 'armed' || phase === 'active') && this.armed,
      pending: this.isArmPending,
      stopPending: this.isStopPending,
      mode: this.mode,
      fault: this.fault,
      faultRecoverable: this.isFaultRecoverable,
      faultResetPending: this.pendingFaultResetId !== null,
      homePending: this.pendingHomeRequestId !== null,
      preparationRequired: this.preparationRequired,
      preparationUnlocked: this.preparationUnlocked,
      preparationPending: this.preparationRequired && (this.pendingPreparation || this.awaitingArmedMode),
      constraint: this.constraint,
      recoveryPhase: this.recoveryPhase,
    });
  }

  observeGrip(grip: boolean): void {
    if (this.automationActive) return;
    const changed = this.gripPressed !== grip;
    const wasEligible = this.eligible;
    this.gripPressed = grip;
    if (
      !grip &&
      !this.fault &&
      this.connected &&
      !this.isAuthoritativelyUnavailable() &&
      !this.isArmPending &&
      this.pendingFaultResetId === null &&
      this.pendingHomeRequestId === null &&
      this.recoveryPhase === null
      && !this.isStopPending && !this.stopRequested && this.mode==='READY'
    ) {
      this.eligible = true;
    }
    // Still evaluate eligibility on every release sample, including after a stop ack.
    if (changed || wasEligible !== this.eligible) this.syncButtonState();
  }

  setConnected(connected: boolean): void {
    this.setConnectionStatus({state: connected ? 'connected' : 'disconnected'});
  }

  setConnectionStatus(status: TeleopConnectionStatus): void {
    this.pendingStopRequestId=null;
    this.connectionState = status.state;
    this.connected = status.state === 'connected';
    if (status.state !== 'connected') this.setRuntimeIdentity(null);
    this.resetToLocked();
  }

  setRuntimeIdentity(backend: RuntimeBackend | null): void {
    this.runtimeArmLabel = backend === 'LEBAI'
      ? '解锁真机'
      : backend === 'LEBAI_FAKE'
        ? '解锁仿真'
        : '解锁仿真';
    this.syncButtonState();
  }

  setTargetControl(status: TargetControlStatus | null): void {
    this.segmentedCandidate = status?.policy === 'segmented_experimental';
    this.syncButtonState();
  }

  setPreparationState(required: boolean, unlocked: boolean): void {
    this.preparationRequired = required;
    this.preparationUnlocked = required && unlocked && !this.fault && this.connected
      && !this.isAuthoritativelyUnavailable();
    this.syncButtonState();
  }

  requestPrepare(source: ControlSource = 'desktop'): boolean {
    if (!this.preparationRequired || !this.preparationUnlocked || !this.connected
        || this.automationActive || this.fault || this.isAuthoritativelyUnavailable()
        || this.armed || this.isArmPending || this.recoveryPhase !== null
        || this.pendingHomeRequestId !== null || this.gripPressed || this.isStopPending || this.stopRequested || this.mode!=='READY') return false;
    const message = this.control('prepare_request', source);
    this.pendingArmRequestId = message.request_id;
    this.pendingPreparation = true;
    this.preparationResultId = message.request_id;
    this.preparationUnlocked = false;
    this.armFeedback = null;
    this.syncButtonState();
    this.sendControl(message);
    return true;
  }

  setAutomationActive(active: boolean): void {
    if (this.automationActive === active) return;
    this.automationActive = active;
    this.syncButtonState();
  }

  setFault(fault: string | null): void {
    if (fault === null && this.pendingFaultResetId !== null) {
      this.syncButtonState();
      return;
    }
    this.fault = fault;
    if (fault) {
      this.armed = false;
      this.eligible = false;
      this.pendingArmRequestId = null;
      this.preparationUnlocked = false;
      this.pendingPreparation = false;
      this.awaitingArmedMode = false;
      this.armFeedback = null;
      this.stopRequested = true;
      if (!RECOVERABLE_FAULTS.has(fault)) this.pendingFaultResetId = null;
      if (!this.isAuthoritativelyUnavailable()) {
        this.mode = this.connected ? 'DISARMED' : 'DISCONNECTED';
      }
      this.syncButtonState();
    } else {
      this.syncButtonState();
    }
  }

  setConstraint(constraint: ConstraintKind | null): void {
    this.constraint = constraint;
    this.syncButtonState();
  }

  setRecoveryPhase(phase: RecoveryPhase | null): void {
    this.recoveryPhase = phase;
    if (phase !== null) this.eligible = false;
    this.syncButtonState();
  }

  setMode(mode: TeleopMode): void {
    this.mode = mode;
    if (mode === 'READY'&&!this.isStopPending) this.stopRequested = false;
    const authoritativeArmed =
      !this.stopRequested && (mode === 'ARMED' || mode === 'ACTIVE' || mode === 'HOLD')
      &&(this.pendingArmRequestId===null||this.awaitingArmedMode||mode==='ARMED');
    this.armed = authoritativeArmed;
    if (authoritativeArmed) {
      this.pendingArmRequestId = null;
      this.preparationUnlocked = false;
      this.pendingPreparation = false;
      this.awaitingArmedMode = false;
    }
    if (
      mode === 'FAULT' ||
      mode === 'STALE' ||
      mode === 'DISCONNECTED' ||
      mode === 'DISARMED'
    ) {
      this.eligible = false;
      this.pendingArmRequestId = null;
      this.preparationUnlocked = false;
      this.pendingPreparation = false;
      this.awaitingArmedMode = false;
    }
    this.syncButtonState();
  }

  handleArmFeedback(message: ArmFeedbackMessage): void {
    if (message.request_id !== this.pendingArmRequestId
        && !(message.type === 'prepare_rejected' && message.request_id === this.preparationResultId)) return;
    const preparing = this.pendingPreparation || message.type === 'prepare_rejected';
    this.preparationResultId = null;
    if (preparing !== (message.type === 'prepare_ack' || message.type === 'prepare_rejected')) return;
    this.pendingArmRequestId = null;
    this.pendingPreparation = false;
    this.eligible = false;
    this.armed = false;
    if (message.type === 'arm_ack' && this.preparationRequired) {
      this.preparationUnlocked = true;
      this.awaitingArmedMode = false;
      this.armFeedback = null;
    } else if (message.type === 'arm_ack' || message.type === 'prepare_ack') {
      this.awaitingArmedMode = true;
      this.armFeedback = null;
    } else {
      this.preparationUnlocked = false;
      this.awaitingArmedMode = false;
      this.armFeedback = preparing ? '准备未完成，请查看故障；重新解锁后再准备' : '解锁请求被拒绝，请松开 Grip 后重试';
    }
    this.syncButtonState();
  }

  resetToLocked(): void {
    this.preparationResultId = null;
    this.armed = false;
    this.eligible = false;
    this.gripPressed = true;
    this.pendingArmRequestId = null;
    this.preparationUnlocked = false;
    this.pendingPreparation = false;
    this.awaitingArmedMode = false;
    this.armFeedback = null;
    this.pendingFaultResetId = null;
    this.resetFeedback = null;
    this.pendingHomeRequestId = null;
    this.homeFeedback = null;
    this.constraint = null;
    this.recoveryPhase = null;
    this.stopRequested = true;
    this.mode = this.connected ? 'DISARMED' : 'DISCONNECTED';
    this.syncButtonState();
  }

  onSocketReconnect(): void {
    this.resetToLocked();
  }

  setVRStatus(status: XRSessionStatus): void {
    const label = requireElement(this.vrButton, 'span');
    const arLabel = requireElement(this.arButton, 'span');
    this.vrStarting = status.state === 'starting';
    this.vrActive = status.state === 'active';
    this.arSelected = (status.state === 'starting' || status.state === 'active') && status.mode === 'immersive-ar';
    this.syncXRButtons();
    this.vrButton.dataset.state = this.arSelected ? 'idle' : status.state;
    this.arButton.dataset.state = this.arSelected ? status.state : 'idle';
    this.vrButton.title = status.state === 'error' ? status.message : '';
    label.textContent = this.arSelected ? '进入 VR' : status.state === 'starting'
      ? '正在进入 VR'
      : status.state === 'active'
        ? '退出 VR'
        : '进入 VR';
    arLabel.textContent = '进入现场 AR';
    if (this.arSelected) {
      arLabel.textContent = status.state === 'starting' ? status.message ?? '正在进入 AR' : '退出 AR';
    }
    if (!this.arSelected && status.state==='starting' && status.message) label.textContent=status.message;
  }

  setVRAllowed(allowed:boolean):void {
    if (this.vrAllowed === allowed) return;
    this.vrAllowed=allowed;
    this.syncButtonState();
  }

  setARAllowed(allowed: boolean): void {
    if (this.arAllowed === allowed) return;
    this.arAllowed = allowed;
    this.syncXRButtons();
  }

  setHomeAllowed(allowed: boolean): void {
    if (this.homeAllowed === allowed) return;
    this.homeAllowed = allowed;
    this.syncButtonState();
  }

  private syncXRButtons(): void {
    this.vrButton.disabled = this.automationActive || this.vrStarting || this.arSelected
      || (!this.vrAllowed && !this.vrActive);
    this.arButton.hidden = !this.arAllowed && !this.arSelected;
    this.arButton.disabled = this.automationActive || this.vrStarting
      || (this.vrActive ? !this.arSelected : !this.arAllowed);
  }

  requestXRPrimaryAction(): boolean {
    // Each call comes from a fresh released A edge. An acknowledgement alone
    // never starts preparation; both actions keep their original guards.
    return this.preparationUnlocked ? this.requestPrepare('xr') : this.requestArm('xr');
  }

  requestArm(source: ControlSource = 'desktop'): boolean {
    if (
      this.automationActive ||
      !this.connected ||
      !this.eligible ||
      this.fault ||
      this.isAuthoritativelyUnavailable() ||
      this.armed ||
      this.preparationUnlocked ||
      this.isArmPending ||
      this.pendingHomeRequestId !== null ||
      this.recoveryPhase !== null
      || this.isStopPending || this.stopRequested || this.mode!=='READY'
    ) {
      return false;
    }
    const message = this.control('arm_request', source);
    this.pendingArmRequestId = message.request_id;
    this.eligible = false;
    this.armFeedback = null;
    this.homeFeedback = null;
    this.syncButtonState();
    this.sendControl(message);
    return true;
  }

  requestDisarm(source: ControlSource = 'desktop'): void {
    if (this.automationActive) return;
    const message=this.control('disarm',source);
    this.noteStopRequested(message.request_id);
    this.sendControl(message);
  }

  noteStopRequested(requestId:string):void {
    this.pendingStopRequestId=requestId;
    this.preparationResultId = null;
    this.armed = false;
    this.eligible = false;
    this.pendingArmRequestId = null;
    this.preparationUnlocked = false;
    this.pendingPreparation = false;
    this.awaitingArmedMode = false;
    this.armFeedback = null;
    this.stopRequested = true;
    this.syncButtonState();
  }

  handleDisarmAck(message:DisarmAckMessage):void {
    if(message.request_id!==this.pendingStopRequestId)return;
    this.pendingStopRequestId=null;
    // Completion of a stop transaction grants no new control authority.
    // A fresh READY state and released input must still arrive.
    this.eligible=false;
    this.syncButtonState();
  }

  requestStopOrReset(source: ControlSource = 'desktop'): void {
    if (this.automationActive) return;
    if (this.isStopPending) {
      if (!this.fault) this.requestDisarm(source);
      return;
    }
    if (this.fault) {
      if (!this.isFaultRecoverable) return;
      if (!this.connected || this.gripPressed || this.pendingFaultResetId !== null) return;
      const message = this.control('reset_fault', source);
      this.pendingFaultResetId = message.request_id;
      this.resetFeedback = null;
      this.eligible = false;
      this.syncButtonState();
      this.sendControl(message);
      return;
    }
    if (this.isUnlockedOrMoving()) {
      this.requestDisarm(source);
      return;
    }
    if (!this.homeAllowed || this.segmentedCandidate || this.preparationRequired) {
      this.requestDisarm(source);
      return;
    }
    if (this.pendingHomeRequestId !== null || this.recoveryPhase !== null) return;
    const stopped = this.mode === 'DISARMED' || (!this.armed && this.mode === 'READY');
    if (stopped && this.connected && !this.gripPressed) {
      const message = this.control('home_request', source);
      this.pendingHomeRequestId = message.request_id;
      this.resetFeedback = null;
      this.homeFeedback = null;
      this.eligible = false;
      this.syncButtonState();
      this.sendControl(message);
      return;
    }
    this.requestDisarm(source);
  }

  handleFaultResetResult(message: FaultResetResultMessage): void {
    if (message.request_id !== this.pendingFaultResetId) return;
    this.pendingFaultResetId = null;
    if (message.accepted) {
      this.fault = null;
      this.resetFeedback = null;
      this.resetToLocked();
      return;
    }
    this.resetFeedback = RESET_REJECTION_FEEDBACK[message.reason];
    this.syncButtonState();
  }

  handleHomeResult(message: HomeResultMessage): void {
    if (message.request_id !== this.pendingHomeRequestId) return;
    this.pendingHomeRequestId = null;
    if (message.accepted) {
      this.homeFeedback = null;
      this.resetToLocked();
      return;
    }
    this.armed = false;
    this.eligible = false;
    this.pendingArmRequestId = null;
    this.preparationUnlocked = false;
    this.pendingPreparation = false;
    this.awaitingArmedMode = false;
    this.stopRequested = true;
    this.mode = this.connected ? 'DISARMED' : 'DISCONNECTED';
    this.homeFeedback = HOME_REJECTION_FEEDBACK[message.reason];
    this.syncButtonState();
  }

  private control(
    type: 'arm_request' | 'prepare_request' | 'disarm' | 'reset_fault' | 'home_request',
    source: ControlSource,
  ): ClientControlMessage {
    this.requestSequence += 1;
    return {
      v: PROTOCOL_VERSION,
      type,
      request_id: `${source}-${type}-${this.requestSequence}`,
    };
  }

  private safetyPhase(): ArmSafetyPhase {
    if (!this.connected || this.mode === 'DISCONNECTED') return 'disconnected';
    if (this.fault || this.mode === 'FAULT' || this.mode === 'STALE') return 'fault';
    if (this.isArmPending) return 'pending';
    if (this.stopRequested || this.mode === 'DISARMED') return 'stopped';
    if (this.mode === 'ACTIVE' && this.armed) return 'active';
    if (this.armed) return 'armed';
    return 'locked';
  }

  private isAuthoritativelyUnavailable(): boolean {
    return this.mode === 'DISCONNECTED' || this.mode === 'FAULT' || this.mode === 'STALE';
  }

  private isUnlockedOrMoving(): boolean {
    return (
      this.preparationUnlocked ||
      this.mode === 'ARMED' ||
      this.mode === 'ACTIVE' ||
      this.mode === 'HOLD' ||
      this.armed ||
      this.isArmPending
    );
  }

  private get isFaultRecoverable(): boolean {
    return !this.segmentedCandidate && this.fault !== null && RECOVERABLE_FAULTS.has(this.fault);
  }

  private syncButtonState(): void {
    this.prepareButton.hidden = !this.preparationRequired;
    this.prepareButton.disabled = !this.preparationUnlocked || !this.connected
      || this.automationActive || Boolean(this.fault) || this.armed || this.isArmPending
      || this.recoveryPhase !== null || this.gripPressed || this.isStopPending;
    this.prepareLabel.textContent = this.isArmPending && (this.pendingPreparation || this.awaitingArmedMode)
      ? this.recoveryPhase === 'stabilizing' ? '正在确认到位' : '正在前往准备位'
      : this.armed ? '已到准备位' : '进入准备姿态';
    if (this.preparationRequired && this.armFeedback) this.prepareLabel.textContent = '准备未完成';
    if (this.isStopPending&&!this.fault)this.prepareLabel.textContent='等待停止确认';
    this.prepareButton.title = this.armFeedback ?? '进入已保存的工作准备姿态；到位前操纵保持锁定';
    if (this.automationActive) {
      this.armButton.disabled = true;
      this.armButton.dataset.state = 'automation';
      this.armLabel.textContent = '离线演练运行中';
      this.armButton.title = '自动演练拥有控制权';
      this.armButton.setAttribute('aria-label', '离线演练运行中，手动控制已锁定');
      this.stopLabel.textContent = '离线演练运行中';
      this.stopButton.disabled = true;
      this.stopButton.title = '请使用离线演练面板停止';
      this.syncXRButtons();
      this.publishSafetyChange();
      return;
    }
    this.armButton.disabled =
      !this.connected ||
      !this.eligible ||
      this.armed ||
      this.preparationUnlocked ||
      Boolean(this.fault) ||
      this.isArmPending ||
      this.pendingHomeRequestId !== null ||
      this.recoveryPhase !== null || this.isStopPending || this.mode!=='READY';
    this.armButton.dataset.state = this.armed
      ? 'armed'
      : this.isArmPending
        ? 'pending'
        : this.eligible
          ? 'ready'
          : 'locked';
    this.armLabel.textContent = this.preparationUnlocked || (this.preparationRequired && (this.pendingPreparation || this.armed)) ? '已解锁' : this.isArmPending && this.recoveryPhase
      ? this.recoveryPhase === 'homing' ? '正在前往准备位' : this.recoveryPhase === 'stabilizing' ? '正在确认到位' : '正在准备'
      : this.armFeedback
      ? '解锁被拒绝'
      : this.isArmPending
        ? '正在解锁'
        : this.runtimeArmLabel;
    this.armButton.title = this.armFeedback ?? '';
    if(this.isStopPending&&!this.fault){
      this.armLabel.textContent='等待停止确认';this.armButton.title='停止事务尚未返回，暂不能解锁或准备';
    }
    this.armButton.setAttribute(
      'aria-label',
      this.isStopPending&&!this.fault ? '等待停止确认' : this.fault
        ? '故障状态，无法解锁仿真'
        : this.armFeedback
          ? this.armFeedback
          : this.preparationRequired && (this.pendingPreparation || this.awaitingArmedMode)
            ? '已解锁，正在准备'
          : this.preparationUnlocked
            ? '已解锁'
          : this.isArmPending
            ? '正在等待后端确认解锁'
            : this.armed
              ? '仿真已解锁'
              : this.runtimeArmLabel,
    );
    if (this.pendingFaultResetId !== null) {
      this.stopLabel.textContent = this.recoveryPhase === 'stopping'
        ? '正在确认停止…'
        : this.recoveryPhase === 'homing'
          ? '正在回到初始姿态…'
          : this.recoveryPhase === 'stabilizing'
            ? '正在确认 Home 稳定…'
            : '复位中…';
      this.stopButton.disabled = true;
    } else if (this.isFaultRecoverable) {
      this.stopLabel.textContent = '复位故障';
      this.stopButton.disabled = !this.connected || this.gripPressed;
    } else if (this.fault) {
      this.stopLabel.textContent = '无法在线复位';
      this.stopButton.disabled = true;
    } else if (this.isUnlockedOrMoving()) {
      this.stopLabel.textContent = '停止';
      this.stopButton.disabled = false;
    } else if (this.pendingHomeRequestId !== null || this.recoveryPhase !== null) {
      this.stopLabel.textContent = '正在返回 Home…';
      this.stopButton.disabled = true;
    } else {
      const stopped = this.mode === 'DISARMED' || (!this.armed && this.mode === 'READY');
      const canRequestHome = this.homeAllowed && !this.isStopPending && !this.preparationRequired
        && !this.segmentedCandidate && stopped && !this.isArmPending && this.connected && !this.gripPressed;
      this.stopLabel.textContent = canRequestHome ? '回到 Home' : '停止';
      this.stopButton.disabled = false;
    }
    this.stopButton.title = this.resetFeedback ?? this.homeFeedback ?? '';
    this.syncXRButtons();
    this.publishSafetyChange();
  }

  private publishSafetyChange(): void {
    if (this.safetyPublishQueued) return;
    this.safetyPublishQueued = true;
    queueMicrotask(() => {
      this.safetyPublishQueued = false;
      try {
        this.onSafetyChange(this.safetyState);
      } catch {
        // Safety consumers must never interrupt or reorder control transport.
      }
    });
  }
}

function requireButton(container: Element, selector: string): HTMLButtonElement {
  const button = container.querySelector<HTMLButtonElement>(selector);
  if (!button) throw new Error(`缺少控制按钮: ${selector}`);
  return button;
}

function requireElement<T extends HTMLElement>(container: Element, selector: string): T {
  const element = container.querySelector<T>(selector);
  if (!element) throw new Error(`缺少控制元素: ${selector}`);
  return element;
}

function lockIcon(): string {
  return `<svg aria-hidden="true" viewBox="0 0 24 24"><rect x="5" y="10" width="14" height="11" rx="1"/><path d="M8 10V7a4 4 0 0 1 8 0v3"/></svg>`;
}

function stopIcon(): string {
  return `<svg aria-hidden="true" viewBox="0 0 24 24"><rect x="6" y="6" width="12" height="12" rx="1"/></svg>`;
}

function vrIcon(): string {
  return `<svg aria-hidden="true" viewBox="0 0 24 24"><path d="M4 7h16a2 2 0 0 1 2 2v7a3 3 0 0 1-5.3 1.9L14.3 15H9.7l-2.4 2.9A3 3 0 0 1 2 16V9a2 2 0 0 1 2-2Z"/><circle cx="7.5" cy="11" r="1"/><circle cx="16.5" cy="11" r="1"/></svg>`;
}
