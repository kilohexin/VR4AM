import './styles.css';
import {desktopOwnsInput,type TeleopFrameSource} from './appFrameForwarding';
import {
  PROTOCOL_VERSION,
  supportsArmSweepAR,
  type DiagnosticsMessage,
  type RobotStateMessage,
  type VRFrame,
  type Pose,
  type ClientControlMessage,
} from './protocol/messages';
import {RobotStateBuffer} from './robot/robotState';
import {SimulationScene} from './scenes/simulationScene';
import type {RobotRuntimeSummary} from './scenes/vrSafetyPanel';
import {resolveTeleopSocketUrl,teleopEnvironment} from './transport/socketUrl';
import {TeleopSocket,type TeleopConnectionStatus} from './transport/teleopSocket';
import {ArmPanel} from './ui/armPanel';
import {Hud} from './ui/hud';
import {PositionTelemetryPanel} from './ui/positionTelemetryPanel';
import {HoldControlPanel} from './ui/holdControlPanel';
import {FinitePositionInput} from './ui/finitePositionInput';
import {FiniteXRInput,finiteXRTransportFrame} from './xr/finiteInput';
import {SimulationSettingsPanel} from './ui/simulationSettingsPanel';
import {DockerSweepSettingsPanel,type DockerSweepSettings,type DockerSweepSettingsUpdate} from './ui/dockerSweepSettingsPanel';
import {LatencyTracker} from './ui/latency';
import {DiagnosticsPanel, DiagnosticsUpdateCoordinator} from './ui/diagnosticsPanel';
import {XRSessionController, type XRSessionStatus} from './xr/session';

const app = document.querySelector<HTMLElement>('#app');
if (!app) throw new Error('页面缺少仿真界面容器');

type Environment = 'docker' | 'real';
const routeEnvironment = teleopEnvironment(window.location.pathname);
const unified = import.meta.env.VITE_UNIFIED_TELEOP === true || routeEnvironment !== null;
let environment: Environment | null = unified
  ? routeEnvironment === 'real' || new URLSearchParams(window.location.search).get('mode') === 'real'
    ? 'real' : 'docker'
  : null;
const hud = new Hud(app);
const environmentButtons = new Map<Environment, HTMLButtonElement>();
let connectButton: HTMLButtonElement | undefined;
let entryStatus: HTMLElement | undefined;
let connectionStatus: TeleopConnectionStatus = {state: 'disconnected'};
let connecting = false;
let connectionAttempted = false;
const diagnosticsPanel = new DiagnosticsPanel(hud.diagnosticsContainer);
const stateBuffer = new RobotStateBuffer();
const latency = new LatencyTracker(512);
const pendingFrames = new Map<number, number>();
const diagnosticsUpdates = new DiagnosticsUpdateCoordinator(
  diagnosticsPanel,
  applyDiagnosticsRuntime,
  () => ({currentMs: latency.current, p95Ms: latency.p95()}),
);

let scene: SimulationScene;
let armPanel: ArmPanel;
let xrController: XRSessionController;
let settingsPanel: SimulationSettingsPanel | undefined;
let positionTelemetry: PositionTelemetryPanel | undefined;
let sweepSettingsPanel: DockerSweepSettingsPanel;
let sweepSettingsRequested = false;
let sweepSettingsGeneration = 0;
let connectionState = false;
let latestRobotState: RobotStateMessage | null = null;
let latestDiagnostics: DiagnosticsMessage | null = null;
let xrState: XRSessionStatus['state'] = 'idle';
let vrControlSequence = 0;
let scaleRequestSequence = 0;
let pendingScaleRequestId: string | null = null;
let latestGrip = false;
let preferredScaleAttempted = false;
let holdPanel:HoldControlPanel;
let lastManualFrame:VRFrame|null=null;
let desktopSequence=0;
let lastRobotStateReceivedMs=Number.NEGATIVE_INFINITY;
let positionGeneration:number|null=null;
let positionStopSuppressed=false;

let socket = createSocket();

function createSocket(): TeleopSocket {
  const prefix = environment ? `/teleop/${environment}` : '';
  return new TeleopSocket(
  resolveTeleopSocketUrl(window.location, import.meta.env.VITE_TELEOP_WS_URL, prefix, environment==='real'),
  (state) => onRobotState(state),
  undefined,
  (status) => {
    connectionStatus = status;
    connecting = false;
    connectionState = status.state === 'connected';
    scene?.resetConnection();
    pendingFrames.clear();
    latency.reset();
    hud.setConnectionStatus(status);
    hud.setLatency(null, null);
    armPanel?.setConnectionStatus(status);
    xrController?.setConstraint(null);
    if (status.state !== 'connected') {
      finiteXR?.reset('xr_disconnected');
      positionGeneration=null;
      latestGrip = false;
      pendingScaleRequestId = null;
      latestRobotState = null;
      positionTelemetry?.update(null);
      armPanel?.setARAllowed(false);
      sweepSettingsRequested = false;
      sweepSettingsGeneration++;
      sweepSettingsPanel?.setSettings(null);
      latestDiagnostics = null;
      preferredScaleAttempted = false;
      hud.setRuntimeIdentity(null, null);
      armPanel?.setRuntimeIdentity(null);
      diagnosticsUpdates.clear();
      scene?.setRuntimeSummary(emptyRuntimeSummary());
    }
    refreshHoldPanel();
    updateConsoleEntry();
  },
  (message) => {
    armPanel?.handleArmFeedback(message);
  },
  (message) => {
    armPanel?.handleFaultResetResult(message);
  },
  (message) => {
    armPanel?.handleHomeResult(message);
  },
  (message) => onDiagnostics(message),
  undefined,
  (message) => {
    if (message.request_id !== pendingScaleRequestId) return;
    pendingScaleRequestId = null;
    if (latestRobotState) {
      latestRobotState = {...latestRobotState, translation_scale: message.translation_scale};
    }
    settingsPanel?.handleResult(message);
    refreshSettingsPanel();
  },
  (message)=>{holdPanel?.onGripperResult(message);finiteXR?.onGripperResult(message);refreshArClawPreview();},
  (message)=>armPanel?.handleDisarmAck(message),
  !unified,
  );
}

const positionInput=new FinitePositionInput(message=>socket.sendPositionInput(message),(reason)=>{
 if(!positionStopSuppressed&&connectionState)sendControl({v:1,type:'disarm',request_id:`finite-abort-${reason??'cancel'}-${Date.now()}`});
});
const finiteXR=new FiniteXRInput(positionInput,m=>socket.sendGripper(m),id=>socket.cancelGripper(id));

armPanel = new ArmPanel(
  hud.actionContainer,
  sendControl,
  () => void (xrController.isActive ? xrController.exitVR() : xrController.enterVR()),
  (snapshot) => { scene?.setArmSafetyState(snapshot); refreshHoldPanel(); },
  () => {
    if (xrController.isAR) void xrController.exitVR();
    else if (armSweepARAvailable()) void xrController.enterAR();
  },
);
armPanel.setConnectionStatus({state: 'disconnected'});
if(unified)armPanel.setVRAllowed(false);
holdPanel=new HoldControlPanel(hud.desktopControlContainer,(message)=>socket.sendGripper(message),
 ()=>performance.now(),()=>{
  if(connectionState&&lastManualFrame&&xrState!=='active')
   sendFrame({...lastManualFrame,client_mono_ms:performance.now(),
    visibility:document.visibilityState==='visible'?'visible':'hidden'},'manual');
 },requestId=>socket.cancelGripper(requestId),(vector,event,reason,pitch,spin)=>{
  if(!desktopOwnsInput(xrState))return; // A disabled desktop panel cannot revoke the XR owner's gesture.
  if(event==='held')positionInput.offer(vector,pitch,spin);
  else if(event==='release')positionInput.release();
  else positionInput.abort(reason);
 });

scene = new SimulationScene(hud.sceneContainer, {
  stateBuffer,
  onFrame: sendFrame,
  onController: updateController,
  onError: (message) => hud.showSceneError(message),
});
scene.setArmSafetyState(armPanel.safetyState);

xrController = new XRSessionController({
  xr: navigator.xr,
  host: scene,
  onFrame: (frame,head,workspaceYaw) => sendFrame(frame, 'xr',head,workspaceYaw),
  usesBidirectionalSpin: () => latestRobotState?.backend==='LEBAI'
    && latestRobotState.finite_position?.continuous_sweep===true
    && latestRobotState.finite_position.spin_enabled===true
    && latestRobotState.finite_position.bidirectional_spin===true,
  usesAlignedWorkspace: () => latestRobotState?.backend==='LEBAI_DOCKER'
    && (latestRobotState.finite_position?.grip_xyz===true||latestRobotState.finite_position?.arm_sweep===true),
  onController: updateController,
  onArmRequest: () => { if (xrCanOperate()) armPanel.requestXRPrimaryAction(); },
  onGraspButton:pressed=>{ if (xrCanOperate() && (!xrController.isAR || armPanel.isArmed)) finiteXR.graspButton(pressed); },
  onClawHold:(direction,time,tracked)=>{
    if(xrCanOperate()) finiteXR.holdClaw(direction,time,tracked);
    else if(direction===0) finiteXR.holdClaw(0,time,false);
    if(tracked===false)refreshArClawPreview();
  },
  onStopOrResetRequest: () => { if (xrCanOperate()) armPanel.requestStopOrReset('xr'); },
  onControllerSupport: (supported) => scene.setQuestControllerSupport(supported),
  onDisarm: sendVRDisarm,
  onLockReset: () => armPanel.resetToLocked(),
  onStatus: updateXRStatus,
});

if (unified) setupUnifiedConsole();
else settingsPanel = new SimulationSettingsPanel(hud.settingsContainer, requestSimulationScale, () => scene.resetCameraView());
sweepSettingsPanel = new DockerSweepSettingsPanel(hud.settingsContainer, fetchSweepSettings, unified);

scene.start();
if(!unified)socket.connect();

window.addEventListener('pagehide', disposeForPageExit);
window.addEventListener('beforeunload', disposeForPageExit);

function setupUnifiedConsole(): void {
  app!.classList.add('unified-console');
  const switcher = document.createElement('div');
  switcher.className = 'environment-switch';
  switcher.setAttribute('role', 'group');
  switcher.setAttribute('aria-label', '控制环境');
  for (const [target, label] of [['docker', '仿真'], ['real', '真机']] as const) {
    const button = document.createElement('button');
    button.type = 'button';
    button.textContent = label;
    button.addEventListener('click', () => selectEnvironment(target));
    switcher.append(button);
    environmentButtons.set(target, button);
  }
  entryStatus = document.createElement('span');
  entryStatus.className = 'entry-status';
  entryStatus.setAttribute('role', 'status');
  app!.querySelector('.brand-lockup')!.append(switcher, entryStatus);

  connectButton = document.createElement('button');
  connectButton.type = 'button';
  connectButton.className = 'command-button console-entry-button';
  connectButton.addEventListener('click', () => {
    if (environment === 'real' && connectionState) {
      const hadOwner = latestRobotState?.backend === 'LEBAI';
      socket.close();
      if (hadOwner) {
        // Ending the browser connection says nothing about physical stopping.
        connectionStatus = {state:'ended',message:'已断开，请在新会话就绪后刷新。'};
        hud.setConnectionStatus(connectionStatus);
      }
      if (xrController.isAR || xrState === 'starting') void xrController.exitVR();
      socket = createSocket();
      connectionAttempted = false;
      updateConsoleEntry();
      return;
    }
    if (environment === 'real' && (!window.isSecureContext || !navigator.xr)) {
      hud.showSceneError('请在头显浏览器中打开此 HTTPS 页面，再点击「连接真机」。');
      return;
    }
    hud.clearSceneError();
    connectionAttempted = connecting = true;
    updateConsoleEntry();
    socket.connect();
  });
  hud.actionContainer.append(connectButton);

  const resetView = document.createElement('button');
  resetView.type = 'button';
  resetView.textContent = '复位视角';
  resetView.className = 'scene-reset-view';
  resetView.addEventListener('click', () => scene.resetCameraView());
  hud.sceneContainer.parentElement!.append(resetView);

  const rail = hud.settingsContainer.parentElement!;
  hud.settingsContainer.setAttribute('aria-label', '跟随参数');
  positionTelemetry = new PositionTelemetryPanel(rail);
  const details = document.createElement('details');
  details.className = 'console-details';
  const summary = document.createElement('summary');
  summary.textContent = '状态与诊断';
  const statusRows = document.createElement('div');
  statusRows.className = 'console-details-body';
  statusRows.append(...rail.querySelectorAll('.status-row:not(.fault-row, .constraint-row)'), hud.diagnosticsContainer);
  details.append(summary, statusRows);
  const desktop = document.createElement('details');
  desktop.className = 'console-details console-desktop-controls';
  const controlSummary = document.createElement('summary');
  controlSummary.textContent = '网页手动控制';
  desktop.append(controlSummary, hud.desktopControlContainer);
  rail.append(desktop, details);
  updateConsoleEntry();
}

function canSwitchEnvironment(): boolean {
  return !connecting && (xrState === 'idle' || xrState === 'error') && !latestGrip
    && !armPanel.isArmed && !armPanel.isArmPending && !armPanel.isStopPending
    && (!connectionState || (latestRobotState?.robot_state === 'IDLE'
      && !['planning', 'executing', 'draining'].includes(latestRobotState.finite_position?.phase ?? '')));
}

function selectEnvironment(target: Environment): void {
  if (environment === target || !canSwitchEnvironment()) return;
  socket.close();
  environment = target;
  socket = createSocket();
  connectionAttempted = false;
  connectionStatus = {state: 'disconnected'};
  hud.clearSceneError();
  sweepSettingsPanel.setSettings(null);
  updateConsoleEntry();
}

function updateConsoleEntry(): void {
  if (!connectButton || !entryStatus) return;
  app!.dataset.environment = environment ?? '';
  const label = environment === 'real' ? '真机' : '仿真';
  const ready = connectionState && latestRobotState !== null;
  const states: Record<TeleopConnectionStatus['state'], string> = {
    connected: ready ? '已连接' : '等待设备状态',
    disconnected: connectionAttempted ? '连接已中断' : '未连接',
    ended: '已断开，等待新会话',
    faulted: '后端故障已锁存',
    occupied: '控制端已被占用',
    unreachable: '后端不可达',
    reconnecting: '正在重连',
  };
  const statusText = `${label} · ${connecting ? '正在连接' : states[connectionStatus.state]}`;
  if (entryStatus.textContent !== statusText) entryStatus.textContent = statusText;
  entryStatus.dataset.connected = String(ready);
  for (const [target, button] of environmentButtons) {
    button.setAttribute('aria-pressed', String(target === environment));
    button.disabled = !canSwitchEnvironment();
  }
  const canDisconnect = environment === 'real' && connectionState;
  connectButton.textContent = canDisconnect ? '断开真机' : `连接${label}`;
  connectButton.hidden = !canDisconnect && (ready || xrState === 'active' || xrState === 'starting');
  connectButton.disabled = !canDisconnect && (connecting || connectionState || connectionStatus.state === 'faulted' || connectionStatus.state === 'ended');
  armPanel.vrButton.hidden = environment !== 'docker' || (!ready && xrState !== 'active' && xrState !== 'starting');
  armPanel.setHomeAllowed(environment !== 'real');
  armPanel.setVRAllowed(environment === 'docker' && ready && latestRobotState?.finite_position?.vr_enabled === true);
  armPanel.setARAllowed(environment === 'real' && armSweepARAvailable());
}

function updateController(controller: {tracking: boolean; grip: boolean; trigger: number}): void {
  const gripChanged = latestGrip !== controller.grip;
  latestGrip = controller.grip;
  hud.setController(controller);
  if (controller.tracking) armPanel.observeGrip(controller.grip);
  if (gripChanged) refreshSettingsPanel();
}

function sendVRDisarm(): void {
  vrControlSequence += 1;
  sendControl({
    v: PROTOCOL_VERSION,
    type: 'disarm',
    request_id: `vr-disarm-${vrControlSequence}`,
    client_mono_ms: performance.now(),
  });
}

function sendControl(message:ClientControlMessage):void {
  if(message.type!=='disarm'){socket.sendControl(message);return;}
  positionStopSuppressed=true;
  try {
    armPanel?.noteStopRequested(message.request_id);
    socket.sendControl(message);
    holdPanel?.cancel();
    finiteXR?.reset('operator_stop');
  } finally {positionStopSuppressed=false;}
}

function updateXRStatus(status: XRSessionStatus): void {
  if(status.state!==xrState){
    finiteXR.reset('xr_source_changed');
    positionInput.reset(`${status.state==='active'?'xr':'web'}-finite-${crypto.randomUUID()}`,positionGeneration??0);
  }
  xrState = status.state;
  hud.setXRInputState(status.state);
  refreshHoldPanel();
  armPanel.setVRStatus(status);
  if (status.state === 'starting') {
    pendingFrames.clear();
    latency.reset();
    hud.setLatency(null, null);
  } else if (status.state === 'error') {
    hud.showSceneError(status.message);
  } else if (status.state === 'active') {
    hud.clearSceneError();
  }
  refreshSettingsPanel();
  maybeRestorePreferredScale();
}

function sendFrame(frame: VRFrame, source: TeleopFrameSource, head?:Pose|null,workspaceYaw?:number|null): void {
  if(source==='offline_rehearsal')return;
  if(source==='xr'&&!xrCanOperate())return;
  if(source==='xr'&&latestRobotState?.finite_position){
    if(latestRobotState.finite_position.continuous_sweep){
      // Keep reporting headset health during a stop. A late ARMED frame
      // cannot re-authorize the tool or a new Grip until the panel re-arms.
      if(latestRobotState.backend==='LEBAI' && !armPanel.isArmed
          && (armPanel.isStopPending || ['ARMED','ACTIVE','HOLD'].includes(latestRobotState.mode))){
        sendFrameToSocket(finiteXRTransportFrame(frame));
        refreshArClawPreview();
        return;
      }
      const includeToolTrigger=latestRobotState.backend==='LEBAI'
        &&latestRobotState.finite_position.grasp_pose!=null&&latestRobotState.finite_position.spin_enabled===true;
      sendFrameToSocket(finiteXRTransportFrame(frame,includeToolTrigger,latestRobotState.finite_position.bidirectional_spin===true));
      finiteXR.apply(frame,head,workspaceYaw);
      refreshArClawPreview();
      return;
    }
    finiteXR.apply(frame,head,workspaceYaw);
    frame=finiteXRTransportFrame(frame);
  }
  if(source==='manual'&&holdPanel){
   lastManualFrame=frame;
   frame=holdPanel.applyFrame(frame);
   frame={...frame,seq:desktopSequence++};
   updateController({tracking:frame.tracking_valid,grip:frame.right.grip,trigger:frame.right.trigger});
  }
  sendFrameToSocket(frame);
}

function refreshArClawPreview():void {
  if(xrController?.isAR&&latestRobotState?.backend==='LEBAI')scene?.setArClawPreview(finiteXR.clawPreview);
}

function armSweepARAvailable(): boolean {
  return (!unified || environment === 'real') && connectionState && supportsArmSweepAR(latestRobotState);
}

function sweepSettingsAvailable(): boolean {
  const state = latestRobotState;
  return connectionState && state?.finite_position?.arm_sweep === true
    && (state.backend === 'LEBAI_DOCKER'
      || (state.backend === 'LEBAI' && state.finite_position.continuous_sweep === true));
}

function xrCanOperate(): boolean {
  return !xrController?.isAR || armSweepARAvailable();
}

function sendFrameToSocket(frame: VRFrame): void {
  pendingFrames.set(frame.seq, frame.client_mono_ms);
  while (pendingFrames.size > 512) pendingFrames.delete(pendingFrames.keys().next().value!);
  socket.sendFrame(frame);
}

function onRobotState(state: RobotStateMessage): void {
  if ((environment==='docker'&&state.backend!=='LEBAI_DOCKER')
      || (environment==='real'&&(state.backend!=='LEBAI'||state.real_robot_mode!=='control'
        ||state.finite_position?.continuous_sweep!==true))) {
    socket.close();
    socket = createSocket();
    hud.showSceneError('控制环境与入口不匹配');
    return;
  }
  if(state.finite_position&&state.finite_position.generation!==positionGeneration){
    positionGeneration=state.finite_position.generation;
    positionInput.reset(`${xrState==='active'?'xr':'web'}-finite-${crypto.randomUUID()}`,positionGeneration);
  }
  lastRobotStateReceivedMs=performance.now();
  if(state.finite_position)positionInput.observe(state.finite_position.phase);
  latestRobotState = structuredClone(state);
  positionTelemetry?.update(state);
  armPanel.setARAllowed(armSweepARAvailable());
  finiteXR.update(state,lastRobotStateReceivedMs);
  refreshArClawPreview();
  if (!unified) armPanel.setVRAllowed(!state.finite_position || state.finite_position.vr_enabled===true);
  const constraint = state.constraint ?? null;
  const recoveryPhase = state.recovery_phase ?? null;
  scene.applyRobotState(state);
  armPanel.setFault(state.fault ?? null);
  armPanel.setConstraint(constraint);
  armPanel.setRecoveryPhase(recoveryPhase);
  armPanel.setTargetControl(state.target_control ?? null);
  armPanel.setPreparationState(state.preparation_required ?? false, state.preparation_unlocked ?? false);
  armPanel.setMode(state.mode);
  xrController.setConstraint(constraint);
  hud.setRobotState({
    mode: state.mode,
    backendState: state.robot_state,
    sampleAgeMs: state.sample_age_ms ?? null,
    fault: state.fault ?? null,
    constraint,
    recoveryPhase,
    targetControl: state.target_control ?? null,
    preparationRequired: state.preparation_required ?? false,
    preparationUnlocked: state.preparation_unlocked ?? false,
    armSweep: state.backend==='LEBAI_DOCKER'&&state.finite_position?.arm_sweep===true,
    gripXYZ: state.backend==='LEBAI_DOCKER'&&state.finite_position?.grip_xyz===true,
    poseFollow: state.backend==='LEBAI_DOCKER'&&state.finite_position?.policy==='finite_position_docker'
      &&state.finite_position.pose_follow_enabled===true,
  });
  diagnosticsUpdates.onRobotState(state, recordAcknowledgement);
  refreshSettingsPanel();
  refreshHoldPanel();
}

function onDiagnostics(diagnostics: DiagnosticsMessage): void {
  latestDiagnostics = structuredClone(diagnostics);
  diagnosticsUpdates.onDiagnostics(diagnostics);
}

function refreshSettingsPanel(): void {
  updateConsoleEntry();
  settingsPanel?.update({
    runtime: latestRobotState?.backend ?? latestDiagnostics?.runtime ?? null,
    connected: connectionState,
    mode: latestRobotState?.mode ?? null,
    backendState: latestRobotState?.robot_state ?? null,
    grip: latestGrip,
    automationActive: false,
    authoritativeScale: latestRobotState?.translation_scale ?? null,
  });
  if (!sweepSettingsPanel) return;
  const state = latestRobotState;
  const available = sweepSettingsAvailable();
  sweepSettingsPanel.setWritable(Boolean(available && state?.robot_state === 'IDLE' && !latestGrip
    && !state.fault && xrState!=='active' && xrState!=='starting'
    && ['inactive','ready','hold'].includes(state.finite_position?.phase ?? '')));
  if (available && !sweepSettingsRequested) {
    sweepSettingsRequested = true;
    if (unified) sweepSettingsPanel.setSettings(null, '正在读取设备参数…');
    const generation = sweepSettingsGeneration;
    void fetchSweepSettings().then(settings=>{
      if(generation===sweepSettingsGeneration&&sweepSettingsAvailable()){
        sweepSettingsPanel.setSettings(settings);
        scene?.setArWorkspaceBounds(settings.ar_tcp_bounds??null);
      }
    }).catch(()=>{
      if (generation === sweepSettingsGeneration && unified) {
        sweepSettingsPanel.setSettings(null, '参数读取失败 · 显示默认值');
      }
    });
  }
}

async function fetchSweepSettings(values?: DockerSweepSettingsUpdate): Promise<DockerSweepSettings> {
  const scope=latestRobotState?.backend==='LEBAI'?'control':'simulation';
  const runtimePrefix = environment ? `/teleop/${environment}` : '';
  const response = await fetch(`${runtimePrefix}/${scope}/sweep-settings`, values ? {
    method: 'PUT', headers: {'Content-Type':'application/json'}, body: JSON.stringify(values),
  } : undefined);
  if (!response.ok) throw new Error('sweep_settings_rejected');
  return await response.json() as DockerSweepSettings;
}

function requestSimulationScale(value: number): void {
  scaleRequestSequence += 1;
  pendingScaleRequestId = `simulation-scale-${scaleRequestSequence}`;
  socket.sendSimulationScale({
    v: PROTOCOL_VERSION,
    type: 'set_simulation_scale',
    request_id: pendingScaleRequestId,
    translation_scale: value,
  });
}

function maybeRestorePreferredScale(): void {
  if (!settingsPanel || preferredScaleAttempted || !latestRobotState) return;
  const preferred = settingsPanel.preferredScale();
  const stopped =
    connectionState &&
    latestRobotState.backend === 'LEBAI_FAKE' &&
    latestRobotState.robot_state === 'IDLE' &&
    ['READY', 'HOLD', 'DISARMED', 'ARMED'].includes(latestRobotState.mode) &&
    !latestGrip;
  if (!stopped || preferred === null || latestRobotState.translation_scale == null) return;
  preferredScaleAttempted = true;
  if (Math.abs(preferred - latestRobotState.translation_scale) > 1e-9) {
    requestSimulationScale(preferred);
  }
}

function disposeForPageExit(): void {
  window.removeEventListener('pagehide', disposeForPageExit);
  window.removeEventListener('beforeunload', disposeForPageExit);
  holdPanel.dispose();
  void xrController.dispose();
  scene.dispose();
  socket.close();
}

function refreshHoldPanel():void{
 holdPanel?.update(latestRobotState,connectionState&&desktopOwnsInput(xrState)&&Boolean(armPanel?.isArmed),lastRobotStateReceivedMs);
}

function recordAcknowledgement(sequence: number | null): void {
  if (sequence === null) return;
  const sentAt = pendingFrames.get(sequence);
  if (sentAt !== undefined) latency.add(Math.max(0, performance.now() - sentAt));
  for (const pendingSequence of pendingFrames.keys()) {
    if (pendingSequence <= sequence) pendingFrames.delete(pendingSequence);
  }
  hud.setLatency(latency.current, latency.p95());
}

function applyDiagnosticsRuntime(
  state: RobotStateMessage,
  diagnostics: DiagnosticsMessage | null,
  latencyView: Readonly<{currentMs: number | null; p95Ms: number | null}>,
): void {
  const backend = diagnostics?.runtime ?? state.backend ?? null;
  const realRobotMode = state.real_robot_mode ?? null;
  hud.setRuntimeIdentity(backend, realRobotMode);
  armPanel?.setRuntimeIdentity(backend);
  scene?.setRuntimeSummary({
    backend,
    realRobotMode,
    actualTcp: state.actual_tcp,
    gripper: state.gripper,
    latencyMs: latencyView.currentMs,
    robotFeedbackAgeMs: state.robot_sample_mono_ns == null ? null
      : (state.server_mono_ns-state.robot_sample_mono_ns)/1e6,
    hardwareVerified: false,
    targetControl: state.target_control ?? null,
    finitePosition: state.finite_position ?? null,
  });
}

function emptyRuntimeSummary(): RobotRuntimeSummary {
  return {
    backend: null,
    realRobotMode: null,
    actualTcp: null,
    gripper: null,
    latencyMs: null,
    hardwareVerified: false,
  };
}
