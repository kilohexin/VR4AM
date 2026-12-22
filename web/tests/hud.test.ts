// @vitest-environment jsdom
import {beforeEach, describe, expect, it} from 'vitest';
// @ts-expect-error Vitest executes this CSS-contract test in Node without project Node typings.
import {readFileSync} from 'node:fs';
// @ts-expect-error Vitest executes this CSS-contract test in Node without project Node typings.
import {resolve} from 'node:path';
import {Hud} from '../src/ui/hud';

declare const process: {cwd(): string};

const styles = readFileSync(resolve(process.cwd(), 'src/styles.css'), 'utf8');

beforeEach(() => {
  document.body.innerHTML = '<div id="app"></div>';
});

describe('Chinese simulator HUD', () => {
  it('shows desktop input instructions by default', () => {
    new Hud(document.querySelector('#app')!);
    const hint=document.querySelector('[data-field="input-help"]')!;
    expect(hint.textContent).toContain('鼠标左键');
    expect(hint.textContent).toContain('旋转视角');
    expect(hint.textContent).toContain('滚轮缩放');
    expect(hint.textContent).not.toContain('拖动摇杆');
    expect(hint.textContent).not.toContain('左摇杆');
  });

  it('switches only the hint between desktop, XR transition and active XR', () => {
    const hud=new Hud(document.querySelector('#app')!);
    const banner=hud.rehearsalBanner.textContent;
    const hint=()=>document.querySelector('[data-field="input-help"]')!.textContent;
    hud.setXRInputState('starting');
    expect(hint()).toContain('切换中');
    expect(hint()).not.toContain('拖动');
    hud.setXRInputState('active');
    expect(hint()).toContain('右 Grip 控制末端');
    expect(hint()).toContain('左 X 长按打开、Y 长按闭合');
    hud.setXRInputState('error');
    expect(hint()).toContain('鼠标左键');
    hud.setXRInputState('idle');
    expect(hint()).toContain('鼠标左键');
    expect(hud.rehearsalBanner.textContent).toBe(banner);
  });
  it('labels the age as VR input freshness', () => {
    const root = document.querySelector<HTMLElement>('#app')!;
    new Hud(root);
    expect(root.textContent).toContain('VR 输入帧龄');
    expect(root.textContent).not.toContain('样本年龄');
  });
  it('constrains narrow intrinsic widths and keeps rehearsal actions within one viewport column', () => {
    const helpRules=styles.slice(styles.indexOf('.help-strip {'),styles.indexOf('.help-strip .line-icon'));
    expect(helpRules).toMatch(/white-space:\s*normal/);
    const narrowRules = styles.slice(styles.indexOf('@media (max-width: 900px)'));

    expect(narrowRules).toMatch(/\.operator-console\s*\{[^}]*grid-template-columns:\s*minmax\(0, 1fr\)/s);
    expect(narrowRules).toMatch(/\.help-strip\s*\{[^}]*white-space:\s*normal/s);
    expect(narrowRules).toMatch(/\.mode-heading strong\s*\{[^}]*white-space:\s*normal/s);
    expect(narrowRules).toMatch(/\.offline-rehearsal-actions\s*\{[^}]*grid-template-columns:\s*minmax\(0, 1fr\)/s);
    expect(narrowRules).toMatch(/\.offline-rehearsal-actions button\s*\{[^}]*width:\s*100%/s);
  });

  it('renders only the approved simulator console regions and Chinese safety copy', () => {
    const hud = new Hud(document.querySelector('#app')!);

    expect(hud.sceneContainer).toBeInstanceOf(HTMLElement);
    expect(hud.rehearsalBanner).toBeInstanceOf(HTMLElement);
    expect(hud.rehearsalBanner.textContent).toBe('运行环境未确认，禁止控制');
    expect(hud.rehearsalBanner.parentElement).toBe(document.querySelector('.operator-console'));
    expect(hud.rehearsalBanner.closest('.status-rail')).toBeNull();
    expect(hud.rehearsalBanner.nextElementSibling).toBe(document.querySelector('.console-main'));
    expect(getComputedStyle(hud.rehearsalBanner).position).toBe('fixed');
    expect(getComputedStyle(hud.rehearsalBanner).top).toBe('0px');
    expect(getComputedStyle(hud.rehearsalBanner).left).toBe('0px');
    expect(getComputedStyle(hud.rehearsalBanner).right).toBe('0px');
    expect(styles).toMatch(/\.operator-console\s*\{[^}]*--status-strip-height:\s*44px;[^}]*padding-top:\s*var\(--status-strip-height\)/s);
    expect(document.querySelector('.offline-rehearsal-rail')).toBeNull();
    expect(hud.settingsContainer).toBeInstanceOf(HTMLElement);
    expect(hud.settingsContainer.nextElementSibling).toBe(hud.diagnosticsContainer);
    expect(document.body.textContent).not.toContain('LM3 遥操作仿真');
    expect(document.body.textContent).not.toContain('仅仿真 · SIMULATOR');
    expect(document.body.textContent).toContain('鼠标左键');
    expect(document.querySelector('.brand-lockup h1')?.textContent).toBe('LM3 遥操作');
    expect(document.querySelector('.simulator-label')?.textContent).toBe('运行环境未确认');
    expect(document.body.textContent).not.toContain('LEBAI');
  });

  it('updates mode, safety inputs, latency, and readable fault state', () => {
    const hud = new Hud(document.querySelector('#app')!);

    hud.setConnectionStatus({state: 'connected'});
    hud.setController({tracking: true, grip: false, trigger: 0.4});
    hud.setRobotState({
      mode: 'ACTIVE', backendState: 'MOVING', sampleAgeMs: 15, fault: null,
      constraint: null, recoveryPhase: null,
    });
    hud.setLatency(24, 48);

    expect(document.body.textContent).toContain('ACTIVE · 遥操作中');
    expect(document.body.textContent).toContain('已连接');
    expect(document.body.textContent).toContain('有效');
    expect(document.body.textContent).toContain('松开');
    expect(document.body.textContent).toContain('40%');
    expect(document.body.textContent).toContain('24 ms');
    expect(document.body.textContent).toContain('48 ms');

    hud.setRobotState({
      mode: 'FAULT',
      backendState: 'FAULT',
      sampleAgeMs: 120,
      fault: 'ik_unreachable',
      constraint: null,
      recoveryPhase: null,
    });
    expect(document.body.textContent).toContain('目标不可达');
  });

  it('identifies the enabled VR pose mode and clears it on disconnect',()=>{
    const hud=new Hud(document.querySelector('#app')!);
    hud.setRobotState({mode:'READY',backendState:'IDLE',sampleAgeMs:0,fault:null,
      constraint:null,recoveryPhase:null,poseFollow:true});
    expect(document.querySelector('[data-field="target-control"]')?.textContent).toContain('单按Grip跟随/再按结束');
    expect(document.querySelector('[data-field="target-control"]')?.textContent).toContain('平移1:1');
    hud.setConnectionStatus({state:'disconnected'});
    expect(document.querySelector('[data-field="target-control"]')?.textContent).toBe('未确认');
  });

  it('keeps a latched fault visible when the backend mode already returned to READY', () => {
    const hud = new Hud(document.querySelector('#app')!);

    hud.setRobotState({
      mode: 'READY',
      backendState: 'IDLE',
      sampleAgeMs: 1,
      fault: 'workspace_violation',
      constraint: null,
      recoveryPhase: null,
    });

    expect(document.querySelector('[data-field="mode"]')?.textContent).toBe('FAULT · 故障');
    expect(document.body.textContent).toContain('目标超出工作空间');
    expect(document.body.textContent).not.toContain('READY · 等待解锁');
  });

  it.each(['stop_unverified', 'stop_incomplete'])('reports %s as unconfirmed stopping even with IDLE telemetry', (fault) => {
    const hud = new Hud(document.querySelector('#app')!);
    hud.setRuntimeIdentity('LEBAI', 'control');
    hud.setRobotState({
      mode: 'DISARMED', backendState: 'IDLE', sampleAgeMs: 1, fault,
      constraint: null, recoveryPhase: null,
    });
    expect(document.querySelector('[data-field="mode"]')?.textContent).toBe('FAULT · 故障');
    expect(document.querySelector('[data-field="fault"]')?.textContent).toContain('未确认');
    expect(document.querySelector('[data-field="fault"]')?.textContent).not.toContain('仿真');
    expect(document.querySelector('[data-row="fault"]')?.getAttribute('data-active')).toBe('true');
  });

  it('describes DISARMED as a control lock even when telemetry still says MOVING', () => {
    const hud = new Hud(document.querySelector('#app')!);
    hud.setRobotState({
      mode: 'DISARMED', backendState: 'MOVING', sampleAgeMs: 1, fault: null,
      constraint: null, recoveryPhase: null,
    });
    expect(document.querySelector('[data-field="mode"]')?.textContent).toBe('DISARMED · 控制已锁定');
    expect(document.querySelector('[data-field="backend-state"]')?.textContent).toBe('MOVING');
    expect(document.body.textContent).not.toContain('已停止');
  });

  it.each(['stop_unverified', 'stop_incomplete'])('retains the last %s warning through disconnect and reconnect until a new state', (fault) => {
    const hud = new Hud(document.querySelector('#app')!);
    hud.setRobotState({mode: 'FAULT', backendState: 'FAULT', sampleAgeMs: 1, fault, constraint: null, recoveryPhase: null});
    for (const status of ['disconnected', 'reconnecting', 'unreachable', 'occupied', 'connected'] as const) {
      hud.setConnectionStatus(status === 'occupied' ? {state: status, message: '占用'} : {state: status});
      expect(document.querySelector('[data-field="fault"]')?.textContent).toContain('未确认');
      expect(document.querySelector('[data-row="fault"]')?.getAttribute('data-active')).toBe('true');
    }
    expect(document.querySelector('[data-field="fault"]')?.textContent).toContain('上次');
    expect(document.querySelector('[data-field="backend-state"]')?.textContent).toBe('DISCONNECTED');
    hud.setRobotState({mode: 'READY', backendState: 'IDLE', sampleAgeMs: 1, fault: null, constraint: null, recoveryPhase: null});
    expect(document.querySelector('[data-field="fault"]')?.textContent).toBe('无');
    expect(document.querySelector('[data-row="fault"]')?.getAttribute('data-active')).toBe('false');
  });

  it('shows self-collision as an amber soft constraint instruction', () => {
    const hud = new Hud(document.querySelector('#app')!);

    hud.setRobotState({
      mode: 'ACTIVE',
      backendState: 'IDLE',
      sampleAgeMs: 1,
      fault: null,
      constraint: 'self_collision',
      recoveryPhase: null,
    });

    expect(document.body.textContent).toContain(
      '机械臂接近自碰撞边界，请将手柄退回',
    );
    expect(
      document.querySelector('[data-row="constraint"]')
        ?.getAttribute('data-active'),
    ).toBe('true');
  });

  it.each([
    ['workspace_boundary', '已到达操作边界，保持 Grip 向反方向退回'],
    ['ik_boundary', '当前姿态暂不可达，保持 Grip 退回上一个位置'],
    ['joint_boundary', '已到达关节操作边界，保持 Grip 反向退回'],
    ['motion_continuity_boundary', '运动变化过快，保持 Grip 放慢或反向退回'],
    ['tracking_lag', '机械臂尚未跟上目标'],
  ] as const)('shows %s as a connected recoverable constraint', (constraint, copy) => {
    const hud = new Hud(document.querySelector('#app')!);
    hud.setConnectionStatus({state: 'connected'});
    hud.setRobotState({
      mode: 'ACTIVE',
      backendState: 'HOLD',
      sampleAgeMs: 1,
      fault: null,
      constraint,
      recoveryPhase: null,
    });

    expect(document.body.textContent).toContain(copy);
    expect(document.body.textContent).toContain('已连接');
    expect(document.body.textContent).not.toContain('正在重连');
    expect(document.body.textContent).not.toContain('FAULT');
  });

  it('updates the runtime identity copy for simulator, twin, and real modes', () => {
    const hud = new Hud(document.querySelector('#app')!);

    hud.setRuntimeIdentity('SIMULATOR', null);
    expect(document.querySelector('.simulator-label')?.textContent).toBe('仅仿真 · SIMULATOR');
    expect(document.querySelector('.brand-lockup h1')?.textContent).toBe('LM3 遥操作仿真');
    expect(hud.rehearsalBanner.textContent).toBe('仿真模式，不是真机');
    hud.setRuntimeIdentity('LEBAI_FAKE', null);
    expect(document.querySelector('.simulator-label')?.textContent).toBe('仿真 · LEBAI_FAKE');
    expect(document.querySelector('.simulator-label')?.getAttribute('data-backend')).toBe('LEBAI_FAKE');
    expect(hud.rehearsalBanner.textContent).toBe('仿真模式，不是真机');
    hud.setRuntimeIdentity('LEBAI', null);
    expect(document.querySelector('.simulator-label')?.textContent).toBe('真机模式未确认 · LEBAI');
    expect(hud.rehearsalBanner.textContent).toBe('真机运行模式未确认，禁止控制');
    hud.setRuntimeIdentity('LEBAI', 'readonly');
    expect(document.querySelector('.simulator-label')?.textContent).toBe('真机只读 · LEBAI');
    expect(document.querySelector('.brand-lockup h1')?.textContent).toBe('LM3 遥操作');
    expect(hud.rehearsalBanner.textContent).toBe('真机只读模式，运动指令已禁用');
    hud.setRuntimeIdentity('LEBAI', 'control');
    expect(document.querySelector('.simulator-label')?.textContent).toBe('真机控制 · LEBAI');
    expect(hud.rehearsalBanner.textContent).toBe('真机控制模式，请确认现场安全');
  });

  it('resets a real control identity to a null-safe copy on disconnect', () => {
    const hud = new Hud(document.querySelector('#app')!);
    hud.setRuntimeIdentity('LEBAI', 'control');
    expect(document.querySelector('.simulator-label')?.textContent).toBe('真机控制 · LEBAI');

    hud.setConnectionStatus({state: 'disconnected'});

    expect(document.querySelector('.simulator-label')?.textContent).toBe('运行环境未确认');
    expect(document.querySelector('.simulator-label')?.getAttribute('data-backend')).toBe('UNKNOWN');
    expect(document.querySelector('.brand-lockup h1')?.textContent).toBe('LM3 遥操作');
    expect(hud.rehearsalBanner.textContent).toBe('运行环境未确认，禁止控制');
  });

  it('clears stale backend, age, fault, and latency values on disconnect', () => {
    const hud = new Hud(document.querySelector('#app')!);
    hud.setConnectionStatus({state: 'connected'});
    hud.setRobotState({
      mode: 'ACTIVE',
      backendState: 'MOVING',
      sampleAgeMs: 31,
      fault: 'workspace_violation',
      constraint: null,
      recoveryPhase: null,
    });
    hud.setLatency(18, 42);

    hud.setConnectionStatus({state: 'disconnected'});

    expect(document.body.textContent).toContain('DISCONNECTED · 未连接');
    expect(document.body.textContent).not.toContain('MOVING');
    expect(document.body.textContent).not.toContain('31 ms');
    expect(document.body.textContent).not.toContain('18 ms');
    expect(document.body.textContent).not.toContain('42 ms');
    expect(document.body.textContent).toContain('故障');
    expect(document.body.textContent).toContain('无');
  });

  it('shows controller occupancy guidance and clears stale telemetry', () => {
    const hud = new Hud(document.querySelector('#app')!);
    hud.setRobotState({
      mode: 'ACTIVE',
      backendState: 'MOVING',
      sampleAgeMs: 31,
      fault: null,
      constraint: null,
      recoveryPhase: null,
    });

    hud.setConnectionStatus({state: 'occupied', message: '占用'});

    expect(document.body.textContent).toContain('请关闭电脑端网页');
    expect(document.body.textContent).not.toContain('MOVING');
    expect(document.body.textContent).not.toContain('31 ms');
  });

  it.each([
    [{state: 'unreachable'} as const, '后端不可达'],
    [{state: 'disconnected'} as const, '连接已中断'],
    [{state: 'reconnecting'} as const, '正在重连'],
  ])('renders the exact structured connection label for $status.state', (status, label) => {
    const hud = new Hud(document.querySelector('#app')!);

    hud.setConnectionStatus(status);

    expect(document.body.textContent).toContain(label);
  });

  it.each([
    ['protocol_error', '协议消息无效'],
    ['tracking_lost', '追踪已丢失'],
    ['input_stale', '控制输入已超时'],
    ['control_overrun', '控制周期连续超时'],
    ['position_completion_timeout', '目标到位超时，请检查仿真速度倍率'],
    ['invalid_numeric', '控制数据包含无效数值'],
    ['workspace_violation', '目标超出工作空间'],
    ['joint_limit', '目标超出关节限制'],
    ['joint_safety_window', '目标超出仿真关节安全范围'],
    ['ik_joint_jump', '逆解关节变化过大'],
    ['ik_failure_persistent', '逆解连续失败'],
    ['stop_unverified', '停止状态未确认'],
    ['invalid_joint_count', '机器人关节数据无效'],
    ['ik_unreachable', '目标不可达'],
    ['ik_singular', '目标接近奇异位形'],
    ['backend_disconnected', '仿真后端已断开'],
    ['backend_fault', '仿真后端故障'],
    ['real_robot_disabled', '第一里程碑禁用真机'],
  ])('maps backend fault %s to readable Chinese', (fault, message) => {
    const hud = new Hud(document.querySelector('#app')!);

    hud.setRobotState({
      mode: 'FAULT', backendState: 'FAULT', sampleAgeMs: 1, fault,
      constraint: null, recoveryPhase: null,
    });

    expect(document.body.textContent).toContain(message);
    expect(document.body.textContent).not.toContain(fault);
  });

  it('clears stale scene feedback after a later successful VR start', () => {
    const hud = new Hud(document.querySelector('#app')!);
    hud.showSceneError('当前设备不支持沉浸式 VR');

    hud.clearSceneError();

    expect(document.body.textContent).not.toContain('当前设备不支持沉浸式 VR');
    expect(document.querySelector<HTMLElement>('.scene-notice')?.hidden).toBe(true);
  });
});

it('renders changed input values without rewriting identical controller frames',()=>{
 const root=document.querySelector('#app')!;
 const hud=new Hud(root);
 const frame={tracking:true,grip:true,trigger:.2};
 hud.setController(frame);
 const observer=new MutationObserver(()=>{});
 observer.observe(root,{attributes:true,childList:true,subtree:true});
 for(let i=0;i<90;i++)hud.setController({...frame});
 const count=observer.takeRecords().length;
 hud.setController({...frame,trigger:.8});
 expect(observer.takeRecords().length).toBeGreaterThan(0);
 observer.disconnect();
 expect(count).toBe(0);
});
