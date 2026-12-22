import {beforeEach, describe, expect, it, vi} from 'vitest';
import type {VRFrame} from '../src/protocol/messages';
import {
  XRSessionController,
  type XRPresentationSample,
  type XRRenderHost,
  type XRSessionStatus,
} from '../src/xr/session';

class FakeSession extends EventTarget {
  visibilityState: XRVisibilityState = 'visible';
  inputSources: XRInputSource[] = [rightSource()];
  readonly requestReferenceSpace = vi.fn(async (_type: XRReferenceSpaceType) => (
    {} as XRReferenceSpace
  ));
  readonly end = vi.fn(async () => {
    this.dispatchEvent(new Event('end'));
  });
}

class FakeHost implements XRRenderHost {
  loop: XRFrameRequestCallback | null = null;
  readonly startXR = vi.fn(async (_session: XRSession, loop: XRFrameRequestCallback) => {
    this.loop = loop;
  });
  readonly stopXR = vi.fn(async () => {
    this.loop = null;
  });
  readonly updateXRPresentation = vi.fn((_sample: XRPresentationSample, _nowMs: number) => {
    this.events?.push('presentation');
  });
  readonly renderXR = vi.fn();

  constructor(private readonly events?: string[]) {
    this.renderXR.mockImplementation(() => this.events?.push('render'));
  }
}

function rightSource(grip = 0.6, trigger = 0.25): XRInputSource {
  return {
    handedness: 'right',
    profiles: ['generic-trigger-squeeze'],
    gripSpace: {handedness: 'right'},
    gamepad: {buttons: [{value: trigger}, {value: grip}]},
  } as unknown as XRInputSource;
}

function leftSource(thumbstickY = -0.75, thumbstickPressed = true): XRInputSource {
  const buttons = Array.from({length: 4}, () => ({value: 0, pressed: false}));
  buttons[3] = {value: thumbstickPressed ? 1 : 0, pressed: thumbstickPressed};
  return {
    handedness: 'left',
    profiles: ['meta-quest-touch-plus'],
    gripSpace: {handedness: 'left'},
    gamepad: {buttons, axes: [0, 0, 0, thumbstickY]},
  } as unknown as XRInputSource;
}

function questSource(options: {
  profile?: string;
  grip?: boolean;
  trigger?: number;
  a?: boolean;
  b?: boolean;
} = {}): XRInputSource {
  const buttons = Array.from({length: 7}, () => ({value: 0, pressed: false}));
  buttons[0] = {value: options.trigger ?? 0.25, pressed: false};
  buttons[1] = {value: options.grip ? 1 : 0, pressed: options.grip ?? false};
  buttons[4] = {value: options.a ? 1 : 0, pressed: options.a ?? false};
  buttons[5] = {value: options.b ? 1 : 0, pressed: options.b ?? false};
  return {
    handedness: 'right',
    profiles: [options.profile ?? 'meta-quest-touch-plus'],
    gripSpace: {handedness: 'right'},
    gamepad: {buttons},
  } as unknown as XRInputSource;
}

function poseFrame(hasPose = true, leftHasPose = true, headY = 1.68): XRFrame {
  return {
    getPose: (space: XRSpace) => {
      const handedness = (space as unknown as {handedness?: XRHandedness}).handedness;
      if ((handedness === 'left' && !leftHasPose) || (handedness !== 'left' && !hasPose)) {
        return null;
      }
      const position = handedness === 'left'
        ? {x: -0.1, y: 0.2, z: 0.3}
        : {x: 0.4, y: 0.5, z: 0.6};
      return {
      transform: {
        position,
        orientation: {x: 0, y: 0, z: 0, w: 1},
      },
      };
    },
    getViewerPose: () => ({transform: {position: {x: 0, y: headY, z: 0}}}),
  } as unknown as XRFrame;
}

function setup(options: {
  supported?: boolean;
  requestError?: unknown;
  referenceError?: unknown;
  missingXR?: boolean;
  events?: string[];
} = {}) {
  const session = new FakeSession();
  if (options.referenceError) session.requestReferenceSpace.mockRejectedValue(options.referenceError);
  const requestSession = options.requestError
    ? vi.fn().mockRejectedValue(options.requestError)
    : vi.fn().mockResolvedValue(session as unknown as XRSession);
  const xr = {
    isSessionSupported: vi.fn().mockResolvedValue(options.supported ?? true),
    requestSession,
  } as unknown as XRSystem;
  const host = new FakeHost(options.events);
  const frames: VRFrame[] = [];
  const controllers: Array<{tracking: boolean; grip: boolean; trigger: number}> = [];
  const controls: string[] = [];
  const statuses: XRSessionStatus[] = [];
  const locks: string[] = [];
  const armRequests: string[] = [];
  const stopRequests: string[] = [];
  const controllerSupport: Array<boolean | null> = [];
  const clawHolds:Array<[number,number,boolean?]>=[];
  let sessionIndex = 0;
  const controller = new XRSessionController({
    xr: options.missingXR ? undefined : xr,
    host,
    onFrame: (frame) => {
      frames.push(frame);
      options.events?.push('frame');
    },
    onController: (state) => {
      controllers.push(state);
      options.events?.push(`controller:${state.grip ? 'pressed' : 'released'}`);
    },
    onArmRequest: () => {
      armRequests.push('arm');
      options.events?.push('arm');
    },
    onClawHold:(direction,time,tracked)=>clawHolds.push([direction,time,tracked]),
    onStopOrResetRequest: () => {
      stopRequests.push('stop');
      options.events?.push('stop');
    },
    onControllerSupport: (supported) => {
      controllerSupport.push(supported);
      options.events?.push(`support:${supported}`);
    },
    onDisarm: () => controls.push('disarm'),
    onLockReset: () => locks.push('reset'),
    onStatus: (status) => statuses.push(status),
    createSessionId: () => `quest-session-${++sessionIndex}`,
  });
  return {
    controller,
    session,
    xr,
    host,
    frames,
    controllers,
    controls,
    statuses,
    locks,
    armRequests,
    stopRequests,
    controllerSupport,
    clawHolds,
  };
}

function emitQuest(
  session: FakeSession,
  host: FakeHost,
  nowMs: number,
  options: Parameters<typeof questSource>[0] = {},
  hasPose = true,
): void {
  session.inputSources = [questSource(options)];
  host.loop?.(nowMs, poseFrame(hasPose));
}

beforeEach(() => vi.restoreAllMocks());

describe('XRSessionController lifecycle', () => {
  it('uses left X/Y holds, requires release first, and cancels conflicting or lost tracking',async()=>{
    const {controller,session,host,clawHolds}=setup();await controller.enterVR();
    const emit=(t:number,x:boolean,y:boolean,tracked=true)=>{
      const left=questSource({a:x,b:y}) as unknown as {handedness:string;gripSpace:object};left.handedness='left';left.gripSpace={handedness:'left'};
      session.inputSources=[questSource({grip:true}),left as unknown as XRInputSource];
      host.loop?.(t,poseFrame(true,tracked));
    };
    emit(100,true,false);expect(clawHolds.at(-1)?.[0]).toBe(0);
    emit(120,false,false);emit(140,true,false);expect(clawHolds.at(-1)?.[0]).toBe(-1);
    emit(160,true,false);expect(clawHolds.at(-1)?.[0]).toBe(-1);
    emit(180,true,true);expect(clawHolds.at(-1)?.[0]).toBe(0);
    emit(200,false,false);emit(220,false,true);expect(clawHolds.at(-1)?.[0]).toBe(1);
    emit(240,false,true,false);expect(clawHolds.at(-1)?.[0]).toBe(0);
    emit(260,false,true);expect(clawHolds.at(-1)?.[0]).toBe(0);
    await controller.exitVR();
  });
  it('publishes controller and support before the frame, then emits one A edge', async () => {
    const events: string[] = [];
    const {controller, session, host, armRequests} = setup({events});
    await controller.enterVR();

    emitQuest(session, host, 100, {grip: false, a: false});
    events.length = 0;
    emitQuest(session, host, 120, {grip: false, a: true});
    emitQuest(session, host, 140, {grip: false, a: true});

    expect(events.filter((event) => event !== 'presentation' && event !== 'render').slice(0, 4)).toEqual([
      'controller:released',
      'support:true',
      'frame',
      'arm',
    ]);
    expect(armRequests).toHaveLength(1);
  });

  it('allows another A edge only after release and requires Grip released', async () => {
    const {controller, session, host, armRequests} = setup();
    await controller.enterVR();

    emitQuest(session, host, 100, {a: false});
    emitQuest(session, host, 120, {grip: true, a: true});
    emitQuest(session, host, 140, {a: false});
    emitQuest(session, host, 160, {grip: false, a: true});
    emitQuest(session, host, 180, {a: false});
    emitQuest(session, host, 200, {grip: false, a: true});

    expect(armRequests).toHaveLength(2);
  });

  it('requires A release after tracking loss before another arm edge', async () => {
    const {controller, session, host, armRequests} = setup();
    await controller.enterVR();
    emitQuest(session, host, 100, {a: false});
    emitQuest(session, host, 120, {a: true});
    emitQuest(session, host, 140, {a: true}, false);
    emitQuest(session, host, 160, {a: true});
    expect(armRequests).toHaveLength(1);
    emitQuest(session, host, 180, {a: false});
    emitQuest(session, host, 200, {a: true});
    expect(armRequests).toHaveLength(2);
  });

  it('requires release after visibility recovery when A was held', async () => {
    const {controller, session, host, armRequests, controllerSupport} = setup();
    await controller.enterVR();
    emitQuest(session, host, 100, {a: false});

    session.visibilityState = 'hidden';
    session.dispatchEvent(new Event('visibilitychange'));
    expect(controllerSupport.at(-1)).toBeNull();
    session.visibilityState = 'visible';
    session.dispatchEvent(new Event('visibilitychange'));

    emitQuest(session, host, 120, {a: true});
    expect(armRequests).toHaveLength(0);
    emitQuest(session, host, 140, {a: false});
    emitQuest(session, host, 160, {a: true});
    expect(armRequests).toHaveLength(1);
  });

  it('resets latches for unsupported profiles without auto-arming on recovery', async () => {
    const {controller, session, host, armRequests, controllerSupport} = setup();
    await controller.enterVR();
    emitQuest(session, host, 100, {a: false});
    emitQuest(session, host, 120, {profile: 'generic-trigger-squeeze', a: true});
    expect(controllerSupport.at(-1)).toBe(false);
    emitQuest(session, host, 140, {a: true});
    expect(armRequests).toHaveLength(0);
    emitQuest(session, host, 160, {a: false});
    emitQuest(session, host, 180, {a: true});
    expect(armRequests).toHaveLength(1);
  });

  it('B released edge routes one context-sensitive stop-or-reset request and wins over A', async () => {
    const {controller, session, host, armRequests, stopRequests} = setup();
    await controller.enterVR();
    emitQuest(session, host, 100, {a: false, b: false});
    emitQuest(session, host, 120, {a: true, b: true});
    emitQuest(session, host, 140, {a: true, b: true});

    expect(stopRequests).toHaveLength(1);
    expect(armRequests).toHaveLength(0);

    emitQuest(session, host, 160, {a: false, b: false});
    emitQuest(session, host, 180, {grip: true, b: true});
    emitQuest(session, host, 200, {grip: true, b: true});
    expect(stopRequests).toHaveLength(2);
  });

  it('requires release in a restarted session before a held A can arm', async () => {
    const first = setup();
    await first.controller.enterVR();
    emitQuest(first.session, first.host, 100, {a: false});
    emitQuest(first.session, first.host, 120, {a: true});
    await first.controller.exitVR();

    const secondSession = new FakeSession();
    vi.mocked(first.xr.requestSession).mockResolvedValue(secondSession as unknown as XRSession);
    await first.controller.enterVR();
    emitQuest(secondSession, first.host, 200, {a: true});
    expect(first.armRequests).toHaveLength(1);
    emitQuest(secondSession, first.host, 220, {a: false});
    emitQuest(secondSession, first.host, 240, {a: true});
    expect(first.armRequests).toHaveLength(2);
  });

  it('requests only immersive-vr with required local-floor', async () => {
    const {controller, session, xr, host} = setup();

    await controller.enterVR();

    expect(xr.requestSession).toHaveBeenCalledWith('immersive-vr', {
      requiredFeatures: ['local-floor'],
    });
    expect(session.requestReferenceSpace).toHaveBeenCalledWith('local-floor');
    expect(host.startXR).toHaveBeenCalledOnce();
    expect(controller.isActive).toBe(true);
  });

  it('requests transparent immersive AR directly from the click and starts the AR renderer', async () => {
    const {controller, session, xr, host, statuses} = setup();
    Object.defineProperty(session, 'environmentBlendMode', {value: 'alpha-blend'});
    const entering = controller.enterAR();
    expect(xr.requestSession).toHaveBeenCalledWith('immersive-ar', {requiredFeatures: ['local-floor']});
    await entering;
    expect(host.startXR).toHaveBeenCalledWith(session, expect.any(Function), 'immersive-ar');
    expect(statuses.at(-1)).toEqual({state: 'active', mode: 'immersive-ar'});
    await controller.exitVR();
    expect(host.stopXR).toHaveBeenCalledOnce();
  });

  it('sends the AR sample, clutch release and B before rendering, never repeats a stale pose', async () => {
    const events: string[] = [];
    const {controller, session, host, frames, stopRequests} = setup({events});
    Object.defineProperty(session, 'environmentBlendMode', {value:'alpha-blend'});
    await controller.enterAR();
    const emit=(time:number,grip:boolean,b=false)=>{
      session.inputSources=[questSource({grip,b})];
      const frame={...poseFrame(),getViewerPose:()=>({transform:{
        position:{x:0,y:1.6,z:0},orientation:{x:0,y:0,z:0,w:1},
      }})} as unknown as XRFrame;
      events.length=0;
      host.loop?.(time,frame);
      expect(events.indexOf('frame')).toBeGreaterThanOrEqual(0);
      expect(events.indexOf('render')).toBeGreaterThan(events.indexOf('frame'));
    };
    emit(100,false);
    emit(120,true);
    emit(123,false);
    emit(156,false,true);
    expect(events.indexOf('stop')).toBeLessThan(events.indexOf('render'));
    expect(stopRequests).toHaveLength(1);
    expect(frames.map(f=>f.right.grip)).toEqual([false,true,false,false]);
  });

  it('prioritizes a short AR B tap between published frames even during Grip and A', async()=>{
    const events:string[]=[];
    const {controller,session,host,frames,stopRequests,armRequests}=setup({events});
    Object.defineProperty(session,'environmentBlendMode',{value:'alpha-blend'});
    await controller.enterAR();
    const emit=(time:number,b:boolean,a=false)=>{
      session.inputSources=[questSource({grip:b,b,a,trigger:b?1:0})];
      host.loop?.(time,{...poseFrame(),getViewerPose:()=>({transform:{
        position:{x:0,y:1.6,z:0},orientation:{x:0,y:0,z:0,w:1},
      }})} as unknown as XRFrame);
    };
    emit(100,false);
    events.length=0;
    emit(108,true,true);
    expect(events.indexOf('controller:pressed')).toBeGreaterThanOrEqual(0);
    expect(events.indexOf('stop')).toBeGreaterThan(events.indexOf('controller:pressed'));
    expect(events.indexOf('stop')).toBeLessThan(events.indexOf('frame'));
    expect(frames.at(-1)?.right).toMatchObject({grip:false,trigger:0});
    emit(112,true,true);emit(116,false,true);emit(120,false,true);
    expect(stopRequests).toHaveLength(1);
    expect(armRequests).toHaveLength(0);
    emit(140,false);emit(141,true);emit(165,true);
    expect(stopRequests).toHaveLength(2);
    expect(frames.every(f=>!f.right.grip&&!f.right.trigger)).toBe(true);
  });

  it('closes an opaque AR session before starting controller input', async () => {
    const {controller, session, host, statuses} = setup();
    Object.defineProperty(session, 'environmentBlendMode', {value: 'opaque'});
    await controller.enterAR();
    expect(session.end).toHaveBeenCalledOnce();
    expect(host.startXR).not.toHaveBeenCalled();
    expect(statuses.at(-1)).toMatchObject({state: 'error', message: expect.stringContaining('透视')});
  });

  it('distinguishes a tracked AR claw release from missing input and conflicting buttons', async () => {
    const {controller, session, host, clawHolds} = setup();
    Object.defineProperty(session, 'environmentBlendMode', {value: 'alpha-blend'});
    await controller.enterAR();
    const emit=(time:number,x:boolean,y:boolean,leftTracked=true,rightTracked=true)=>{
      const left=questSource({a:x,b:y}) as unknown as {handedness:string;gripSpace:object};
      left.handedness='left';left.gripSpace={handedness:'left'};
      session.inputSources=[questSource({}),left as unknown as XRInputSource];
      const frame={...poseFrame(rightTracked,leftTracked),getViewerPose:()=>({transform:{
        position:{x:0,y:1.6,z:0},orientation:{x:0,y:0,z:0,w:1},
      }})} as unknown as XRFrame;
      host.loop?.(time,frame);
      return clawHolds.at(-1);
    };
    expect(emit(100,false,false)).toEqual([0,100,true]);
    expect(emit(120,false,true)).toEqual([1,120,true]);
    expect(emit(140,false,false)).toEqual([0,140,true]);
    expect(emit(160,true,false)).toEqual([-1,160,true]);
    expect(emit(180,false,false,false)).toEqual([0,180,false]);
    expect(emit(200,true,false)).toEqual([0,200,false]);
    expect(emit(220,false,false)).toEqual([0,220,true]);
    expect(emit(240,true,true)).toEqual([0,240,false]);
    expect(emit(260,false,false,true,false)).toEqual([0,260,false]);
    await controller.exitVR();
    expect(clawHolds.at(-1)?.[2]).toBe(false);
  });

  it('revokes AR input when viewer pose disappears while the controller remains tracked', async () => {
    const {controller, session, host, frames, controls} = setup();
    Object.defineProperty(session, 'environmentBlendMode', {value: 'alpha-blend'});
    await controller.enterAR();
    const tracked = {...poseFrame(), getViewerPose: () => ({transform: {
      position: {x:0,y:1.6,z:0}, orientation:{x:0,y:0,z:0,w:1},
    }})} as unknown as XRFrame;
    host.loop?.(100, tracked);
    expect(frames.at(-1)?.tracking_valid).toBe(true);
    const disarms = controls.length;
    host.loop?.(120, poseFrame()); // The controller still has a grip pose.
    expect(controls).toHaveLength(disarms+1);
    expect(frames.at(-1)?.tracking_valid).toBe(false);
    expect(frames.at(-1)?.right.trigger).toBe(0);
    host.loop?.(140, poseFrame());
    expect(controls).toHaveLength(disarms+1);
  });

  it('caps transport at 60 Hz and keeps sequence and session identity monotonic', async () => {
    const {controller, host, frames} = setup();
    await controller.enterVR();

    host.loop?.(100, poseFrame());
    host.loop?.(110, poseFrame());
    host.loop?.(117, poseFrame());
    host.loop?.(134, poseFrame());

    expect(frames.map(({seq}) => seq)).toEqual([0, 1, 2]);
    expect(new Set(frames.map(({session_id}) => session_id))).toEqual(new Set(['quest-session-1']));
    expect(frames.map(({client_mono_ms}) => client_mono_ms)).toEqual([100, 117, 134]);
  });

  it('forwards both hands and viewer height before every visible XR render', async () => {
    const events: string[] = [];
    const {controller, session, host, frames} = setup({events});
    session.inputSources = [leftSource(), rightSource()];
    await controller.enterVR();
    events.length = 0;

    host.loop?.(100, poseFrame());
    host.loop?.(110, poseFrame());

    expect(host.updateXRPresentation).toHaveBeenCalledTimes(2);
    expect(host.renderXR).toHaveBeenCalledTimes(2);
    expect(events.filter((event) => event === 'presentation' || event === 'render')).toEqual([
      'presentation',
      'render',
      'presentation',
      'render',
    ]);
    expect(host.updateXRPresentation).toHaveBeenLastCalledWith({
      left: {
        openButton:false,closeButton:false,faceButtonsSupported:false,
        p: [-0.1, 0.2, 0.3],
        q: [0, 0, 0, 1],
        trackingValid: true,
        thumbstickX: 0,
        thumbstickY: -0.75,
        thumbstickPressed: true,
        grip: false,
      },
      right: expect.objectContaining({
        p: [0.4, 0.5, 0.6],
        q: [0, 0, 0, 1],
        trackingValid: true,
        grip: true,
        trigger: 0.25,
      }),
      headY: 1.68,
      headQ: null,
    }, 110);
    expect(frames).toHaveLength(1);
    expect(frames.at(-1)).toMatchObject({
      right: {p: [0.4, 0.5, 0.6], grip: true, trigger: 0.25},
    });
    expect(frames.at(-1)).not.toHaveProperty('left');
  });

  it('keeps the valid hand in presentation samples when only one hand loses tracking', async () => {
    const {controller, session, host, controls, locks} = setup();
    session.inputSources = [leftSource(), rightSource()];
    await controller.enterVR();
    host.loop?.(100, poseFrame());
    const safety = {controls: controls.length, locks: locks.length};

    host.loop?.(117, poseFrame(true, false));
    expect(host.updateXRPresentation).toHaveBeenLastCalledWith(expect.objectContaining({
      left: expect.objectContaining({p: [0, 0, 0], trackingValid: false}),
      right: expect.objectContaining({p: [0.4, 0.5, 0.6], trackingValid: true}),
    }), 117);
    expect(controls).toHaveLength(safety.controls);
    expect(locks).toHaveLength(safety.locks);

    host.loop?.(134, poseFrame(false, true));
    expect(host.updateXRPresentation).toHaveBeenLastCalledWith(expect.objectContaining({
      left: expect.objectContaining({p: [-0.1, 0.2, 0.3], trackingValid: true}),
      right: expect.objectContaining({p: [0, 0, 0], trackingValid: false}),
    }), 134);
    expect(controls).toHaveLength(safety.controls + 1);
    expect(locks).toHaveLength(safety.locks + 1);
  });

  it('visibility loss immediately disarms and emits one final tracking-invalid frame', async () => {
    const {controller, session, host, frames, controllers, controls, locks} = setup();
    await controller.enterVR();
    host.loop?.(100, poseFrame());
    const beforeLoss = frames.length;

    session.visibilityState = 'hidden';
    session.dispatchEvent(new Event('visibilitychange'));

    expect(controls.at(-1)).toBe('disarm');
    expect(locks).toHaveLength(2);
    expect(frames).toHaveLength(beforeLoss + 1);
    expect(frames.at(-1)).toMatchObject({
      tracking_valid: false,
      visibility: 'hidden',
      right: {grip: false, trigger: 0},
    });
    expect(controllers.at(-1)).toEqual({tracking: false, grip: false, trigger: 0});
    expect(host.updateXRPresentation).toHaveBeenLastCalledWith({
      left: expect.objectContaining({p: [0, 0, 0], trackingValid: false}),
      right: expect.objectContaining({p: [0, 0, 0], trackingValid: false}),
      headY: null,
      headQ: null,
    }, expect.any(Number));

    host.loop?.(140, poseFrame());
    expect(frames).toHaveLength(beforeLoss + 1);
  });

  it('tracking loss closes the local command gate on the first invalid sample', async () => {
    const {controller, host, frames, controls, locks} = setup();
    await controller.enterVR();
    host.loop?.(100, poseFrame());
    const beforeLoss = {controls: controls.length, locks: locks.length};

    host.loop?.(117, poseFrame(false));

    expect(controls).toHaveLength(beforeLoss.controls + 1);
    expect(locks).toHaveLength(beforeLoss.locks + 1);
    expect(frames.at(-1)?.tracking_valid).toBe(false);

    host.loop?.(134, poseFrame(false));
    expect(controls).toHaveLength(beforeLoss.controls + 1);
    expect(locks).toHaveLength(beforeLoss.locks + 1);
  });

  it.each(['missing pose', 'removed controller'])('publishes %s safety loss inside the frame rate limit', async (loss) => {
    const {controller, session, host, frames, controllers, controls, locks, controllerSupport} = setup();
    await controller.enterVR();
    emitQuest(session, host, 100, {grip: true});
    const safety = {controls: controls.length, locks: locks.length};
    if (loss === 'removed controller') session.inputSources = [];

    host.loop?.(105, poseFrame(loss !== 'missing pose'));

    expect(controls).toHaveLength(safety.controls + 1);
    expect(locks).toHaveLength(safety.locks + 1);
    expect(frames.map(({client_mono_ms}) => client_mono_ms)).toEqual([100, 105]);
    expect(frames.at(-1)).toMatchObject({
      seq: 1, tracking_valid: false, right: {grip: false, trigger: 0},
    });
    expect(controllers.at(-1)).toEqual({tracking: false, grip: false, trigger: 0});
    expect(controllerSupport.at(-1)).toBeNull();

    host.loop?.(110, poseFrame(loss !== 'missing pose'));
    expect(controls).toHaveLength(safety.controls + 1);
    expect(frames).toHaveLength(2);
    emitQuest(session, host, 117, {grip: true});
    expect(frames.map(({seq}) => seq)).toEqual([0, 1, 2]);
  });

  it.each(['a', 'b'] as const)('requires a fresh %s release after tracking loss between published frames', async (button) => {
    const {controller, session, host, armRequests, stopRequests} = setup();
    await controller.enterVR();
    emitQuest(session, host, 100);
    emitQuest(session, host, 105, {}, false);
    emitQuest(session, host, 117, {[button]: true});

    expect(armRequests).toHaveLength(0);
    expect(stopRequests).toHaveLength(0);
    emitQuest(session, host, 134);
    emitQuest(session, host, 151, {[button]: true});
    expect(armRequests).toHaveLength(button === 'a' ? 1 : 0);
    expect(stopRequests).toHaveLength(button === 'b' ? 1 : 0);
  });

  it('publishes a Grip release immediately even when pressed again before the next transport sample', async () => {
    const {controller, session, host, frames, controllers, controls, locks} = setup();
    await controller.enterVR();
    emitQuest(session, host, 100, {grip: true, trigger: 0.3});
    const safety = {controls: controls.length, locks: locks.length};

    emitQuest(session, host, 105, {grip: false, trigger: 0.8});
    expect(frames.map(({client_mono_ms}) => client_mono_ms)).toEqual([100, 105]);
    expect(frames.at(-1)).toMatchObject({tracking_valid: true, right: {grip: false, trigger: 0.8}});
    expect(controllers.at(-1)).toEqual({tracking: true, grip: false, trigger: 0.8});
    emitQuest(session, host, 110, {grip: true, trigger: 0.8});
    expect(frames).toHaveLength(2);
    emitQuest(session, host, 117, {grip: true, trigger: 0.8});
    expect(frames.map(({right}) => right.grip)).toEqual([true, false, true]);
    expect(frames.map(({seq}) => seq)).toEqual([0, 1, 2]);
    // Clutch release keeps HOLD/re-grip semantics, rather than requesting Disarm.
    expect(controls).toHaveLength(safety.controls);
    expect(locks).toHaveLength(safety.locks);
  });

  it('does not bypass transport limits repeatedly while Grip remains released', async () => {
    const {controller, session, host, frames} = setup();
    await controller.enterVR();
    emitQuest(session, host, 100, {grip: true});
    for (const time of [101, 102, 103, 104, 105, 110]) {
      emitQuest(session, host, time, {grip: false});
    }
    expect(frames.map(({client_mono_ms}) => client_mono_ms)).toEqual([100, 101]);
    emitQuest(session, host, 117, {grip: false});
    expect(frames.map(({client_mono_ms}) => client_mono_ms)).toEqual([100, 101, 117]);
  });

  it('session end disarms, locks, clears input, and restores the desktop loop', async () => {
    const {controller, session, host, controllers, controls, locks, statuses} = setup();
    await controller.enterVR();
    host.loop?.(100, poseFrame());

    session.dispatchEvent(new Event('end'));
    await Promise.resolve();

    expect(controls.at(-1)).toBe('disarm');
    expect(locks).toHaveLength(2);
    expect(controllers.at(-1)).toEqual({tracking: false, grip: false, trigger: 0});
    expect(host.updateXRPresentation).toHaveBeenLastCalledWith({
      left: expect.objectContaining({p: [0, 0, 0], trackingValid: false}),
      right: expect.objectContaining({p: [0, 0, 0], trackingValid: false}),
      headY: null,
      headQ: null,
    }, expect.any(Number));
    expect(host.stopXR).toHaveBeenCalledOnce();
    expect(statuses.at(-1)).toEqual({state: 'idle'});
    expect(controller.isActive).toBe(false);
  });

  it('exitVR is safe without a session and awaits the active session end', async () => {
    const {controller, session} = setup();

    await expect(controller.exitVR()).resolves.toBeUndefined();
    await controller.enterVR();
    await controller.exitVR();

    expect(session.end).toHaveBeenCalledOnce();
    expect(controller.isActive).toBe(false);
  });

  it('revokes frames and buttons before awaiting explicit session exit', async () => {
    const ending = deferred<void>();
    const {controller, session, host, frames, controllers, controls, locks, armRequests, stopRequests} = setup();
    await controller.enterVR();
    emitQuest(session, host, 100);
    const staleLoop = host.loop;
    const safety = {controls: controls.length, locks: locks.length};
    let controlsAtEnd = 0;
    session.end.mockImplementationOnce(async () => {
      controlsAtEnd = controls.length;
      await ending.promise;
    });

    const exiting = controller.exitVR();
    expect(controller.isActive).toBe(false);
    expect(controls).toHaveLength(safety.controls + 1);
    expect(controlsAtEnd).toBe(safety.controls + 1);
    expect(locks).toHaveLength(safety.locks + 1);
    expect(controllers.at(-1)).toEqual({tracking: false, grip: false, trigger: 0});
    expect(host.updateXRPresentation).toHaveBeenLastCalledWith(expect.objectContaining({
      right: expect.objectContaining({trackingValid: false, grip: false, trigger: 0}),
    }), expect.any(Number));
    session.inputSources = [questSource({a: true, b: true, grip: true})];
    staleLoop?.(120, poseFrame());
    expect(frames).toHaveLength(1);
    expect(armRequests).toHaveLength(0);
    expect(stopRequests).toHaveLength(0);

    ending.resolve();
    await exiting;
    expect(host.stopXR).toHaveBeenCalledOnce();
  });

  it('shares explicit exit and blocks entry until delayed browser end completes', async () => {
    const ending = deferred<void>();
    const {controller, session, xr, host, controls} = setup();
    session.end.mockImplementationOnce(async () => ending.promise);
    await controller.enterVR();
    const controlsBeforeExit = controls.length;

    const firstExit = controller.exitVR();
    const secondExit = controller.exitVR();
    expect(secondExit).toBe(firstExit);
    await vi.waitFor(() => expect(host.stopXR).toHaveBeenCalledOnce());
    await controller.enterVR();
    expect(xr.requestSession).toHaveBeenCalledOnce();
    expect(session.end).toHaveBeenCalledOnce();
    expect(controls).toHaveLength(controlsBeforeExit + 1);

    ending.resolve();
    await Promise.all([firstExit, secondExit]);
    const nextSession = new FakeSession();
    vi.mocked(xr.requestSession).mockResolvedValue(nextSession as unknown as XRSession);
    await controller.enterVR();
    expect(xr.requestSession).toHaveBeenCalledTimes(2);
    expect(controller.isActive).toBe(true);
  });

  it('disposal waits for an already requested browser exit without ending twice', async () => {
    const ending = deferred<void>();
    const {controller, session, host, statuses} = setup();
    session.end.mockImplementationOnce(async () => ending.promise);
    await controller.enterVR();
    const exiting = controller.exitVR();
    const disposal = controller.dispose();
    let disposed = false;
    void disposal.then(() => { disposed = true; });
    await Promise.resolve();
    await Promise.resolve();
    expect(disposed).toBe(false);
    expect(session.end).toHaveBeenCalledOnce();

    ending.resolve();
    await Promise.all([exiting, disposal]);
    expect(disposed).toBe(true);
    expect(host.stopXR).toHaveBeenCalledOnce();
    expect(statuses.at(-1)).toEqual({state: 'active'});
  });

  it.each(['success', 'failure'])('exits once without publishing active during pending renderer startup %s', async (result) => {
    const startup = deferred<void>();
    const {controller, session, host, frames, statuses, controls} = setup();
    host.startXR.mockImplementationOnce(async (_session, loop) => {
      host.loop = loop;
      await startup.promise;
    });
    const entering = controller.enterVR();
    await vi.waitFor(() => expect(host.startXR).toHaveBeenCalledOnce());
    const staleLoop = host.loop;
    const controlsBeforeExit = controls.length;

    const exiting = controller.exitVR();
    expect(controller.isActive).toBe(false);
    expect(controls).toHaveLength(controlsBeforeExit + 1);
    staleLoop?.(100, poseFrame());
    expect(frames).toHaveLength(0);
    expect(host.stopXR).not.toHaveBeenCalled();

    if (result === 'failure') startup.reject(new Error('renderer startup'));
    else startup.resolve();
    await Promise.all([entering, exiting]);
    expect(session.end).toHaveBeenCalledOnce();
    expect(host.stopXR).toHaveBeenCalledOnce();
    expect(statuses.some(({state}) => state === 'active')).toBe(false);
    expect(statuses.at(-1)).toEqual({state: 'idle'});
  });

  it('contains browser end rejection while completing explicit local exit', async () => {
    const {controller, session, host, controls, statuses} = setup();
    await controller.enterVR();
    session.end.mockRejectedValueOnce(new DOMException('raw browser end'));

    await expect(controller.exitVR()).resolves.toBeUndefined();
    expect(controller.isActive).toBe(false);
    expect(controls).toHaveLength(2);
    expect(host.stopXR).toHaveBeenCalledOnce();
    expect(statuses.at(-1)).toEqual({state: 'idle'});
    expect(JSON.stringify(statuses)).not.toContain('raw browser end');
  });

  it.each([
    ['support', 'success'], ['support', 'failure'],
    ['session', 'success'], ['session', 'failure'],
    ['reference', 'success'], ['reference', 'failure'],
  ])('cancels explicit entry while awaiting %s with a late %s', async (stage, result) => {
    const waiting = deferred<void>();
    const {controller, session, xr, host, controls, statuses} = setup();
    const pendingCall = stage === 'support' ? vi.mocked(xr.isSessionSupported)
      : stage === 'session' ? vi.mocked(xr.requestSession)
        : session.requestReferenceSpace;
    if (stage === 'support') {
      vi.mocked(xr.isSessionSupported).mockImplementationOnce(async () => {
        await waiting.promise;
        return true;
      });
    } else if (stage === 'session') {
      vi.mocked(xr.requestSession).mockImplementationOnce(async () => {
        await waiting.promise;
        return session as unknown as XRSession;
      });
    } else {
      session.requestReferenceSpace.mockImplementationOnce(async () => {
        await waiting.promise;
        return {} as XRReferenceSpace;
      });
    }
    const entering = controller.enterVR();
    await vi.waitFor(() => expect(pendingCall).toHaveBeenCalledOnce());

    await controller.exitVR();
    await controller.exitVR();
    expect(controls).toHaveLength(2);
    expect(statuses.at(-1)).toEqual({state: 'idle'});
    await controller.enterVR();
    expect(pendingCall).toHaveBeenCalledOnce();

    if (result === 'failure') waiting.reject(new Error('late entry error'));
    else waiting.resolve();
    await entering;
    expect(controller.isActive).toBe(false);
    expect(host.startXR).not.toHaveBeenCalled();
    expect(host.stopXR).not.toHaveBeenCalled();
    expect(statuses.some(({state}) => state === 'active' || state === 'error')).toBe(false);
    const acquired = stage === 'reference' || (stage === 'session' && result === 'success');
    expect(session.end).toHaveBeenCalledTimes(acquired ? 1 : 0);

    const nextSession = new FakeSession();
    vi.mocked(xr.requestSession).mockResolvedValue(nextSession as unknown as XRSession);
    await controller.enterVR();
    expect(controller.isActive).toBe(true);
    expect(host.startXR).toHaveBeenCalledOnce();
  });

  it('keeps entry blocked while ending a session acquired after explicit cancellation', async () => {
    const acquisition = deferred<XRSession>();
    const ending = deferred<void>();
    const {controller, session, xr, host, statuses} = setup();
    vi.mocked(xr.requestSession).mockReturnValueOnce(acquisition.promise);
    session.end.mockImplementationOnce(async () => ending.promise);
    const entering = controller.enterVR();
    await vi.waitFor(() => expect(xr.requestSession).toHaveBeenCalledOnce());

    await controller.exitVR();
    acquisition.resolve(session as unknown as XRSession);
    await vi.waitFor(() => expect(session.end).toHaveBeenCalledOnce());
    await controller.enterVR();
    expect(xr.requestSession).toHaveBeenCalledOnce();
    expect(session.requestReferenceSpace).not.toHaveBeenCalled();
    expect(host.startXR).not.toHaveBeenCalled();
    expect(statuses.at(-1)).toEqual({state: 'idle'});

    ending.resolve();
    await entering;
    const nextSession = new FakeSession();
    vi.mocked(xr.requestSession).mockResolvedValue(nextSession as unknown as XRSession);
    await controller.enterVR();
    expect(controller.isActive).toBe(true);
  });

  it.each(['support','session','render'] as const)('times out a hung %s stage and rejects late activation',async stage=>{
    vi.useFakeTimers();
    try{
      const {controller,xr,host,statuses,session}=setup();
      let settle!:(value:any)=>void;
      const pending=new Promise<any>(resolve=>{settle=resolve;});
      if(stage==='support')vi.mocked(xr.isSessionSupported).mockReturnValueOnce(pending);
      else if(stage==='session')vi.mocked(xr.requestSession).mockReturnValueOnce(pending);
      else host.startXR.mockReturnValueOnce(pending);
      const entering=controller.enterVR();
      await vi.advanceTimersByTimeAsync(15001);
      expect(statuses.at(-1)?.state).toBe('error');
      expect(JSON.stringify(statuses.at(-1))).toContain('启动超时');
      expect(controller.isActive).toBe(false);
      settle(stage==='support'?true:stage==='session'?session:undefined);
      await entering;await vi.advanceTimersByTimeAsync(0);
      expect(controller.isActive).toBe(false);
      expect(statuses.some(s=>s.state==='active')).toBe(false);
      if(stage!=='support')expect(session.end).toHaveBeenCalled();
    }finally{vi.useRealTimers();}
  });

  it.each([
    ['unsupported browser', {missingXR: true}, '此浏览器不支持 WebXR'],
    ['unsupported headset', {supported: false}, '当前设备不支持沉浸式 VR'],
  ])('reports readable Chinese for %s and never claims VR started', async (_name, options, message) => {
    const {controller, statuses, host, controls, locks} = setup(options);

    await controller.enterVR();

    expect(statuses.at(-1)).toEqual({state: 'error', message});
    expect(statuses.some(({state}) => state === 'active')).toBe(false);
    expect(host.startXR).not.toHaveBeenCalled();
    expect(controls).toEqual(['disarm']);
    expect(locks).toEqual(['reset']);
  });

  it.each([
    ['request rejection', {requestError: new DOMException('permission raw')}, '无法进入 VR，请确认浏览器权限后重试。'],
    ['permission rejection', {requestError: new DOMException('permission raw','SecurityError')}, 'VR 权限被拒绝：请在头显浏览器使用 HTTPS 地址，允许沉浸式 VR 后再次点击进入。'],
    ['device unavailable', {requestError: new DOMException('device raw','NotSupportedError')}, '当前设备或浏览器不支持沉浸式 VR，请在头显浏览器打开此页面。'],
    ['session busy', {requestError: new DOMException('session raw','InvalidStateError')}, '已有 VR 会话正在运行或启动，请先退出其它 VR 页面再试。'],
    ['reference-space failure', {referenceError: new DOMException('space raw')}, 'VR 空间初始化失败，请退出后重试。'],
  ])('contains raw browser errors after %s', async (_name, options, expected) => {
    const {controller, statuses} = setup(options);

    await controller.enterVR();

    expect(statuses.at(-1)).toEqual({state: 'error', message: expected});
    expect(JSON.stringify(statuses)).not.toContain('raw');
    expect(controller.isActive).toBe(false);
  });

  it('restart uses a new session id and never emits arm_request automatically', async () => {
    const first = setup();
    await first.controller.enterVR();
    first.host.loop?.(100, poseFrame());
    await first.controller.exitVR();

    const secondSession = new FakeSession();
    vi.mocked(first.xr.requestSession).mockResolvedValue(secondSession as unknown as XRSession);
    await first.controller.enterVR();
    first.host.loop?.(200, poseFrame());

    expect(first.frames.at(0)?.session_id).not.toBe(first.frames.at(-1)?.session_id);
    expect(first.frames.at(-1)?.seq).toBe(0);
    expect(first.controls).not.toContain('arm_request');
  });

  it('dispose removes listeners and blocks later frames and actions', async () => {
    const {controller, session, host, frames, controls, statuses} = setup();
    await controller.enterVR();
    const staleLoop = host.loop;

    await controller.dispose();
    expect(host.updateXRPresentation).toHaveBeenLastCalledWith({
      left: expect.objectContaining({p: [0, 0, 0], trackingValid: false}),
      right: expect.objectContaining({p: [0, 0, 0], trackingValid: false}),
      headY: null,
      headQ: null,
    }, expect.any(Number));
    const counts = {frames: frames.length, controls: controls.length, statuses: statuses.length};
    session.visibilityState = 'hidden';
    session.dispatchEvent(new Event('visibilitychange'));
    session.dispatchEvent(new Event('end'));
    staleLoop?.(100, poseFrame());
    await Promise.resolve();

    expect(frames).toHaveLength(counts.frames);
    expect(controls).toHaveLength(counts.controls);
    expect(statuses).toHaveLength(counts.statuses);
  });

  it('blocks a new session until the prior session cleanup owns and completes teardown', async () => {
    const firstStop = deferred<void>();
    const first = setup();
    first.host.stopXR.mockImplementationOnce(async () => firstStop.promise);
    await first.controller.enterVR();

    first.session.dispatchEvent(new Event('end'));
    await Promise.resolve();

    const secondSession = new FakeSession();
    vi.mocked(first.xr.requestSession).mockResolvedValue(secondSession as unknown as XRSession);
    await first.controller.enterVR();
    expect(first.xr.requestSession).toHaveBeenCalledOnce();

    firstStop.resolve();
    await firstStop.promise;
    await Promise.resolve();
    await first.controller.enterVR();
    expect(first.xr.requestSession).toHaveBeenCalledTimes(2);
    expect(first.host.loop).not.toBeNull();

    const safetyBeforeSecondEnd = {controls: first.controls.length, locks: first.locks.length};
    secondSession.dispatchEvent(new Event('end'));
    await Promise.resolve();
    await Promise.resolve();

    expect(first.controls).toHaveLength(safetyBeforeSecondEnd.controls + 1);
    expect(first.locks).toHaveLength(safetyBeforeSecondEnd.locks + 1);
    expect(first.host.stopXR).toHaveBeenCalledTimes(2);
    expect(first.host.loop).toBeNull();
  });

  it('never publishes active when the session ends while renderer startup is pending', async () => {
    const startup = deferred<void>();
    const {controller, session, host, statuses} = setup();
    host.startXR.mockImplementationOnce(async (_session, loop) => {
      host.loop = loop;
      await startup.promise;
    });

    const entering = controller.enterVR();
    await vi.waitFor(() => expect(host.startXR).toHaveBeenCalledOnce());
    session.dispatchEvent(new Event('end'));
    startup.resolve();
    await entering;
    await Promise.resolve();

    expect(statuses.some(({state}) => state === 'active')).toBe(false);
    expect(controller.isActive).toBe(false);
    expect(host.stopXR).toHaveBeenCalledOnce();
  });

  it('closes the local gate synchronously when dispose starts and waits safely for delayed end', async () => {
    const ending = deferred<void>();
    const events: string[] = [];
    const {controller, session, host, frames, controls, statuses} = setup();
    session.end.mockImplementationOnce(async () => {
      events.push('session-end-start');
      await ending.promise;
      events.push('session-end-finish');
    });
    await controller.enterVR();
    const staleLoop = host.loop;
    const beforeDispose = {frames: frames.length, statuses: statuses.length};
    const controlsBeforeDispose = controls.length;

    events.push('dispose-start');
    const disposal = controller.dispose();
    if (controls.length > controlsBeforeDispose) events.push('disarm');
    events.push('socket-close');

    expect(events.indexOf('disarm')).toBeLessThan(events.indexOf('socket-close'));
    expect(controls).toHaveLength(controlsBeforeDispose + 1);
    staleLoop?.(100, poseFrame());
    session.visibilityState = 'hidden';
    session.dispatchEvent(new Event('visibilitychange'));
    session.dispatchEvent(new Event('end'));
    expect(frames).toHaveLength(beforeDispose.frames);
    expect(statuses).toHaveLength(beforeDispose.statuses);
    expect(controls).toHaveLength(controlsBeforeDispose + 1);

    ending.resolve();
    await disposal;
  });

  it('contains teardown rejection and reports a readable Chinese end failure', async () => {
    const {controller, session, host, statuses} = setup();
    host.stopXR.mockRejectedValueOnce(new DOMException('raw renderer teardown'));
    await controller.enterVR();

    session.dispatchEvent(new Event('end'));
    await vi.waitFor(() => expect(statuses.at(-1)?.state).toBe('error'));

    expect(statuses.at(-1)).toEqual({
      state: 'error',
      message: 'VR 退出失败，桌面模式已恢复，请刷新页面后重试。',
    });
    expect(JSON.stringify(statuses)).not.toContain('raw renderer teardown');
  });

  it('ends the acquired session and reports readable Chinese when renderer startup rejects', async () => {
    const {controller, session, host, statuses} = setup();
    host.startXR.mockRejectedValueOnce(new DOMException('raw renderer startup'));

    await controller.enterVR();

    expect(session.end).toHaveBeenCalledOnce();
    expect(statuses.at(-1)).toEqual({
      state: 'error',
      message: 'VR 渲染初始化失败，请退出后重试。',
    });
    expect(JSON.stringify(statuses)).not.toContain('raw renderer startup');
    expect(controller.isActive).toBe(false);
  });
});

function deferred<T>() {
  let resolve!: (value: T | PromiseLike<T>) => void;
  let reject!: (reason?: unknown) => void;
  const promise = new Promise<T>((resolvePromise, rejectPromise) => {
    resolve = resolvePromise;
    reject = rejectPromise;
  });
  return {promise, resolve, reject};
}
