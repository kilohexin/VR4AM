import * as THREE from 'three';
import {afterEach, beforeEach, expect, it, vi} from 'vitest';
import {ArCornerPreview} from '../src/scenes/arCornerPreview';
import {SimulationScene} from '../src/scenes/simulationScene';
import type {XRPresentationSample} from '../src/xr/session';
import type {RobotStateSample} from '../src/robot/robotState';
import type {Pose, RobotStateMessage} from '../src/protocol/messages';

const canvas = {
  clearRect: vi.fn(), fillRect: vi.fn(), strokeRect: vi.fn(), fillText: vi.fn(),
};
const head: Pose = {p: [0, 0, 0], q: [0, 0, 0, 1]};

function leftStick(x = 0, y = 0, pressed = false, trackingValid = true): XRPresentationSample['left'] {
  return {p: [0, 0, 0], q: [0, 0, 0, 1], grip: false, trackingValid,
    thumbstickX: x, thumbstickY: y, thumbstickPressed: pressed};
}

function miniaturePreview() {
  const sprite = new THREE.Sprite();
  new THREE.Group().add(sprite);
  const preview = new ArCornerPreview(sprite);
  const renderer = {
    xr: {enabled: false}, getRenderTarget: () => null, setRenderTarget: vi.fn(), render: vi.fn(),
  };
  preview.updateHead(head);
  preview.render(renderer as unknown as THREE.WebGLRenderer);
  const [scene, camera] = renderer.render.mock.calls[0] as [THREE.Scene, THREE.OrthographicCamera];
  return {preview, scene, camera};
}

beforeEach(() => {
  canvas.fillText.mockClear();
  vi.stubGlobal('document', {createElement: () => ({getContext: () => canvas})});
});

afterEach(() => vi.unstubAllGlobals());

it.each(['LEBAI_DOCKER', 'LEBAI'] as const)(
 'renders the viewer-relative %s preview in AR and restores the normal scene on exit', async (backend) => {
  const scene = new THREE.Scene();
  const robotVisualRoot = new THREE.Group();
  const grid = new THREE.GridHelper();
  scene.add(robotVisualRoot, grid);
  const sprite = new THREE.Sprite();
  sprite.position.set(-1, 1, -1);
  robotVisualRoot.add(sprite);
  const model = {group: new THREE.Group(), setJointAngles: vi.fn(), setGripper: vi.fn()};
  robotVisualRoot.add(model.group);
  const background = new THREE.Color(0x07131e);
  scene.background = background;
  const feedback = vi.fn<() => RobotStateSample | null>().mockReturnValue(null);
  const panel = {sprite, update: vi.fn(), setVisible: vi.fn()};
  const xrTarget = new THREE.WebGLRenderTarget();
  const renderer = {
    xr: {setSession: vi.fn(), enabled: true}, setAnimationLoop: vi.fn(), setClearAlpha: vi.fn(),
    getRenderTarget: () => xrTarget, setRenderTarget: vi.fn(),
    shadowMap: {enabled: true}, render: vi.fn(),
  };
  const host = Object.assign(Object.create(SimulationScene.prototype), {
    scene, sceneBackground: background, robotVisualRoot, grid, robotModel: model,
    vrSafetyPanel: panel, renderer, started: true, animationHandle: null,
    controllerHints: {setVisible: vi.fn()}, targetMarker: new THREE.Group(),
    desktopInput: {setXROwned: vi.fn()}, workspacePlacement: {beginSession: vi.fn(), endSession: vi.fn()},
    options: {stateBuffer: {sample: feedback}}, clockAnchor: {estimate: () => 1}, runtimeSummary: {},
    arPreview: null,
  }) as SimulationScene;
  const sweep = [[.2, -.3], [.5, -.2], [.4, .16]];
  host.setArWorkspaceBounds({min_m: [.13, -.51, .29], max_m: [.71, .22, .88], sweep_xy_m: sweep});
  sweep[0][0] = .35;

  await host.startXR({} as XRSession, vi.fn(), 'immersive-ar');
  expect(scene.background).toBeNull();
  expect(renderer.setClearAlpha).toHaveBeenLastCalledWith(0);
  expect(robotVisualRoot.visible).toBe(false);
  expect(grid.visible).toBe(false);
  const preview = sprite.parent!;
  expect(preview.visible).toBe(false);
  expect(model.group.parent?.visible).toBe(false);

  const arHead: Pose = {p: [2, 1.6, 3], q: [0, 0, 0, 1]};
  host.updateXRPresentation({arHead, left: leftStick()} as XRPresentationSample, 100);
  expect(preview.visible).toBe(true);
  expect(preview.position.x).toBeGreaterThan(2);
  expect(preview.position.y).toBeGreaterThan(1.6);
  expect(preview.position.z).toBeLessThan(3);
  const state = {
    backend, actual_q: [Math.PI / 2,-Math.PI / 4,0,Math.PI / 6,0,-Math.PI / 2],
    actual_tcp: {p: [.237,-.32,.61], q: [0,0,0,1]}, gripper:.37, real_robot_mode:'control',
    finite_position: {policy:backend==='LEBAI'?'finite_position_web':'finite_position_docker',
      arm_sweep:true,vr_enabled:true},
  } as unknown as RobotStateMessage;
  feedback.mockReturnValue({state, stale: false});
  host.setArClawPreview({actual: .37, target: .75, pending: true});
  host.renderXR(101);
  expect(model.setJointAngles).toHaveBeenLastCalledWith(state.actual_q, backend);
  expect(model.setGripper).toHaveBeenLastCalledWith(.37);
  expect(model.group.parent?.visible).toBe(true);
  const texts = canvas.fillText.mock.calls.map(([text]) => text);
  expect(texts).toEqual(expect.arrayContaining([
    'J1', '90.0', 'J2', '−45.0', 'J3', 'J4', '30.0', 'J5', 'J6', '−90.0',
    'X', '0.237', 'Y', '−0.320', 'Z', '0.610', '当前 37%', '目标 75%', '待确认',
  ]));
  const miniatureCamera = renderer.render.mock.calls[0][1] as THREE.OrthographicCamera;
  expect(miniatureCamera.isOrthographicCamera).toBe(true);
  // The viewer sees the robot from its +Y side (GLB -Z), with its base X pointing left.
  expect(miniatureCamera.position.x).toBe(0);
  expect(miniatureCamera.position.z).toBeLessThan(0);
  const miniatureScene = renderer.render.mock.calls[0][0] as THREE.Scene;
  const sweepVolume = miniatureScene.getObjectByName('ar-sweep-volume');
  expect(sweepVolume?.visible).toBe(true);
  expect(new THREE.Box3().setFromObject(sweepVolume!).min.x).toBeCloseTo(.2);
  host.updateXRPresentation({arHead, left: leftStick(1)} as XRPresentationSample, 116);
  expect(miniatureCamera.position.x).toBeGreaterThan(0);
  expect(renderer.setRenderTarget).toHaveBeenLastCalledWith(xrTarget);
  expect(renderer.xr.enabled).toBe(true);
  feedback.mockReturnValue({state, stale: true});
  host.renderXR(102);
  expect(panel.update).toHaveBeenLastCalledWith(undefined, undefined, {arFeedback:'stale'});
  canvas.fillText.mockClear();
  feedback.mockReturnValue({state: {...state, backend:'LEBAI_FAKE'}, stale:false});
  host.renderXR(103);
  expect(model.group.parent?.visible).toBe(false);
  expect(canvas.fillText.mock.calls.map(([text]) => text)).toEqual(expect.arrayContaining(['当前 —', '目标 —']));
  expect(canvas.fillText.mock.calls.map(([text]) => text)).not.toContain('90.0');

  const headRotation = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0,1,0), Math.PI / 2);
  host.updateXRPresentation({arHead:{p:[4,1.9,-2], q:headRotation.toArray()}} as XRPresentationSample, 104);
  expect(preview.quaternion.angleTo(headRotation)).toBeCloseTo(0);
  expect(preview.position.x).toBeLessThan(4);
  expect(preview.position.y).toBeGreaterThan(1.9);
  expect(preview.position.z).toBeLessThan(-2);

  host.updateXRPresentation({arHead:null} as XRPresentationSample, 105);
  expect(preview.visible).toBe(false);
  renderer.setRenderTarget.mockClear();
  host.renderXR(105);
  expect(renderer.setRenderTarget).not.toHaveBeenCalled();

  Object.assign(host, {started: false});
  await host.stopXR();
  expect(scene.background).toBe(background);
  expect(renderer.setClearAlpha).toHaveBeenLastCalledWith(1);
  expect(grid.visible).toBe(true);
  expect(sprite.parent).toBe(robotVisualRoot);
  expect(model.group.parent).toBe(robotVisualRoot);
  expect(sprite.position.toArray()).toEqual([-1,1,-1]);
  expect(preview.parent).toBeNull();
});

it('orbits the model and workspace together while the HUD stays fixed', () => {
  const {preview, scene, camera} = miniaturePreview();
  preview.setWorkspaceBounds({min_m: [.13, -.51, .29], max_m: [.71, .22, .88]});
  const workspace = scene.getObjectByName('ar-tcp-workspace')!;
  const start = camera.position.clone();
  const panelPosition = preview.root.position.clone();
  const workspacePosition = workspace.position.clone();

  preview.updateHead(head, leftStick(), 0);
  preview.updateHead(head, leftStick(.05, -.06), 16);
  expect(camera.position.equals(start)).toBe(true);
  preview.updateHead(head, leftStick(.8, -1), 32);
  expect(camera.position.x).toBeGreaterThan(start.x);
  expect(camera.position.y).toBeGreaterThan(start.y);
  expect(workspace.position.equals(workspacePosition)).toBe(true);
  expect(preview.root.position.equals(panelPosition)).toBe(true);

  for (let i = 1; i <= 300; i++) preview.updateHead(head, leftStick(0, -1), 32 + 16 * i);
  expect(camera.position.y - .43).toBeLessThan(2.85);
  expect(camera.position.x ** 2 + camera.position.z ** 2).toBeGreaterThan(1);
  preview.restore();
});

it('moves the HUD after stick release in position mode and locks its headset-relative offset', () => {
  const {preview, camera} = miniaturePreview();
  const original = preview.root.position.clone();
  const cameraStart = camera.position.clone();
  preview.updateHead(head, leftStick(), 0);
  preview.updateHead(head, leftStick(-1, 1, true), 16);
  preview.updateHead(head, leftStick(-1, 1, true), 32);
  preview.updateHead(head, leftStick(-1, 1), 48);
  expect(preview.root.position.equals(original)).toBe(true);
  preview.updateTelemetry(null, {actual: null, target: null, pending: false});
  expect(canvas.fillText.mock.calls.some(([label]) => label.includes('按下锁定'))).toBe(true);

  preview.updateHead(head, leftStick(), 64);
  preview.updateHead(head, leftStick(-1, 1), 80);
  expect(preview.root.position.x).toBeLessThan(original.x);
  expect(preview.root.position.y).toBeLessThan(original.y);
  expect(preview.root.position.z).toBe(original.z);
  expect(camera.position.equals(cameraStart)).toBe(true);
  for (let i = 1; i <= 300; i++) preview.updateHead(head, leftStick(-1, 1), 80 + 16 * i);
  expect(preview.root.position.x).toBeGreaterThanOrEqual(-.5);
  expect(preview.root.position.y).toBeGreaterThanOrEqual(0);
  const locked = preview.root.position.clone();

  preview.updateHead(head, leftStick(-1, 1, true), 4900);
  preview.updateHead(head, leftStick(-1), 4916);
  expect(camera.position.equals(cameraStart)).toBe(true);
  preview.updateHead(head, leftStick(), 4932);
  preview.updateHead(head, leftStick(-1), 4948);
  expect(camera.position.x).toBeLessThan(0);
  expect(preview.root.position.equals(locked)).toBe(true);
  canvas.fillText.mockClear();
  preview.updateTelemetry(null, {actual: null, target: null, pending: false});
  expect(canvas.fillText.mock.calls.some(([label]) => label.includes('按下移动'))).toBe(true);

  const turn = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI / 2);
  preview.updateHead({p: [1, 2, 3], q: turn.toArray()}, leftStick(), 4964);
  const delta = preview.root.position.clone().sub(new THREE.Vector3(1, 2, 3));
  expect(delta.applyQuaternion(turn.invert()).distanceTo(locked)).toBeCloseTo(0);
  preview.restore();
});

it.each(['head', 'controller'] as const)('re-arms the AR stick only after neutral after losing %s tracking', (lost) => {
  const {preview, camera} = miniaturePreview();
  const start = camera.position.clone();
  const position = preview.root.position.clone();
  preview.updateHead(head, leftStick(), 0);
  if (lost === 'head') preview.updateHead(null, leftStick(), 16);
  else preview.updateHead(head, leftStick(0, 0, false, false), 16);

  preview.updateHead(head, leftStick(1, 0, true), 5000);
  preview.updateHead(head, leftStick(1), 5016);
  expect(camera.position.equals(start)).toBe(true);
  expect(preview.root.position.equals(position)).toBe(true);
  preview.updateHead(head, leftStick(), 5032);
  preview.updateHead(head, leftStick(1), 5048);
  expect(camera.position.x).toBeGreaterThan(0);
  expect(preview.root.position.equals(position)).toBe(true);
  preview.restore();
});

it('refreshes the cyan sweep when the footprint changes without changing the amber TCP box', () => {
  const {preview, scene} = miniaturePreview();
  const box = scene.getObjectByName('ar-tcp-workspace') as THREE.LineSegments;
  const bounds = {min_m: [.13, -.51, .29], max_m: [.71, .22, .88]};
  preview.setWorkspaceBounds({...bounds, sweep_xy_m: [[.2, -.3], [.5, -.2], [.4, .16]]});
  const sweep = scene.getObjectByName('ar-sweep-volume') as THREE.Mesh<THREE.BufferGeometry, THREE.MeshBasicMaterial>;
  expect(sweep?.visible).toBe(true);
  expect(sweep.material.transparent).toBe(true);
  expect(sweep.material.depthWrite).toBe(false);
  const boxBounds = new THREE.Box3().setFromObject(box);
  const dispose = vi.spyOn(sweep.geometry, 'dispose');
  preview.setWorkspaceBounds({...bounds, sweep_xy_m: [[.3, -.3], [.5, -.2], [.4, .16]]});
  expect(dispose).toHaveBeenCalledOnce();
  expect(new THREE.Box3().setFromObject(sweep).min.x).toBeCloseTo(.3);
  expect(new THREE.Box3().setFromObject(box).equals(boxBounds)).toBe(true);
  preview.updateTelemetry(null, {actual: null, target: null, pending: false});
  expect(canvas.fillText.mock.calls.map(([label]) => label)).toEqual(expect.arrayContaining(['TCP 限位框', '扫掠工作区']));

  preview.setWorkspaceBounds(bounds);
  expect(sweep.visible).toBe(false);
  expect(box.visible).toBe(true);
  preview.restore();
});

it('draws only valid backend workspace bounds in GLB scene coordinates', () => {
  const parent = new THREE.Group();
  const sprite = new THREE.Sprite();
  parent.add(sprite);
  const preview = new ArCornerPreview(sprite);
  preview.updateHead({p:[0, 0, 0], q:[0, 0, 0, 1]});
  const renderer = {
    xr: {enabled:false}, getRenderTarget: () => null, setRenderTarget: vi.fn(), render: vi.fn(),
  };
  preview.render(renderer as unknown as THREE.WebGLRenderer);
  const miniature = renderer.render.mock.calls[0][0] as THREE.Scene;
  const box = miniature.getObjectByName('ar-tcp-workspace') as THREE.LineSegments;
  expect(box.visible).toBe(false);

  preview.setWorkspaceBounds({min_m: [.13,-.51,.29], max_m: [.71,.22,.88]});
  expect(box.visible).toBe(true);
  const renderedBounds = new THREE.Box3().setFromObject(box);
  const values = [...renderedBounds.min.toArray(), ...renderedBounds.max.toArray()];
  [ .13, .29, -.22, .71, .88, .51 ].forEach((expected, i) => expect(values[i]).toBeCloseTo(expected));

  preview.setWorkspaceBounds({min_m: [.71,-.51,.29], max_m: [.13,.22,.88]});
  expect(box.visible).toBe(false);
  preview.setWorkspaceBounds(null);
  expect(box.visible).toBe(false);

  const dispose = vi.spyOn(box.geometry, 'dispose');
  preview.restore();
  expect(dispose).toHaveBeenCalled();
  expect(sprite.parent).toBe(parent);
});
