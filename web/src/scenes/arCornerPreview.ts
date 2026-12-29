import * as THREE from 'three';
import type {Pose, RobotStateMessage} from '../protocol/messages';
import type {LeftControllerSample} from '../xr/controllerInput';
import {buildArSweepVolume} from './arWorkspaceVolume';

const VIEW_OFFSET = new THREE.Vector3(.37, .27, -1.10);
const MAX_VIEW_X = .48;
const MIN_VIEW_Y = .03;
const MAX_VIEW_Y = .33;
const STICK_DEAD_ZONE = .18;
const MAX_INPUT_DT_SECONDS = .05;
const PANEL_SPEED_MPS = .47;
const ORBIT_SPEED_RAD_PER_SECOND = 1.8;
const ORBIT_TARGET = new THREE.Vector3(0, .43, 0);
const ORBIT_RADIUS = Math.hypot(.62, 2.94);
const DEFAULT_ELEVATION = Math.atan2(.62, 2.94);
const MIN_ELEVATION = -.14;
const MAX_ELEVATION = 1.08;
const WIDTH = 1120;
const HEIGHT = 660;
const PANEL_WIDTH = .58;
const PANEL_HEIGHT = PANEL_WIDTH * HEIGHT / WIDTH;
const MODEL_PANE_SIZE = 516;
const MODEL_PANE_LEFT = 20;
const MODEL_PANE_TOP = 69;
const BACKDROP = '#0b1b2a';
const FACE = "'Microsoft YaHei', 'Noto Sans SC', sans-serif";
const READOUT = "'Cascadia Mono', Consolas, monospace";
const NOMINAL_VIEW = new THREE.Box3(
  new THREE.Vector3(-.87, -.02, -.78), new THREE.Vector3(.87, .91, .78),
);
const BASE_AND_LINKS = new THREE.Box3(
  new THREE.Vector3(-.21, -.035, -.28), new THREE.Vector3(.25, .66, .28),
);

export interface ArClawPreview {
  readonly actual: number | null;
  readonly target: number | null;
  readonly pending: boolean;
  readonly preview?: boolean;
  readonly holdOn?: boolean | null;
  readonly acknowledged?: number | null;
}

export interface ArWorkspaceBounds {
  readonly min_m: readonly number[];
  readonly max_m: readonly number[];
  readonly sweep_xy_m?: readonly (readonly number[])[];
}

type ArPreviewStick = Pick<LeftControllerSample, 'trackingValid' | 'thumbstickX' | 'thumbstickY' | 'thumbstickPressed'>;

export const EMPTY_AR_CLAW: ArClawPreview = {actual: null, target: null, pending: false};

/** Display-only miniature. The viewer transform never enters robot control. */
export class ArCornerPreview {
  readonly root = new THREE.Group();
  readonly modelSlot = new THREE.Group();
  private readonly statusParent: THREE.Object3D;
  private readonly statusPosition: THREE.Vector3;
  private readonly statusScale: THREE.Vector3;
  private readonly modelScene = new THREE.Scene();
  private readonly sideCamera = new THREE.OrthographicCamera(-1, 1, 1, -1, .1, 10);
  private readonly cameraBounds = NOMINAL_VIEW.clone();
  private readonly floor = new THREE.GridHelper(1.8, 18, 0x577890, 0x2f4b60);
  private readonly workspace = new THREE.LineSegments(
    new THREE.BufferGeometry(),
    new THREE.LineDashedMaterial({color: 0xffbf6b, dashSize: .034, gapSize: .022, transparent: true}),
  );
  private readonly sweepVolume = new THREE.Mesh(
    new THREE.BufferGeometry(),
    new THREE.MeshBasicMaterial({
      color: 0x49d5ed, transparent: true, opacity: .22, depthWrite: false, side: THREE.DoubleSide,
    }),
  );
  private readonly modelTarget = new THREE.WebGLRenderTarget(MODEL_PANE_SIZE, MODEL_PANE_SIZE, {samples: 2});
  private readonly context: CanvasRenderingContext2D;
  private readonly texture: THREE.CanvasTexture;
  private readonly panel: THREE.Mesh<THREE.PlaneGeometry, THREE.MeshBasicMaterial>;
  private readonly modelPanel: THREE.Mesh<THREE.PlaneGeometry, THREE.MeshBasicMaterial>;
  private readonly viewOffset = VIEW_OFFSET.clone();
  private azimuth = 0;
  private elevation = DEFAULT_ELEVATION;
  private positioning = false;
  private stickReady = false;
  private lastInputMs: number | null = null;
  private lastTelemetryKey = '';
  private workspaceKey = '';
  private sweepKey = '';

  constructor(private readonly status: THREE.Sprite) {
    if (!status.parent) throw new Error('AR 状态面板缺少原始容器');
    this.statusParent = status.parent;
    this.statusPosition = status.position.clone();
    this.statusScale = status.scale.clone();
    this.root.name = 'ar-corner-preview';
    this.root.visible = false;
    this.modelSlot.visible = false;

    // Robot base +Y is the left side when facing along +X. The GLB has
    // a Y-up basis, so base (x, y, z) maps to scene (x, z, -y).
    this.updateOrbitCamera();
    const key = new THREE.DirectionalLight(0xfff5e9, 2.5);
    key.position.set(-1.5, 2.4, -1.8);
    this.floor.position.y = -.006;
    this.workspace.name = 'ar-tcp-workspace';
    this.workspace.visible = false;
    this.workspace.renderOrder = 1;
    this.sweepVolume.name = 'ar-sweep-volume';
    this.sweepVolume.visible = false;
    this.modelScene.background = new THREE.Color(BACKDROP);
    this.modelScene.add(
      this.modelSlot, this.floor, this.sweepVolume, this.workspace,
      new THREE.HemisphereLight(0xe8f6ff, 0x54708f, 1.9), key,
    );

    const canvas = document.createElement('canvas');
    canvas.width = WIDTH;
    canvas.height = HEIGHT;
    const context = canvas.getContext('2d');
    if (!context) throw new Error('无法创建 AR 机械臂面板');
    this.context = context;
    this.texture = new THREE.CanvasTexture(canvas);
    this.texture.colorSpace = THREE.SRGBColorSpace;
    this.panel = panel(PANEL_WIDTH, PANEL_HEIGHT, this.texture, false);
    this.panel.renderOrder = 1000;
    const modelPaneWidth = MODEL_PANE_SIZE / WIDTH * PANEL_WIDTH;
    this.modelPanel = panel(modelPaneWidth, modelPaneWidth, this.modelTarget.texture, true);
    this.modelPanel.position.set(
      (MODEL_PANE_LEFT + MODEL_PANE_SIZE / 2 - WIDTH / 2) / WIDTH * PANEL_WIDTH,
      (HEIGHT / 2 - MODEL_PANE_TOP - MODEL_PANE_SIZE / 2) / WIDTH * PANEL_WIDTH,
      .001,
    );
    this.modelPanel.renderOrder = 1001;
    this.root.add(this.panel, this.modelPanel, status);
    status.position.set(0, -.252, 0);
    status.scale.set(PANEL_WIDTH, PANEL_WIDTH / 4, 1);
    this.updateTelemetry(null, EMPTY_AR_CLAW);
  }

  updateHead(head: Pose | null, left?: ArPreviewStick, nowMs = NaN): void {
    this.root.visible = head !== null && head.p.every(Number.isFinite) && head.q.every(Number.isFinite)
      && Math.abs(Math.hypot(...head.q) - 1) < 1e-3;
    this.updateControls(this.root.visible ? left : undefined, nowMs);
    if (!head || !this.root.visible) return;
    this.root.quaternion.fromArray(head.q).normalize();
    this.root.position.copy(this.viewOffset).applyQuaternion(this.root.quaternion);
    this.root.position.x += head.p[0];
    this.root.position.y += head.p[1];
    this.root.position.z += head.p[2];
  }

  updateTelemetry(
    state: Pick<RobotStateMessage, 'actual_q' | 'actual_tcp'> | null,
    claw: ArClawPreview,
  ): void {
    this.modelSlot.visible = state !== null;
    const joints = Array.from({length: 6}, (_, i) => formatNumber((state?.actual_q[i] ?? NaN) * 180 / Math.PI, 1));
    const tcp = Array.from({length: 3}, (_, i) => formatNumber(state?.actual_tcp.p[i] ?? NaN, 3));
    const actual = closurePercent(claw.actual);
    const target = closurePercent(claw.target);
    const key = [...joints, ...tcp, actual, target, claw.pending,claw.preview,claw.holdOn,claw.acknowledged,
      this.workspace.visible, this.sweepVolume.visible, this.positioning].join('|');
    if (this.lastTelemetryKey === key) return;
    this.lastTelemetryKey = key;
    this.drawReadout(joints, tcp, actual, target, claw);
    this.texture.needsUpdate = true;
  }

  setWorkspaceBounds(bounds: ArWorkspaceBounds | null): void {
    const box = workspaceInModelCoordinates(bounds);
    const key = box ? [...box.min.toArray(), ...box.max.toArray()].join(',') : '';
    if (key !== this.workspaceKey) {
      this.workspaceKey = key;
      this.workspace.visible = box !== null;
      if (box) {
        const size = box.getSize(new THREE.Vector3());
        const source = new THREE.BoxGeometry(size.x, size.y, size.z);
        this.workspace.geometry.dispose();
        this.workspace.geometry = new THREE.EdgesGeometry(source);
        source.dispose();
        box.getCenter(this.workspace.position);
        this.workspace.computeLineDistances();
        this.cameraBounds.copy(BASE_AND_LINKS).union(box);
      } else {
        this.cameraBounds.copy(NOMINAL_VIEW);
      }
      this.fitSideCamera();
    }

    const sweep = box && bounds?.sweep_xy_m?.length ? JSON.stringify([key, bounds.sweep_xy_m]) : '';
    if (sweep === this.sweepKey) return;
    this.sweepKey = sweep;
    const geometry = sweep && bounds ? buildArSweepVolume(bounds) : null;
    this.sweepVolume.geometry.dispose();
    this.sweepVolume.geometry = geometry ?? new THREE.BufferGeometry();
    this.sweepVolume.visible = geometry !== null;
  }

  render(renderer: THREE.WebGLRenderer): void {
    if (!this.root.visible) return;
    const previousTarget = renderer.getRenderTarget();
    const xrEnabled = renderer.xr.enabled;
    try {
      // Keep the miniature's camera when rendering inside an XR session.
      renderer.xr.enabled = false;
      renderer.setRenderTarget(this.modelTarget);
      renderer.render(this.modelScene, this.sideCamera);
    } finally {
      renderer.xr.enabled = xrEnabled;
      renderer.setRenderTarget(previousTarget);
    }
  }

  restore(): void {
    this.statusParent.add(this.status);
    this.status.position.copy(this.statusPosition);
    this.status.scale.copy(this.statusScale);
    this.root.removeFromParent();
    this.modelSlot.clear();
    this.floor.dispose();
    this.workspace.geometry.dispose();
    this.workspace.material.dispose();
    this.sweepVolume.geometry.dispose();
    this.sweepVolume.material.dispose();
    this.modelTarget.dispose();
    this.texture.dispose();
    this.panel.geometry.dispose();
    this.panel.material.dispose();
    this.modelPanel.geometry.dispose();
    this.modelPanel.material.dispose();
  }

  private updateControls(left: ArPreviewStick | undefined, nowMs: number): void {
    if (!left?.trackingValid || !Number.isFinite(nowMs)
        || !Number.isFinite(left.thumbstickX) || !Number.isFinite(left.thumbstickY)) {
      this.stickReady = false;
      this.lastInputMs = null;
      return;
    }
    const previous = this.lastInputMs ?? nowMs;
    this.lastInputMs = Math.max(nowMs, previous);
    const dt = Math.min((this.lastInputMs - previous) / 1000, MAX_INPUT_DT_SECONDS);
    const magnitude = Math.hypot(left.thumbstickX, left.thumbstickY);
    const neutral = magnitude <= STICK_DEAD_ZONE;

    // A click both switches modes and disarms the stick until it is released and centered.
    if (!this.stickReady) {
      this.stickReady = neutral && !left.thumbstickPressed;
      return;
    }
    if (left.thumbstickPressed) {
      this.positioning = !this.positioning;
      this.stickReady = false;
      return;
    }
    if (neutral || dt === 0) return;

    const strength = (Math.min(1, magnitude) - STICK_DEAD_ZONE) / (1 - STICK_DEAD_ZONE);
    const x = left.thumbstickX / magnitude * strength * dt;
    const y = left.thumbstickY / magnitude * strength * dt;
    if (this.positioning) {
      this.viewOffset.x = THREE.MathUtils.clamp(this.viewOffset.x + x * PANEL_SPEED_MPS, -MAX_VIEW_X, MAX_VIEW_X);
      this.viewOffset.y = THREE.MathUtils.clamp(this.viewOffset.y - y * PANEL_SPEED_MPS, MIN_VIEW_Y, MAX_VIEW_Y);
    } else {
      const elevation = THREE.MathUtils.clamp(
        this.elevation - y * ORBIT_SPEED_RAD_PER_SECOND, MIN_ELEVATION, MAX_ELEVATION,
      );
      if (x === 0 && elevation === this.elevation) return;
      this.azimuth = (this.azimuth + x * ORBIT_SPEED_RAD_PER_SECOND) % (2 * Math.PI);
      this.elevation = elevation;
      this.updateOrbitCamera();
    }
  }

  private updateOrbitCamera(): void {
    const radius = Math.cos(this.elevation) * ORBIT_RADIUS;
    this.sideCamera.position.set(
      Math.sin(this.azimuth) * radius,
      ORBIT_TARGET.y + Math.sin(this.elevation) * ORBIT_RADIUS,
      -Math.cos(this.azimuth) * radius,
    );
    this.sideCamera.lookAt(ORBIT_TARGET);
    this.sideCamera.updateMatrixWorld();
    this.fitSideCamera();
  }

  private fitSideCamera(): void {
    const cameraBox = this.cameraBounds.clone().applyMatrix4(this.sideCamera.matrixWorldInverse);
    const center = cameraBox.getCenter(new THREE.Vector3());
    const size = cameraBox.getSize(new THREE.Vector3());
    const half = Math.max(size.x, size.y) * .54;
    this.sideCamera.left = center.x - half;
    this.sideCamera.right = center.x + half;
    this.sideCamera.bottom = center.y - half;
    this.sideCamera.top = center.y + half;
    this.sideCamera.updateProjectionMatrix();
  }

  private drawReadout(
    joints: readonly string[], tcp: readonly string[],
    actual: number | null, target: number | null, claw: ArClawPreview,
  ): void {
    const c = this.context;
    c.clearRect(0, 0, WIDTH, HEIGHT);
    c.fillStyle = 'rgba(7, 18, 29, 0.97)';
    c.fillRect(0, 0, WIDTH, HEIGHT);
    c.lineWidth = 4;
    c.strokeStyle = '#3c627a';
    c.strokeRect(2, 2, WIDTH - 4, HEIGHT - 4);
    c.fillStyle = '#233e50';
    c.fillRect(551, 23, 2, HEIGHT - 46);
    c.fillRect(576, 238, 520, 2);
    c.fillRect(576, 444, 520, 2);
    c.fillStyle = '#f5faff';
    c.textAlign = 'left';
    c.font = `700 34px ${FACE}`;
    c.fillText('LM3 · 机械臂预览', 24, 48);
    c.fillText('关节角 (°)', 576, 56);
    c.fillText('基座 TCP (m)', 576, 285);
    c.fillText('夹爪闭合度', 576, 495);

    joints.forEach((value, i) => {
      const column = i >= 3 ? 265 : 0;
      this.drawReading(`J${i + 1}`, value, 576 + column, 805 + column, 111 + (i % 3) * 48);
    });
    tcp.forEach((value, i) => {
      const x = 576 + 173 * i;
      this.drawReading('XYZ'[i], value, x, x + 154, 365);
    });
    this.drawClaw(actual, target, claw);

    c.textAlign = 'left';
    c.font = `600 25px ${FACE}`;
    c.fillStyle = '#f5faff';
    c.fillText(this.positioning ? '左摇杆移动面板 · 按下锁定' : '左摇杆旋转视角 · 按下移动面板', 24, 614);
    c.font = `500 24px ${FACE}`;
    c.fillStyle = '#94b5cb';
    c.fillText('网格 0.1 m', 24, 646);
    if (this.workspace.visible) {
      c.fillStyle = '#ffcb85';
      c.fillText('TCP 限位框', 167, 646);
    }
    if (this.sweepVolume.visible) {
      c.fillStyle = '#73e1f5';
      c.fillText('扫掠工作区', 344, 646);
    }
  }

  private drawReading(label: string, value: string, left: number, right: number, y: number): void {
    const c = this.context;
    c.font = `600 34px ${READOUT}`;
    c.textAlign = 'left';
    c.fillStyle = '#9ab9cd';
    c.fillText(label, left, y);
    c.textAlign = 'right';
    c.fillStyle = '#f5faff';
    c.fillText(value, right, y);
    c.textAlign = 'left';
  }

  private drawClaw(actual: number | null, target: number | null, claw: ArClawPreview): void {
    const c = this.context;
    const barX = 577;
    const barWidth = 518;
    c.font = `600 30px ${FACE}`;
    c.textAlign = 'left';
    c.fillStyle = '#73e1f5';
    c.fillText(`当前 ${actual === null ? '—' : `${actual}%`}`, barX, 553);
    c.textAlign = 'right';
    c.fillStyle = '#ffcb85';
    const label=claw.preview?'预览':!claw.pending&&claw.acknowledged!=null?'下发':'目标';
    c.fillText(`${label} ${target === null ? '—' : `${target}%`}`, barX + barWidth, 553);
    if (claw.pending) c.fillText('待确认', barX + barWidth, 495);
    else if (claw.holdOn!==undefined) {
      c.font = `500 23px ${FACE}`;
      c.fillText(actual===null?'反馈不可用':`保持信号 ${claw.holdOn==null?'—':claw.holdOn?'开':'关'} · 负载未知`,barX+barWidth,495);
    }

    c.fillStyle = '#264359';
    c.fillRect(barX, 584, barWidth, 20);
    if (actual !== null) {
      c.fillStyle = '#59d5ef';
      c.fillRect(barX, 584, barWidth * actual / 100, 20);
    }
    if (target !== null) {
      c.fillStyle = '#ffcb85';
      c.fillRect(barX + barWidth * target / 100 - 3, 576, 6, 36);
    }
    c.textAlign = 'left';
    c.font = `500 24px ${FACE}`;
    c.fillStyle = '#94b5cb';
    c.fillText('左手 X / Y 调整 · 松键发送', barX, 642);
  }
}

function panel(width: number, height: number, texture: THREE.Texture, toneMapped: boolean) {
  return new THREE.Mesh(
    new THREE.PlaneGeometry(width, height),
    new THREE.MeshBasicMaterial({map: texture, depthTest: false, depthWrite: false, transparent: true, toneMapped}),
  );
}

function workspaceInModelCoordinates(bounds: ArWorkspaceBounds | null): THREE.Box3 | null {
  if (!bounds || bounds.min_m.length !== 3 || bounds.max_m.length !== 3) return null;
  const [xMin, yMin, zMin] = bounds.min_m;
  const [xMax, yMax, zMax] = bounds.max_m;
  if (![xMin, yMin, zMin, xMax, yMax, zMax].every(Number.isFinite)
      || xMin >= xMax || yMin >= yMax || zMin >= zMax) return null;
  return new THREE.Box3(new THREE.Vector3(xMin, zMin, -yMax), new THREE.Vector3(xMax, zMax, -yMin));
}

function closurePercent(value: number | null): number | null {
  return value !== null && Number.isFinite(value) && value >= 0 && value <= 1 ? Math.round(value * 100) : null;
}

function formatNumber(value: number, precision: number): string {
  if (!Number.isFinite(value)) return '—';
  const formatted = value.toFixed(precision);
  return Number(formatted) === 0 ? (0).toFixed(precision) : formatted.replace('-', '−');
}
