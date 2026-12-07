import {Euler, Quaternion} from 'three';
import type {RobotStateMessage} from '../protocol/messages';

const RAD_TO_DEG = 180 / Math.PI;

export class PositionTelemetryPanel {
  private readonly status: HTMLElement;
  private readonly values: HTMLElement[];
  private readonly angles = new Euler(0, 0, 0, 'ZYX');
  private readonly rotation = new Quaternion();

  constructor(root: HTMLElement) {
    const section = document.createElement('section');
    section.className = 'position-telemetry';
    section.setAttribute('aria-label', '机械臂位置反馈');
    section.innerHTML = `
      <div class="position-telemetry-heading">
        <h2>当前坐标位置</h2>
        <span>基座坐标 · TCP</span>
      </div>
      <dl>${tiles(['X', 'Y', 'Z', 'Rz', 'Ry', 'Rx'])}</dl>
      <div class="position-telemetry-heading">
        <h2>当前关节位置</h2>
        <span class="position-telemetry-status">等待反馈</span>
      </div>
      <dl>${tiles(['J1', 'J2', 'J3', 'J4', 'J5', 'J6'])}</dl>`;
    this.status = section.querySelector<HTMLElement>('.position-telemetry-status')!;
    this.values = Array.from(section.querySelectorAll<HTMLElement>('dd'));
    root.append(section);
  }

  update(state: RobotStateMessage | null): void {
    if (!state || state.mode === 'DISCONNECTED' || state.robot_state === 'DISCONNECTED') {
      this.status.textContent = '等待反馈';
      this.status.dataset.delayed = 'false';
      this.values.forEach(field => {field.textContent = '—';});
      return;
    }

    const ageMs = state.robot_sample_mono_ns == null
      ? null : (state.server_mono_ns - state.robot_sample_mono_ns) / 1e6;
    const delayed = ageMs !== null && ageMs >= 250;
    this.status.textContent = delayed ? '反馈延迟' : '当前位置反馈';
    this.status.dataset.delayed = String(delayed);
    const {actual_tcp: tcp, actual_q: joints} = state;
    const {x, y, z} = this.angles.setFromQuaternion(this.rotation.fromArray(tcp.q), 'ZYX');
    const measurements = [
      ...tcp.p.map(position => `${fixed(position, 3)} m`),
      ...[z, y, x, ...joints].map(angle => `${fixed(angle * RAD_TO_DEG, 1)}°`),
    ];
    this.values.forEach((field, index) => {
      if (field.textContent !== measurements[index]) field.textContent = measurements[index];
    });
  }
}

function tiles(labels: readonly string[]): string {
  return labels.map(label => `<div><dt>${label}</dt><dd>—</dd></div>`).join('');
}

function fixed(value: number, precision: number): string {
  const formatted = value.toFixed(precision);
  return Number(formatted) === 0 ? (0).toFixed(precision) : formatted;
}
