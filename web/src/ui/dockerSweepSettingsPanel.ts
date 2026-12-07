export interface DockerSweepSettings {
  acceleration_radps2: number;
  joint_speed_radps: number;
  motion_scale: number;
  available_accelerations: number[];
  available_joint_speeds: number[];
  available_scales: number[];
  ar_tcp_bounds?: {min_m: readonly number[];max_m: readonly number[];sweep_xy_m?: readonly (readonly number[])[]};
}

export type DockerSweepSettingsUpdate = Pick<DockerSweepSettings, 'acceleration_radps2' | 'joint_speed_radps' | 'motion_scale'>;

const DEFAULT_SETTINGS: DockerSweepSettings = {
  joint_speed_radps: 1.5, acceleration_radps2: 5, motion_scale: 1,
  available_joint_speeds: [1.5], available_accelerations: [5], available_scales: [1],
};

export class DockerSweepSettingsPanel {
  private readonly section: HTMLElement;
  private readonly speed: HTMLSelectElement;
  private readonly acceleration: HTMLSelectElement;
  private readonly scale: HTMLSelectElement;
  private readonly apply: HTMLButtonElement;
  private readonly status: HTMLElement;
  private settings: DockerSweepSettings | null = null;
  private writable = false;
  private pending = false;
  private generation = 0;

  constructor(
    root: HTMLElement,
    private readonly save: (values: DockerSweepSettingsUpdate) => Promise<DockerSweepSettings>,
    private readonly alwaysVisible = false,
  ) {
    this.section = document.createElement('section');
    this.section.className = 'simulation-settings-panel';
    this.section.hidden = true;
    this.section.innerHTML = `
      <h2>跟随参数</h2>
      <label for="docker-sweep-speed">关节速度上限</label>
      <select id="docker-sweep-speed"></select>
      <label for="docker-sweep-acceleration">追赶加速度</label>
      <select id="docker-sweep-acceleration"></select>
      <label for="docker-sweep-scale">手柄动作倍率</label>
      <select id="docker-sweep-scale"></select>
      <button type="button">应用设置</button>
      <p role="status">到位后可修改，下次握持生效</p>`;
    this.speed = this.section.querySelector<HTMLSelectElement>('#docker-sweep-speed')!;
    this.acceleration = this.section.querySelector<HTMLSelectElement>('#docker-sweep-acceleration')!;
    this.scale = this.section.querySelector<HTMLSelectElement>('#docker-sweep-scale')!;
    this.apply = this.section.querySelector('button')!;
    this.status = this.section.querySelector('p')!;
    this.apply.addEventListener('click', () => void this.submit());
    root.append(this.section);
    this.setSettings(null);
  }

  setSettings(settings: DockerSweepSettings | null, unavailable = '待连接 · 显示默认值'): void {
    this.generation++;
    this.pending = false;
    this.settings = settings;
    this.section.hidden = !this.alwaysVisible && settings === null;
    this.status.textContent = settings ? '到位后可修改，下次握持生效' : unavailable;
    const display = settings ?? (this.alwaysVisible ? DEFAULT_SETTINGS : null);
    if (display) {
      this.speed.replaceChildren(...display.available_joint_speeds.map(value => new Option(
        `${value.toFixed(value * 10 % 1 > 1e-8 ? 2 : 1)} rad/s`, String(value),
      )));
      this.acceleration.replaceChildren(...display.available_accelerations.map(value => new Option(
        `${value.toFixed(2)} rad/s²`, String(value),
      )));
      this.scale.replaceChildren(...display.available_scales.map(value => new Option(
        `${value.toFixed(1)} 倍${value===1 ? '（默认）' : ''}`, String(value),
      )));
      this.speed.value = String(display.joint_speed_radps);
      this.acceleration.value = String(display.acceleration_radps2);
      this.scale.value = String(display.motion_scale);
    }
    this.sync();
  }

  setWritable(writable: boolean): void {
    this.writable = writable;
    this.sync();
  }

  private sync(): void {
    const disabled = this.pending || !this.writable || !this.settings;
    this.speed.disabled = disabled;
    this.acceleration.disabled = disabled;
    this.scale.disabled = disabled;
    this.apply.disabled = disabled;
  }

  private async submit(): Promise<void> {
    if (this.apply.disabled) return;
    const generation = this.generation;
    this.pending = true;
    this.status.textContent = '正在应用…';
    this.sync();
    try {
      const settings = await this.save({
        acceleration_radps2: Number(this.acceleration.value),
        joint_speed_radps: Number(this.speed.value),
        motion_scale: Number(this.scale.value),
      });
      if (generation !== this.generation) return;
      this.setSettings(settings);
      this.status.textContent = '已应用，下次握持生效';
    } catch {
      if (generation !== this.generation) return;
      this.pending = false;
      this.status.textContent = '设置未应用，请松开控制键并等机械臂到位后重试';
      this.sync();
    }
  }
}
