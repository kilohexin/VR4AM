// @vitest-environment jsdom
import {expect, it, vi} from 'vitest';
import {DockerSweepSettingsPanel} from '../src/ui/dockerSweepSettingsPanel';

it('keeps all three defaults visible but read-only in the unified console when offline', () => {
  const root = document.createElement('div');
  const save = vi.fn();
  const panel = new DockerSweepSettingsPanel(root, save, true);
  expect(root.querySelector('section')!.hidden).toBe(false);
  expect(Array.from(root.querySelectorAll('select'), select => select.value)).toEqual(['1.5', '5', '1']);
  panel.setWritable(true);
  root.querySelector('button')!.click();
  expect(save).not.toHaveBeenCalled();
  panel.setSettings(null, '参数读取失败');
  expect(root.querySelector('[role=status]')?.textContent).toBe('参数读取失败');
});

it('shows the stepped speed choices plus 3.14 and saves independent speed, acceleration and gain', async () => {
  const root = document.createElement('div');
  const settings = {
    acceleration_radps2: 5, joint_speed_radps: 1.5, motion_scale: 1,
    available_accelerations: [.1, .2, .6, 1, 2, 3, 4, 5],
    available_joint_speeds: [...Array.from({length:30}, (_, i) => (1+i)/10), 3.14],
    available_scales: Array.from({length:16}, (_, i) => (5+i)/10),
  };
  const save = vi.fn(async (values: {acceleration_radps2: number; motion_scale: number; joint_speed_radps: number}) =>
    ({...settings, ...values}));
  const panel = new DockerSweepSettingsPanel(root, save);
  const [speed, acceleration, scale] = root.querySelectorAll('select');
  const apply = root.querySelector('button')!;

  expect(root.querySelector('section')!.hidden).toBe(true);
  panel.setSettings(settings);
  expect(speed.value).toBe('1.5');
  expect(acceleration.value).toBe('5');
  expect(scale.selectedOptions[0].textContent).toBe('1.0 倍（默认）');
  expect(speed.options).toHaveLength(31);
  expect(speed.options[0].textContent).toBe('0.1 rad/s');
  expect(speed.options[29].textContent).toBe('3.0 rad/s');
  expect(speed.options[30].textContent).toBe('3.14 rad/s');
  expect(acceleration.options[7].textContent).toBe('5.00 rad/s²');
  expect(scale.options).toHaveLength(16);
  expect(scale.options[15].textContent).toBe('2.0 倍');
  expect(apply.disabled).toBe(true);
  panel.setWritable(true);
  speed.value = '3.14';
  acceleration.value = '0.6';
  scale.value = '1.3';
  apply.click();
  expect(apply.disabled).toBe(true);
  expect(save).toHaveBeenCalledWith({acceleration_radps2:.6, motion_scale:1.3, joint_speed_radps:3.14});
  await vi.waitFor(() => expect(root.querySelector('[role=status]')?.textContent).toContain('已应用'));
  expect(scale.value).toBe('1.3');
  panel.setWritable(false);
  expect(apply.disabled).toBe(true);
});
