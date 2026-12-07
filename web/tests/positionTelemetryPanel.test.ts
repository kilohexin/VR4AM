// @vitest-environment jsdom
import {Euler, Quaternion} from 'three';
import {expect, it} from 'vitest';
import type {RobotStateMessage} from '../src/protocol/messages';
import {PositionTelemetryPanel} from '../src/ui/positionTelemetryPanel';

const state: RobotStateMessage = {
  v:1, type:'robot_state', mode:'ARMED', robot_state:'IDLE', server_mono_ns:2_000_000_000,
  robot_sample_mono_ns:1_950_000_000,
  actual_tcp:{p:[-.729, -.14, .115],q:new Quaternion().setFromEuler(
    new Euler(Math.PI/2, 0, -88*Math.PI/180, 'ZYX')).toArray()},
  actual_q:[0,-Math.PI/6,Math.PI/3,-Math.PI/6,Math.PI/2,0], gripper:0,
};

it('renders actual base-frame TCP in controller ZYX order and all six joint angles', () => {
  const root = document.createElement('div');
  const panel = new PositionTelemetryPanel(root);
  panel.update(state);
  const values = () => Array.from(root.querySelectorAll('dd'), el => el.textContent);
  expect(values()).toEqual(['-0.729 m','-0.140 m','0.115 m','-88.0°','0.0°','90.0°',
    '0.0°','-30.0°','60.0°','-30.0°','90.0°','0.0°']);
  panel.update(null);
  expect(values()).toEqual(Array(12).fill('—'));
});

it('never labels older measurements or disconnected placeholder positions as live', () => {
  const root = document.createElement('div');
  const panel = new PositionTelemetryPanel(root);
  panel.update({...state, robot_sample_mono_ns:1_000_000_000});
  expect(root.textContent).toContain('反馈延迟');
  expect(root.textContent).toContain('-0.729 m');
  panel.update({...state, mode:'DISCONNECTED'});
  expect(root.textContent).toContain('等待反馈');
  expect(root.textContent).not.toContain('-0.729 m');
});
