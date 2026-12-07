import {describe, expect, it, vi} from 'vitest';
import {resolveTeleopSocketUrl, teleopEnvironment} from '../src/transport/socketUrl';
import config, {redirectLegacyTeleopPage} from '../vite.teleop.config';

it('serves one console at the original root and preserves legacy bookmarks', () => {
  const writeHead = vi.fn();
  const end = vi.fn();
  const next = vi.fn();
  const response = {writeHead, end} as unknown as Parameters<typeof redirectLegacyTeleopPage>[1];
  redirectLegacyTeleopPage({method:'GET',url:'/teleop/real/?saved-bookmark'} as Parameters<typeof redirectLegacyTeleopPage>[0], response, next);
  expect(writeHead).toHaveBeenCalledWith(307, {Location:'/?mode=real', 'Cache-Control':'no-store'});
  expect(end).toHaveBeenCalledOnce();
  redirectLegacyTeleopPage({method:'GET',url:'/?mode=real'} as Parameters<typeof redirectLegacyTeleopPage>[0], response, next);
  expect(next).toHaveBeenCalledOnce();
});

it('reserves the real control session for an explicit connection', () => {
  expect(resolveTeleopSocketUrl({protocol:'https:',host:'quest.test'}, undefined, '/teleop/real', true))
    .toBe('wss://quest.test/teleop/real/ws/v1/teleop?control=operator');
});

it('routes the selected environment to its fixed local adapter', () => {
  const location = {protocol:'https:',host:'quest.lan:8446'};
  expect(teleopEnvironment('/teleop/')).toBe('select');
  expect(teleopEnvironment('/teleop/docker/')).toBe('docker');
  expect(teleopEnvironment('/teleop/real/')).toBe('real');
  expect(teleopEnvironment('/teleop/real/extra')).toBeNull();
  expect(resolveTeleopSocketUrl(location,'wss://wrong.invalid/ws','/teleop/real'))
    .toBe('wss://quest.lan:8446/teleop/real/ws/v1/teleop');
  const routes = config.preview!.proxy!;
  for (const [environment,port] of [['docker',8780],['real',8769]] as const) {
    const path = `/teleop/${environment}/ws/v1/teleop`;
    const route = routes[path];
    expect(route).toMatchObject({target:`http://127.0.0.1:${port}`,ws:true});
    expect(typeof route === 'object' && route.rewrite?.(path)).toBe('/ws/v1/teleop');
  }
});

describe('resolveTeleopSocketUrl', () => {
  it('returns a configured override unchanged', () => {
    const configured = 'wss://relay.example.test/custom';

    expect(resolveTeleopSocketUrl({protocol: 'https:', host: '192.168.1.10:5173'}, configured))
      .toBe(configured);
  });

  it('uses same-origin WSS for an HTTPS page', () => {
    expect(resolveTeleopSocketUrl({protocol: 'https:', host: '192.168.1.10:5173'}))
      .toBe('wss://192.168.1.10:5173/ws/v1/teleop');
  });

  it('uses same-origin WS for an HTTP page', () => {
    expect(resolveTeleopSocketUrl({protocol: 'http:', host: 'localhost:5173'}))
      .toBe('ws://localhost:5173/ws/v1/teleop');
  });
});
