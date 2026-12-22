import {afterEach, beforeEach, describe, expect, it, vi} from 'vitest';
import validDiagnostics from '../../schemas/fixtures/diagnostics-valid.json';
import validOfflineRehearsalFinish from '../../schemas/fixtures/offline-rehearsal-finish-valid.json';
import robotFixture from '../../schemas/fixtures/robot-state-valid.json';
import vrFixture from '../../schemas/fixtures/vr-frame-valid.json';
import type {
  ClientControlMessage,
  DiagnosticsMessage,
  FaultResetResultMessage,
  HomeResultMessage,
  OfflineRehearsalClientMessage,
  OfflineRehearsalFeedbackMessage,
  RobotStateMessage,
  SimulationScaleResultMessage,
  VRFrame,
} from '../src/protocol/messages';
import {TeleopSocket, type TeleopConnectionStatus} from '../src/transport/teleopSocket';

class FakeSocket {
  readyState: number = WebSocket.CONNECTING;
  readonly sent: string[] = [];
  onopen: (() => void) | null = null;
  onclose: (() => void) | null = null;
  onmessage: ((event: {data: unknown}) => void) | null = null;
  onerror: (() => void) | null = null;

  send(value: string): void {
    this.sent.push(value);
  }

  close(): void {
    this.readyState = WebSocket.CLOSED;
  }

  open(): void {
    this.readyState = WebSocket.OPEN;
    this.onopen?.();
  }

  closeFromServer(): void {
    this.readyState = WebSocket.CLOSED;
    this.onclose?.();
  }

  message(data: unknown): void {
    this.onmessage?.({data});
  }
}

function setup(
  onRobotState: (state: RobotStateMessage) => void = () => {},
  onConnectionChange: (status: TeleopConnectionStatus) => void = () => {},
) {
  const sockets: FakeSocket[] = [];
  const client = new TeleopSocket('wss://test', onRobotState, () => {
    const socket = new FakeSocket();
    sockets.push(socket);
    return socket as unknown as WebSocket;
  }, onConnectionChange);
  return {client, sockets};
}

const validFrame = () => vrFixture as VRFrame;
it('stops reconnecting after an explicit backend fault rejection',()=>{
 const statuses:TeleopConnectionStatus[]=[];const {client,sockets}=setup(()=>{},s=>statuses.push(s));
 client.connect();sockets[0].open();
 sockets[0].message(JSON.stringify({v:1,type:'connection_rejected',reason:'backend_fault',message:'fault latched'}));
 sockets[0].closeFromServer();vi.advanceTimersByTime(60_000);
 expect(sockets).toHaveLength(1);expect(statuses.at(-1)).toEqual({state:'faulted',message:'fault latched'});
 client.close();
});
it('routes only validated stop acknowledgements to the control UI',()=>{
 const wire=new FakeSocket();const acks:any[]=[];
 const client=new TeleopSocket('wss://test',()=>{},()=>wire as unknown as WebSocket,
  undefined,undefined,undefined,undefined,undefined,undefined,undefined,undefined,m=>acks.push(m));
 client.connect();wire.open();
 const ack={v:1,type:'disarm_ack',request_id:'stop-1'};
 wire.message(JSON.stringify({...ack,extra:true}));wire.message(JSON.stringify({...ack,request_id:''}));
 wire.message(JSON.stringify(ack));expect(acks).toEqual([ack]);client.close();
});
const control = (type: ClientControlMessage['type']): ClientControlMessage => ({
  v: 1,
  type,
  request_id: `request-${type}`,
});

const rehearsalBegin = (): OfflineRehearsalClientMessage => ({
  v: 1,
  type: 'offline_rehearsal_begin',
  request_id: 'begin-1',
  plan_version: 1,
});

const rehearsalPhase = (): OfflineRehearsalClientMessage => ({
  v: 1,
  type: 'offline_rehearsal_phase',
  request_id: 'phase-1',
  run_id: 'run-1',
  phase: 'identity_preflight',
  status: 'passed',
  started_client_ms: 100,
  completed_client_ms: 200,
  target: {evidence: {source: 'fake'}},
  measurements: {max_error_mm: 0.25},
  failure: null,
});

const rehearsalFinish = (): OfflineRehearsalClientMessage => ({
  v: 1,
  type: 'offline_rehearsal_finish',
  request_id: 'finish-1',
  run_id: 'run-1',
  outcome: 'passed',
  failure: null,
});

beforeEach(() => vi.useFakeTimers());
afterEach(() => {
  vi.clearAllTimers();
  vi.useRealTimers();
});

describe('TeleopSocket', () => {
  it('reports connected, disconnected, then reconnecting for an ordinary close', () => {
    const states: TeleopConnectionStatus[] = [];
    const sockets: FakeSocket[] = [];
    const client = new TeleopSocket(
      'wss://test',
      () => {},
      () => {
        const socket = new FakeSocket();
        sockets.push(socket);
        return socket as unknown as WebSocket;
      },
      (status) => states.push(status),
    );

    client.connect();
    sockets[0].open();
    sockets[0].closeFromServer();

    expect(states).toEqual([
      {state: 'connected'},
      {state: 'disconnected'},
      {state: 'reconnecting'},
    ]);
  });

  it('reports unreachable then reconnecting when socket construction fails', () => {
    const states: TeleopConnectionStatus[] = [];
    const client = new TeleopSocket(
      'wss://test',
      () => {},
      () => {
        throw new Error('offline');
      },
      (status) => states.push(status),
    );

    client.connect();

    expect(states).toEqual([{state: 'unreachable'}, {state: 'reconnecting'}]);
    expect(vi.getTimerCount()).toBe(1);
  });

  it('preserves occupied state across close and retries at 2 then 4 then 5 seconds', () => {
    const states: TeleopConnectionStatus[] = [];
    const {client, sockets} = setup(() => {}, (status) => states.push(status));
    const rejection = JSON.stringify({
      v: 1,
      type: 'connection_rejected',
      reason: 'controller_occupied',
      message: '已有控制页面占用，请关闭电脑端网页后重试。',
    });
    const rejectAndClose = (socket: FakeSocket) => {
      socket.message(rejection);
      socket.closeFromServer();
    };

    client.connect();
    sockets[0].open();
    rejectAndClose(sockets[0]);

    expect(states.at(-1)).toEqual({
      state: 'occupied',
      message: '已有控制页面占用，请关闭电脑端网页后重试。',
    });
    vi.advanceTimersByTime(1_999);
    expect(sockets).toHaveLength(1);
    vi.advanceTimersByTime(1);
    expect(sockets).toHaveLength(2);

    sockets[1].open();
    rejectAndClose(sockets[1]);
    vi.advanceTimersByTime(3_999);
    expect(sockets).toHaveLength(2);
    vi.advanceTimersByTime(1);
    expect(sockets).toHaveLength(3);

    sockets[2].open();
    rejectAndClose(sockets[2]);
    vi.advanceTimersByTime(4_999);
    expect(sockets).toHaveLength(3);
    vi.advanceTimersByTime(1);
    expect(sockets).toHaveLength(4);

    sockets[3].open();
    expect(states.at(-1)).toEqual({state: 'connected'});
    expect(sockets[3].sent.map((value) => JSON.parse(value).type)).toEqual(['hello']);
  });

  it('drops frames before open and sends only hello when opened', () => {
    const {client, sockets} = setup();
    client.connect();
    client.sendFrame(validFrame());
    expect(sockets[0].sent).toEqual([]);

    sockets[0].open();
    const openedMessages = sockets[0].sent.map((value) => JSON.parse(value) as {type: string});
    expect(openedMessages).toHaveLength(1);
    expect(openedMessages[0].type).toBe('hello');
    expect(openedMessages.some(({type}) => type === 'arm_request')).toBe(false);
  });

  it('sends current frames and explicit controls only while open', () => {
    const {client, sockets} = setup();
    client.connect();
    sockets[0].open();

    client.sendFrame(validFrame());
    client.sendControl(control('arm_request'));
    expect(sockets[0].sent.map((value) => JSON.parse(value).type)).toEqual([
      'hello',
      'vr_frame',
      'arm_request',
    ]);

    sockets[0].readyState = WebSocket.CLOSING;
    client.sendFrame(validFrame());
    client.sendControl(control('disarm'));
    expect(sockets[0].sent).toHaveLength(3);
  });

  it('delivers only guard-approved robot state messages', () => {
    const states: RobotStateMessage[] = [];
    const {client, sockets} = setup((state) => states.push(state));
    client.connect();
    sockets[0].open();

    sockets[0].message('{not json');
    sockets[0].message(JSON.stringify({...robotFixture, extra: true}));
    sockets[0].message(JSON.stringify({...robotFixture, mode: 'CONNECTED'}));
    sockets[0].message(JSON.stringify(robotFixture));

    expect(states).toEqual([robotFixture]);
  });

  it('drops rehearsal reports before open and serializes them only while open', () => {
    const {client, sockets} = setup();
    client.connect();

    client.sendRehearsal(rehearsalBegin());
    expect(sockets[0].sent).toEqual([]);

    sockets[0].open();
    client.sendRehearsal(rehearsalBegin());
    expect(sockets[0].sent.map((value) => JSON.parse(value).type)).toEqual([
      'hello',
      'offline_rehearsal_begin',
    ]);

    sockets[0].readyState = WebSocket.CLOSING;
    client.sendRehearsal(rehearsalBegin());
    expect(sockets[0].sent).toHaveLength(2);
  });

  it('rejects non-JSON-safe rehearsal evidence before serializing and keeps the socket open', () => {
    const {client, sockets} = setup();
    client.connect();
    sockets[0].open();

    const invalidTarget = {
      ...rehearsalPhase(),
      target: {evidence: {latency_ms: Number.NaN}},
    } as OfflineRehearsalClientMessage;
    const invalidMeasurements = {
      ...rehearsalPhase(),
      measurements: {metrics: [0.1, Number.POSITIVE_INFINITY]},
    } as OfflineRehearsalClientMessage;
    const invalidTimestamp = {
      ...rehearsalPhase(),
      completed_client_ms: Number.NEGATIVE_INFINITY,
    } as OfflineRehearsalClientMessage;
    const invalidFinishEvidence = {
      ...rehearsalFinish(),
      failure: {evidence: {max_error_mm: Number.NEGATIVE_INFINITY}},
    } as OfflineRehearsalClientMessage;
    const invalidMotionField = {
      ...rehearsalBegin(),
      target_tcp: [0, 0, 0],
    } as unknown as OfflineRehearsalClientMessage;
    const invalidUndefinedEvidence = {
      ...rehearsalFinish(),
      failure: {evidence: undefined},
    } as unknown as OfflineRehearsalClientMessage;

    client.sendRehearsal(invalidTarget);
    client.sendRehearsal(invalidMeasurements);
    client.sendRehearsal(invalidTimestamp);
    client.sendRehearsal(invalidFinishEvidence);
    client.sendRehearsal(invalidMotionField);
    client.sendRehearsal(invalidUndefinedEvidence);

    expect(sockets[0].readyState).toBe(WebSocket.OPEN);
    expect(sockets[0].sent.map((value) => JSON.parse(value).type)).toEqual(['hello']);

    const validBegin = rehearsalBegin();
    const validPhase = rehearsalPhase();
    const validFinish = rehearsalFinish();
    client.sendRehearsal(validBegin);
    client.sendRehearsal(validPhase);
    client.sendRehearsal(validFinish);
    expect(sockets[0].sent.map((value) => JSON.parse(value))).toEqual([
      {v: 1, type: 'hello', request_id: 'hello-1'},
      validBegin,
      validPhase,
      validFinish,
    ]);
  });

  it('delivers exact rehearsal feedback only through its final callback', () => {
    const feedback: OfflineRehearsalFeedbackMessage[] = [];
    const armFeedback: unknown[] = [];
    const homeResults: HomeResultMessage[] = [];
    const sockets: FakeSocket[] = [];
    const client = new TeleopSocket(
      'wss://test',
      () => {},
      () => {
        const socket = new FakeSocket();
        sockets.push(socket);
        return socket as unknown as WebSocket;
      },
      () => {},
      (message) => armFeedback.push(message),
      () => {},
      (message) => homeResults.push(message),
      () => {},
      (message) => feedback.push(message),
    );
    client.connect();
    sockets[0].open();

    sockets[0].message(JSON.stringify({...validOfflineRehearsalFinish, hardware_verified: true}));
    sockets[0].message(JSON.stringify({...validOfflineRehearsalFinish, extra: true}));
    sockets[0].message(JSON.stringify(validOfflineRehearsalFinish));

    expect(feedback).toEqual([validOfflineRehearsalFinish]);
    expect(armFeedback).toEqual([]);
    expect(homeResults).toEqual([]);
  });

  it('delivers diagnostics only through the final owner-socket callback', () => {
    const diagnostics: DiagnosticsMessage[] = [];
    const sockets: FakeSocket[] = [];
    const client = new TeleopSocket(
      'wss://test',
      () => {},
      () => {
        const socket = new FakeSocket();
        sockets.push(socket);
        return socket as unknown as WebSocket;
      },
      () => {},
      () => {},
      () => {},
      () => {},
      (message) => diagnostics.push(message),
    );
    client.connect();
    sockets[0].open();

    sockets[0].message(JSON.stringify({...validDiagnostics, hardware_verified: true}));
    sockets[0].message(JSON.stringify(validDiagnostics));

    expect(diagnostics).toEqual([validDiagnostics]);
  });

  it('sends scale requests and delivers strict correlated results', () => {
    const results: SimulationScaleResultMessage[] = [];
    const sockets: FakeSocket[] = [];
    const client = new TeleopSocket(
      'wss://test',
      () => {},
      () => {
        const socket = new FakeSocket();
        sockets.push(socket);
        return socket as unknown as WebSocket;
      },
      () => {}, () => {}, () => {}, () => {}, () => {}, () => {},
      (message) => results.push(message),
    );
    client.connect();
    sockets[0].open();

    client.sendSimulationScale({
      v: 1,
      type: 'set_simulation_scale',
      request_id: 'scale-1',
      translation_scale: 1.8,
    });
    sockets[0].message(JSON.stringify({
      v: 1,
      type: 'simulation_scale_result',
      request_id: 'scale-1',
      accepted: true,
      translation_scale: 1.8,
    }));

    expect(JSON.parse(sockets[0].sent.at(-1)!)).toMatchObject({
      type: 'set_simulation_scale',
      translation_scale: 1.8,
    });
    expect(results).toHaveLength(1);
  });

  it('delivers protocol-valid arm acknowledgements and rejections', () => {
    const feedback: unknown[] = [];
    const sockets: FakeSocket[] = [];
    const client = new TeleopSocket(
      'wss://test',
      () => {},
      () => {
        const socket = new FakeSocket();
        sockets.push(socket);
        return socket as unknown as WebSocket;
      },
      () => {},
      (message) => feedback.push(message),
    );
    client.connect();
    sockets[0].open();

    sockets[0].message(JSON.stringify({v: 1, type: 'arm_ack', request_id: 'arm-1'}));
    sockets[0].message(JSON.stringify({
      v: 1,
      type: 'arm_rejected',
      request_id: 'arm-2',
      message: '请先松开手柄抓握键，再请求使能。',
    }));
    sockets[0].message(JSON.stringify({v: 1, type: 'arm_ack', request_id: ''}));

    expect(feedback).toEqual([
      {v: 1, type: 'arm_ack', request_id: 'arm-1'},
      {
        v: 1,
        type: 'arm_rejected',
        request_id: 'arm-2',
        message: '请先松开手柄抓握键，再请求使能。',
      },
    ]);
  });

  it('delivers only valid fault reset results in arrival order without disturbing other channels', () => {
    const results: FaultResetResultMessage[] = [];
    const states: RobotStateMessage[] = [];
    const connectionStates: TeleopConnectionStatus[] = [];
    const armFeedback: unknown[] = [];
    const sockets: FakeSocket[] = [];
    const client = new TeleopSocket(
      'wss://test',
      (state) => states.push(state),
      () => {
        const socket = new FakeSocket();
        sockets.push(socket);
        return socket as unknown as WebSocket;
      },
      (status) => connectionStates.push(status),
      (message) => armFeedback.push(message),
      (message) => results.push(message),
    );
    client.connect();
    sockets[0].open();

    const accepted = {
      v: 1,
      type: 'fault_reset_result',
      request_id: 'r1',
      accepted: true,
      mode: 'DISARMED',
    };
    const rejected = {
      v: 1,
      type: 'fault_reset_result',
      request_id: 'r2',
      accepted: false,
      reason: 'unrecoverable_fault',
      message: '该故障无法在线复位，请重启后端并重新检查。',
    };

    sockets[0].message(JSON.stringify(accepted));
    sockets[0].message(JSON.stringify({...accepted, extra: true}));
    sockets[0].message(JSON.stringify({...accepted, mode: 'READY'}));
    sockets[0].message(JSON.stringify({...accepted, accepted: false}));
    sockets[0].message(JSON.stringify({...rejected, reason: 'unknown'}));
    sockets[0].message(JSON.stringify({...rejected, accepted: true}));
    sockets[0].message(JSON.stringify(rejected));
    sockets[0].message(JSON.stringify(robotFixture));
    sockets[0].message(JSON.stringify({v: 1, type: 'arm_ack', request_id: 'arm-1'}));

    expect(results).toEqual([accepted, rejected]);
    expect(states).toEqual([robotFixture]);
    expect(armFeedback).toEqual([{v: 1, type: 'arm_ack', request_id: 'arm-1'}]);
    expect(connectionStates).toEqual([{state: 'connected'}]);
  });

  it('delivers only valid Home results through the Home callback', () => {
    const homeResults: HomeResultMessage[] = [];
    const faultResults: FaultResetResultMessage[] = [];
    const sockets: FakeSocket[] = [];
    const client = new TeleopSocket(
      'wss://test',
      () => {},
      () => {
        const socket = new FakeSocket();
        sockets.push(socket);
        return socket as unknown as WebSocket;
      },
      () => {},
      () => {},
      (message) => faultResults.push(message),
      (message) => homeResults.push(message),
    );
    client.connect();
    sockets[0].open();

    const accepted = {
      v: 1,
      type: 'home_result',
      request_id: 'home-1',
      accepted: true,
      mode: 'DISARMED',
    };
    const rejected = {
      v: 1,
      type: 'home_result',
      request_id: 'home-2',
      accepted: false,
      reason: 'grip_pressed',
      message: '请先松开手柄抓握键，再请求 Home。',
    };

    sockets[0].message(JSON.stringify(accepted));
    sockets[0].message(JSON.stringify({...accepted, extra: true}));
    sockets[0].message(JSON.stringify(rejected));

    expect(homeResults).toEqual([accepted, rejected]);
    expect(faultResults).toEqual([]);
  });

  it('reconnects exponentially with a two-second cap and never auto-arms', () => {
    const {client, sockets} = setup();
    client.connect();

    const expectedDelays = [250, 500, 1000, 2000, 2000];
    expectedDelays.forEach((delay, index) => {
      sockets.at(-1)?.closeFromServer();
      vi.advanceTimersByTime(delay - 1);
      expect(sockets).toHaveLength(index + 1);
      vi.advanceTimersByTime(1);
    });

    expect(sockets).toHaveLength(6);
    expect(
      sockets.flatMap((socket) => socket.sent).some((value) => JSON.parse(value).type === 'arm_request'),
    ).toBe(false);
  });

  it('does not create duplicate reconnect timers', () => {
    const {client, sockets} = setup();
    client.connect();
    sockets[0].closeFromServer();
    sockets[0].closeFromServer();

    expect(vi.getTimerCount()).toBe(1);
    vi.advanceTimersByTime(250);
    expect(sockets).toHaveLength(2);
    expect(vi.getTimerCount()).toBe(0);
  });

  it('ignores stale events from an older socket generation', () => {
    const states: RobotStateMessage[] = [];
    const {client, sockets} = setup((state) => states.push(state));
    client.connect();
    const stale = sockets[0];
    stale.closeFromServer();
    vi.advanceTimersByTime(250);
    const current = sockets[1];

    stale.open();
    stale.message(JSON.stringify(robotFixture));
    stale.closeFromServer();
    expect(stale.sent).toEqual([]);
    expect(states).toEqual([]);
    expect(vi.getTimerCount()).toBe(0);

    current.open();
    current.message(JSON.stringify(robotFixture));
    expect(current.sent.map((value) => JSON.parse(value).type)).toEqual(['hello']);
    expect(states).toEqual([robotFixture]);
  });

  it('close cancels reconnect and permanently closes the client', () => {
    const {client, sockets} = setup();
    client.connect();
    sockets[0].closeFromServer();
    expect(vi.getTimerCount()).toBe(1);

    client.close();
    expect(vi.getTimerCount()).toBe(0);
    vi.advanceTimersByTime(10_000);
    client.connect();
    expect(sockets).toHaveLength(1);
  });
});

it('reports a retired real owner separately and never reconnects',()=>{
 vi.useFakeTimers();
 try {
  const statuses:TeleopConnectionStatus[]=[];
  const {client,sockets}=setup(()=>{},s=>statuses.push(s));
  client.connect();sockets[0].open();
  sockets[0].message(JSON.stringify({v:1,type:'connection_rejected',reason:'session_ended',message:'已结束'}));
  sockets[0].closeFromServer();vi.advanceTimersByTime(60_000);
  expect(statuses.at(-1)).toEqual({state:'ended',message:'已结束'});
  expect(sockets).toHaveLength(1);
  client.close();
 }finally{vi.useRealTimers();}
});
