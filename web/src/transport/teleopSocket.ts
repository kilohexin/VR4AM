import {
  isFinitePositionInputMessage,
  type FinitePositionInputMessage,
  isArmFeedbackMessage,
  isDisarmAckMessage,
  type DisarmAckMessage,
  isGripperResultMessage,
  type GripperRequestMessage,
  type GripperCancelMessage,
  type GripperResultMessage,
  isConnectionRejectedMessage,
  isDiagnosticsMessage,
  isFaultResetResultMessage,
  isHomeResultMessage,
  isOfflineRehearsalClientMessage,
  isOfflineRehearsalFeedbackMessage,
  isRobotStateMessage,
  isSetSimulationScaleMessage,
  isSimulationScaleResultMessage,
  PROTOCOL_VERSION,
  type ClientControlMessage,
  type ArmFeedbackMessage,
  type DiagnosticsMessage,
  type FaultResetResultMessage,
  type HomeResultMessage,
  type OfflineRehearsalClientMessage,
  type OfflineRehearsalFeedbackMessage,
  type RobotStateMessage,
  type SetSimulationScaleMessage,
  type SimulationScaleResultMessage,
  type VRFrame,
} from '../protocol/messages';

export type SocketFactory = (url: string) => WebSocket;

export type TeleopConnectionStatus =
  | {state: 'connected'}
  | {state: 'occupied'; message: string}
  | {state: 'ended'; message: string}
  | {state: 'faulted'; message: string}
  | {state: 'unreachable'}
  | {state: 'disconnected'}
  | {state: 'reconnecting'};

const INITIAL_RECONNECT_DELAY_MS = 250;
const MAX_RECONNECT_DELAY_MS = 2_000;
const OCCUPIED_INITIAL_RECONNECT_DELAY_MS = 2_000;
const OCCUPIED_MAX_RECONNECT_DELAY_MS = 5_000;
// Applies only while a manually opened browser connection is negotiating.
const MANUAL_OPEN_TIMEOUT_MS = 10_000;
const OPEN_READY_STATE = 1;
const CONNECTING_READY_STATE = 0;

export class TeleopSocket {
  private socket: WebSocket | null = null;
  private reconnectTimer: ReturnType<typeof setTimeout> | null = null;
  private openTimer: ReturnType<typeof setTimeout> | null = null;
  private occupied = false;
  private reconnectDelayMs = INITIAL_RECONNECT_DELAY_MS;
  private occupiedReconnectDelayMs = OCCUPIED_INITIAL_RECONNECT_DELAY_MS;
  private explicitClose = false;
  private generation = 0;

  constructor(
    private readonly url: string,
    private readonly onRobotState: (state: RobotStateMessage) => void,
    private readonly socketFactory: SocketFactory = (socketUrl) => new WebSocket(socketUrl),
    private readonly onConnectionChange: (status: TeleopConnectionStatus) => void = () => {},
    private readonly onArmFeedback: (message: ArmFeedbackMessage) => void = () => {},
    private readonly onFaultResetResult: (message: FaultResetResultMessage) => void = () => {},
    private readonly onHomeResult: (message: HomeResultMessage) => void = () => {},
    private readonly onDiagnostics: (message: DiagnosticsMessage) => void = () => {},
    private readonly onOfflineRehearsalFeedback: (message: OfflineRehearsalFeedbackMessage) => void = () => {},
    private readonly onSimulationScaleResult: (message: SimulationScaleResultMessage) => void = () => {},
    private readonly onGripperResult: (message: GripperResultMessage) => void = () => {},
    private readonly onDisarmAck: (message: DisarmAckMessage) => void = () => {},
    private readonly autoReconnect = true,
  ) {}

  connect(): void {
    if (this.explicitClose || this.reconnectTimer !== null) return;
    if (
      this.socket !== null &&
      (this.socket.readyState === CONNECTING_READY_STATE || this.socket.readyState === OPEN_READY_STATE)
    ) {
      return;
    }
    this.openSocket();
  }

  sendFrame(frame: VRFrame): void {
    this.send(frame);
  }

  sendPositionInput(message:FinitePositionInputMessage):void {
    if(isFinitePositionInputMessage(message))this.send(message);
  }

  sendControl(message: ClientControlMessage): void {
    this.send(message);
  }

  sendGripper(message: GripperRequestMessage): void {
    if (!Number.isFinite(message.value) || message.value<0 || message.value>1) return;
    this.send(message);
  }

  cancelGripper(requestId: string): void {
    this.send({v: 1, type: 'gripper_cancel', request_id: requestId});
  }

  sendRehearsal(message: OfflineRehearsalClientMessage): void {
    if (!isOfflineRehearsalClientMessage(message)) return;
    this.send(message);
  }

  sendSimulationScale(message: SetSimulationScaleMessage): void {
    if (!isSetSimulationScaleMessage(message)) return;
    this.send(message);
  }

  close(): void {
    if (this.explicitClose) return;
    this.explicitClose = true;
    this.clearOpenTimer();
    this.generation += 1;
    if (this.reconnectTimer !== null) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
    const socket = this.socket;
    this.socket = null;
    if (socket !== null) this.onConnectionChange({state: 'disconnected'});
    socket?.close();
  }

  private clearOpenTimer(): void {
    if (this.openTimer !== null) clearTimeout(this.openTimer);
    this.openTimer = null;
  }

  private openSocket(): void {
    if (this.explicitClose) return;
    const generation = ++this.generation;
    let socket: WebSocket;
    try {
      socket = this.socketFactory(this.url);
    } catch {
      this.socket = null;
      this.onConnectionChange({state: 'unreachable'});
      if (this.autoReconnect) {
        this.onConnectionChange({state: 'reconnecting'});
        this.scheduleReconnect(generation);
      }
      return;
    }
    this.clearOpenTimer();
    this.socket = socket;
    this.occupied = false;
    let opened = false;
    if (!this.autoReconnect) {
      this.openTimer = setTimeout(() => {
        if (!this.isCurrent(socket, generation) || socket.readyState !== CONNECTING_READY_STATE) return;
        this.openTimer = null;
        this.socket = null;
        socket.close();
        this.onConnectionChange({state: 'unreachable'});
      }, MANUAL_OPEN_TIMEOUT_MS);
    }

    socket.onopen = () => {
      if (!this.isCurrent(socket, generation)) return;
      this.clearOpenTimer();
      opened = true;
      this.onConnectionChange({state: 'connected'});
      this.sendControl({
        v: PROTOCOL_VERSION,
        type: 'hello',
        request_id: `hello-${generation}`,
      });
    };

    socket.onmessage = (event) => {
      if (!this.isCurrent(socket, generation) || typeof event.data !== 'string') return;
      try {
        const message: unknown = JSON.parse(event.data);
        if (isConnectionRejectedMessage(message)) {
          if(message.reason==='backend_fault'||message.reason==='session_ended'){
            this.explicitClose=true;this.socket=null;
            this.onConnectionChange({state:message.reason==='session_ended'?'ended':'faulted',message:message.message});
            socket.close();return;
          }
          // A rejected owner must be retired before the next manual click,
          // even if the server has not sent the close handshake yet.
          if (!this.autoReconnect) {
            this.socket = null;
            socket.close();
          }
          this.occupied = true;
          this.reconnectDelayMs = this.occupiedReconnectDelayMs;
          this.onConnectionChange({state: 'occupied', message: message.message});
        } else if (isRobotStateMessage(message)) {
          this.reconnectDelayMs=INITIAL_RECONNECT_DELAY_MS;
          this.occupiedReconnectDelayMs = OCCUPIED_INITIAL_RECONNECT_DELAY_MS;
          this.onRobotState(message);
        } else if (isArmFeedbackMessage(message)) this.onArmFeedback(message);
        else if (isDisarmAckMessage(message)) this.onDisarmAck(message);
        else if (isFaultResetResultMessage(message)) this.onFaultResetResult(message);
        else if (isHomeResultMessage(message)) this.onHomeResult(message);
        else if (isDiagnosticsMessage(message)) this.onDiagnostics(message);
        else if (isOfflineRehearsalFeedbackMessage(message)) this.onOfflineRehearsalFeedback(message);
        else if (isSimulationScaleResultMessage(message)) this.onSimulationScaleResult(message);
        else if (isGripperResultMessage(message)) this.onGripperResult(message);
      } catch {
        // Malformed or unsupported messages are ignored at the transport boundary.
      }
    };

    socket.onclose = () => {
      if (!this.isCurrent(socket, generation)) return;
      this.clearOpenTimer();
      this.socket = null;
      if (!this.occupied) {
        this.onConnectionChange({state: opened || this.autoReconnect ? 'disconnected' : 'unreachable'});
        if (this.autoReconnect) this.onConnectionChange({state: 'reconnecting'});
      }
      if (this.autoReconnect) this.scheduleReconnect(generation);
    };
  }

  private isCurrent(socket: WebSocket, generation: number): boolean {
    return !this.explicitClose && this.socket === socket && this.generation === generation;
  }

  private scheduleReconnect(generation: number): void {
    if (this.explicitClose || this.generation !== generation || this.reconnectTimer !== null) return;
    const delay = this.reconnectDelayMs;
    const maxDelay = this.occupied ? OCCUPIED_MAX_RECONNECT_DELAY_MS : MAX_RECONNECT_DELAY_MS;
    this.reconnectDelayMs = Math.min(this.reconnectDelayMs * 2, maxDelay);
    if (this.occupied) this.occupiedReconnectDelayMs = this.reconnectDelayMs;
    this.reconnectTimer = setTimeout(() => {
      this.reconnectTimer = null;
      if (this.explicitClose || this.generation !== generation) return;
      this.openSocket();
    }, delay);
  }

  private send(message: VRFrame | ClientControlMessage | OfflineRehearsalClientMessage | SetSimulationScaleMessage | GripperRequestMessage | GripperCancelMessage | FinitePositionInputMessage): void {
    if (this.socket?.readyState !== OPEN_READY_STATE) return;
    this.socket.send(JSON.stringify(message));
  }
}
