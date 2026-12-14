import { parsePoseFrame, type ConnectionStatus, type PoseFrame } from '../types/pose';

export interface WebSocketLike {
  onopen: ((event: Event) => void) | null;
  onmessage: ((event: MessageEvent) => void) | null;
  onerror: ((event: Event) => void) | null;
  onclose: ((event: CloseEvent) => void) | null;
  close(): void;
}

export interface PoseWebSocketClientOptions {
  url: string;
  onStatusChange: (status: ConnectionStatus) => void;
  onFrame: (frame: PoseFrame) => void;
  reconnectDelayMs?: number;
  createSocket?: (url: string) => WebSocketLike;
}

export interface PoseWebSocketClient {
  dispose(): void;
}

export function getDefaultWsUrl(
  loc: Pick<Location, 'protocol' | 'host'> = window.location,
): string {
  const wsProtocol = loc.protocol === 'https:' ? 'wss:' : 'ws:';
  return `${wsProtocol}//${loc.host}/ws`;
}

export function createPoseWebSocketClient(
  options: PoseWebSocketClientOptions,
): PoseWebSocketClient {
  const {
    url,
    onStatusChange,
    onFrame,
    reconnectDelayMs = 2000,
    createSocket = (targetUrl) => new WebSocket(targetUrl),
  } = options;

  let socket: WebSocketLike | null = null;
  let reconnectTimer: ReturnType<typeof setTimeout> | null = null;
  let disposed = false;

  const connect = () => {
    if (disposed) {
      return;
    }

    onStatusChange('connecting');
    const ws = createSocket(url);
    socket = ws;

    ws.onopen = () => {
      if (!disposed) {
        onStatusChange('connected');
      }
    };

    ws.onmessage = (event) => {
      if (disposed || typeof event.data !== 'string') {
        return;
      }
      const frame = parsePoseFrame(event.data);
      if (frame) {
        onFrame(frame);
      }
    };

    ws.onerror = () => {
      if (!disposed) {
        onStatusChange('error');
      }
    };

    ws.onclose = () => {
      if (disposed) {
        return;
      }
      onStatusChange('disconnected');
      if (reconnectDelayMs > 0) {
        reconnectTimer = setTimeout(() => {
          reconnectTimer = null;
          connect();
        }, reconnectDelayMs);
      }
    };
  };

  connect();

  return {
    dispose() {
      disposed = true;
      if (reconnectTimer !== null) {
        clearTimeout(reconnectTimer);
        reconnectTimer = null;
      }
      if (socket) {
        socket.close();
        socket = null;
      }
    },
  };
}
