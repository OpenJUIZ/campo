import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { createPoseWebSocketClient, getDefaultWsUrl, type WebSocketLike } from './poseClient';
import type { ConnectionStatus, PoseFrame } from '../types/pose';

class MockWebSocket implements WebSocketLike {
  static instances: MockWebSocket[] = [];

  url: string;
  onopen: ((event: Event) => void) | null = null;
  onmessage: ((event: MessageEvent) => void) | null = null;
  onerror: ((event: Event) => void) | null = null;
  onclose: ((event: CloseEvent) => void) | null = null;
  closed = false;

  constructor(url: string) {
    this.url = url;
    MockWebSocket.instances.push(this);
  }

  close() {
    this.closed = true;
    this.onclose?.(new Event('close') as CloseEvent);
  }

  emitOpen() {
    this.onopen?.(new Event('open'));
  }

  emitMessage(data: string) {
    this.onmessage?.({ data } as MessageEvent);
  }

  emitError() {
    this.onerror?.(new Event('error'));
  }
}

describe('getDefaultWsUrl', () => {
  it('uses ws: for http: and wss: for https:', () => {
    expect(getDefaultWsUrl({ protocol: 'http:', host: 'localhost:5173' })).toBe(
      'ws://localhost:5173/ws',
    );
    expect(getDefaultWsUrl({ protocol: 'https:', host: 'campo.example.com' })).toBe(
      'wss://campo.example.com/ws',
    );
  });
});

describe('createPoseWebSocketClient', () => {
  beforeEach(() => {
    MockWebSocket.instances = [];
    vi.useFakeTimers();
  });

  afterEach(() => {
    vi.useRealTimers();
  });

  it('transitions status from connecting to connected and dispatches valid PoseFrames', () => {
    const statuses: ConnectionStatus[] = [];
    const frames: PoseFrame[] = [];

    const client = createPoseWebSocketClient({
      url: 'ws://localhost:3000/ws',
      onStatusChange: (s) => statuses.push(s),
      onFrame: (f) => frames.push(f),
      createSocket: (url) => new MockWebSocket(url),
    });

    expect(statuses).toEqual(['connecting']);
    const ws = MockWebSocket.instances[0];
    expect(ws.url).toBe('ws://localhost:3000/ws');

    ws.emitOpen();
    expect(statuses).toEqual(['connecting', 'connected']);

    ws.emitMessage(
      JSON.stringify({
        timestamp_ms: 42,
        objects: [{ id: 'dummy_box', position: [1, 2, 3], rotation: [0, 0, 0, 1] }],
      }),
    );
    ws.emitMessage('invalid-json');

    expect(frames).toHaveLength(1);
    expect(frames[0].objects[0].id).toBe('dummy_box');

    client.dispose();
    expect(ws.closed).toBe(true);
  });

  it('reports error and disconnected statuses and reconnects unless disposed', () => {
    const statuses: ConnectionStatus[] = [];

    const client = createPoseWebSocketClient({
      url: 'ws://localhost:3000/ws',
      reconnectDelayMs: 1000,
      onStatusChange: (s) => statuses.push(s),
      onFrame: () => {},
      createSocket: (url) => new MockWebSocket(url),
    });

    const first = MockWebSocket.instances[0];
    first.emitError();
    first.close();

    expect(statuses).toEqual(['connecting', 'error', 'disconnected']);

    vi.advanceTimersByTime(1000);
    expect(MockWebSocket.instances).toHaveLength(2);
    expect(statuses).toEqual(['connecting', 'error', 'disconnected', 'connecting']);

    client.dispose();
    vi.advanceTimersByTime(5000);
    expect(MockWebSocket.instances).toHaveLength(2);
  });
});
