import { act, render, screen } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import App from './App';

class StubWebSocket {
  static latest: StubWebSocket | null = null;
  onopen: ((event: Event) => void) | null = null;
  onmessage: ((event: MessageEvent) => void) | null = null;
  onerror: ((event: Event) => void) | null = null;
  onclose: ((event: CloseEvent) => void) | null = null;

  constructor(public url: string) {
    StubWebSocket.latest = this;
  }

  close() {
    this.onclose?.(new Event('close') as CloseEvent);
  }
}

describe('App', () => {
  beforeEach(() => {
    StubWebSocket.latest = null;
    vi.stubGlobal('WebSocket', StubWebSocket);
  });

  afterEach(() => {
    vi.unstubAllGlobals();
  });

  it('renders the application title, connection status, and 3D scene container', () => {
    render(<App />);
    expect(screen.getByRole('heading', { name: 'OpenJUIZ Campo' })).toBeInTheDocument();
    expect(screen.getByTestId('connection-status')).toHaveTextContent('Connecting');
    expect(screen.getByTestId('scene-canvas')).toBeInTheDocument();

    act(() => {
      StubWebSocket.latest?.onopen?.(new Event('open'));
    });
    expect(screen.getByTestId('connection-status')).toHaveTextContent('Connected');

    act(() => {
      StubWebSocket.latest?.onmessage?.({
        data: JSON.stringify({
          timestamp_ms: 1000,
          objects: [
            {
              id: 'dummy_box',
              position: [0.5, 0.7, 0.1],
              rotation: [0, 0, 0, 1],
            },
          ],
        }),
      } as MessageEvent);
    });
    expect(screen.getByTestId('pose-telemetry')).toHaveTextContent('dummy_box');
  });
});
