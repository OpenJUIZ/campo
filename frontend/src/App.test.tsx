import { act, fireEvent, render, screen, waitFor } from '@testing-library/react';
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
    vi.restoreAllMocks();
  });

  it('renders the application title, connection status, and 3D scene container', async () => {
    const fetchMock = vi.fn().mockResolvedValue(
      new Response(JSON.stringify([]), {
        status: 200,
        headers: { 'Content-Type': 'application/json' },
      }),
    );
    vi.stubGlobal('fetch', fetchMock);

    render(<App />);
    expect(screen.getByRole('heading', { name: 'OpenJUIZ Campo' })).toBeInTheDocument();
    expect(screen.getByTestId('connection-status')).toHaveTextContent('Connecting');
    expect(screen.getByTestId('scene-canvas')).toBeInTheDocument();
    expect(screen.getByTestId('model-panel')).toBeInTheDocument();

    await waitFor(() => {
      expect(screen.getByText('登録されたモデルはありません')).toBeInTheDocument();
    });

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

  it('loads models list and fetches structure when a model is selected', async () => {
    const fetchMock = vi.fn((input: string | URL | Request) => {
      const url = typeof input === 'string' ? input : input.toString();
      if (url === '/api/models') {
        return Promise.resolve(
          new Response(
            JSON.stringify([
              {
                id: 'demo-bot',
                name: 'Demo Bot',
                created_at: '2026-12-14T00:00:00Z',
              },
            ]),
            {
              status: 200,
              headers: { 'Content-Type': 'application/json' },
            },
          ),
        );
      }
      if (url === '/api/models/demo-bot/structure') {
        return Promise.resolve(
          new Response(
            JSON.stringify({
              name: 'demo_bot_robot',
              links: [
                {
                  name: 'base_link',
                  visuals: [
                    {
                      origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
                      geometry: { type: 'box', size: [0.5, 0.5, 0.2] },
                    },
                  ],
                  collisions: [],
                },
              ],
              joints: [],
              materials: [],
            }),
            {
              status: 200,
              headers: { 'Content-Type': 'application/json' },
            },
          ),
        );
      }
      return Promise.resolve(new Response('Not Found', { status: 404 }));
    });
    vi.stubGlobal('fetch', fetchMock);

    render(<App />);

    const modelBtn = await screen.findByRole('button', { name: /Demo Bot.*demo-bot/ });
    fireEvent.click(modelBtn);

    await waitFor(() => {
      expect(screen.getByTestId('scene-canvas')).toHaveAttribute(
        'data-active-model',
        'demo_bot_robot',
      );
    });

    fireEvent.click(screen.getByRole('button', { name: /デフォルト表示/ }));
    expect(screen.getByTestId('scene-canvas')).toHaveAttribute('data-active-model', '');
  });

  it('loads selected model into physics simulation and wires Play / Pause / Step / Reset buttons', async () => {
    const simCalls: string[] = [];
    const fetchMock = vi.fn((input: string | URL | Request, init?: RequestInit) => {
      const url = typeof input === 'string' ? input : input.toString();
      const method = init?.method ?? 'GET';
      if (url === '/api/models') {
        return Promise.resolve(
          new Response(
            JSON.stringify([
              { id: 'demo-bot', name: 'Demo Bot', created_at: '2026-12-14T00:00:00Z' },
            ]),
            { status: 200, headers: { 'Content-Type': 'application/json' } },
          ),
        );
      }
      if (url === '/api/models/demo-bot/structure') {
        return Promise.resolve(
          new Response(
            JSON.stringify({
              name: 'demo_bot_robot',
              links: [{ name: 'base_link', visuals: [], collisions: [] }],
              joints: [],
              materials: [],
            }),
            { status: 200, headers: { 'Content-Type': 'application/json' } },
          ),
        );
      }
      if (url === '/api/sim/state') {
        return Promise.resolve(
          new Response(
            JSON.stringify({
              status: 'paused',
              sim_time: 0,
              dt: 1 / 60,
              model_id: null,
              objects: [],
              joints: [],
            }),
            { status: 200, headers: { 'Content-Type': 'application/json' } },
          ),
        );
      }
      if (url === '/api/sim/load' && method === 'POST') {
        simCalls.push('load');
        return Promise.resolve(
          new Response(
            JSON.stringify({
              status: 'paused',
              sim_time: 0,
              dt: 1 / 60,
              model_id: 'demo-bot',
              objects: [{ id: 'base_link', position: [0, 0, 0], rotation: [0, 0, 0, 1] }],
              joints: [],
            }),
            { status: 200, headers: { 'Content-Type': 'application/json' } },
          ),
        );
      }
      if (url === '/api/sim/play' && method === 'POST') {
        simCalls.push('play');
        return Promise.resolve(
          new Response(
            JSON.stringify({
              status: 'running',
              sim_time: 0.1,
              dt: 1 / 60,
              model_id: 'demo-bot',
              objects: [{ id: 'base_link', position: [0, 0, 0], rotation: [0, 0, 0, 1] }],
              joints: [],
            }),
            { status: 200, headers: { 'Content-Type': 'application/json' } },
          ),
        );
      }
      if (url === '/api/sim/pause' && method === 'POST') {
        simCalls.push('pause');
        return Promise.resolve(
          new Response(
            JSON.stringify({
              status: 'paused',
              sim_time: 0.2,
              dt: 1 / 60,
              model_id: 'demo-bot',
              objects: [{ id: 'base_link', position: [0, 0, 0], rotation: [0, 0, 0, 1] }],
              joints: [],
            }),
            { status: 200, headers: { 'Content-Type': 'application/json' } },
          ),
        );
      }
      if (url === '/api/sim/step' && method === 'POST') {
        simCalls.push('step');
        return Promise.resolve(
          new Response(
            JSON.stringify({
              status: 'paused',
              sim_time: 0.25,
              dt: 1 / 60,
              model_id: 'demo-bot',
              objects: [{ id: 'base_link', position: [0, 0, 0], rotation: [0, 0, 0, 1] }],
              joints: [],
            }),
            { status: 200, headers: { 'Content-Type': 'application/json' } },
          ),
        );
      }
      if (url === '/api/sim/reset' && method === 'POST') {
        simCalls.push('reset');
        return Promise.resolve(
          new Response(
            JSON.stringify({
              status: 'paused',
              sim_time: 0,
              dt: 1 / 60,
              model_id: 'demo-bot',
              objects: [{ id: 'base_link', position: [0, 0, 0], rotation: [0, 0, 0, 1] }],
              joints: [],
            }),
            { status: 200, headers: { 'Content-Type': 'application/json' } },
          ),
        );
      }
      return Promise.resolve(new Response('Not Found', { status: 404 }));
    });
    vi.stubGlobal('fetch', fetchMock);

    render(<App />);

    const modelBtn = await screen.findByRole('button', { name: /Demo Bot.*demo-bot/ });
    fireEvent.click(modelBtn);

    await waitFor(() => {
      expect(simCalls).toContain('load');
    });

    fireEvent.click(screen.getByRole('button', { name: 'Play' }));
    await waitFor(() => {
      expect(screen.getByTestId('sim-status')).toHaveTextContent('Running');
    });

    fireEvent.click(screen.getByRole('button', { name: 'Pause' }));
    await waitFor(() => {
      expect(screen.getByTestId('sim-status')).toHaveTextContent('Paused');
    });

    fireEvent.click(screen.getByRole('button', { name: 'Step' }));
    await waitFor(() => {
      expect(screen.getByTestId('sim-time')).toHaveTextContent('0.25s');
    });

    fireEvent.click(screen.getByRole('button', { name: 'Reset' }));
    await waitFor(() => {
      expect(screen.getByTestId('sim-time')).toHaveTextContent('0.00s');
    });

    // WS frame updates sim_time live
    act(() => {
      StubWebSocket.latest?.onmessage?.({
        data: JSON.stringify({
          timestamp_ms: 2000,
          sim_time: 3.5,
          status: 'running',
          model_id: 'demo-bot',
          objects: [{ id: 'base_link', position: [0, 0, 0], rotation: [0, 0, 0, 1] }],
          joints: [],
        }),
      } as MessageEvent);
    });
    expect(screen.getByTestId('sim-time')).toHaveTextContent('3.50s');
    expect(screen.getByTestId('sim-status')).toHaveTextContent('Running');
    expect(simCalls).toEqual(['load', 'play', 'pause', 'step', 'reset']);
  });

  it('integrates JointControlPanel with REST joint target APIs, WS joint telemetry, and Reset', async () => {
    const apiRequests: Array<{ url: string; method: string; body?: unknown }> = [];
    const fetchMock = vi.fn((input: string | URL | Request, init?: RequestInit) => {
      const url = typeof input === 'string' ? input : input.toString();
      const method = init?.method ?? 'GET';
      const parsedBody = typeof init?.body === 'string' ? JSON.parse(init.body) : undefined;
      apiRequests.push({ url, method, body: parsedBody });

      if (url === '/api/models') {
        return Promise.resolve(
          new Response(
            JSON.stringify([
              { id: 'arm-bot', name: 'Arm Bot', created_at: '2026-12-15T00:00:00Z' },
            ]),
            { status: 200, headers: { 'Content-Type': 'application/json' } },
          ),
        );
      }
      if (url === '/api/models/arm-bot/structure') {
        return Promise.resolve(
          new Response(
            JSON.stringify({
              name: 'arm_bot_robot',
              links: [
                { name: 'base_link', visuals: [], collisions: [] },
                { name: 'arm_link', visuals: [], collisions: [] },
              ],
              joints: [
                {
                  name: 'shoulder_joint',
                  joint_type: 'revolute',
                  parent: 'base_link',
                  child: 'arm_link',
                  origin: { xyz: [0, 0, 0.5], rpy: [0, 0, 0] },
                  axis: [0, 0, 1],
                  limit: { lower: -1.57, upper: 1.57, effort: 20, velocity: 5 },
                },
              ],
              materials: [],
            }),
            { status: 200, headers: { 'Content-Type': 'application/json' } },
          ),
        );
      }
      if (url === '/api/sim/state') {
        return Promise.resolve(
          new Response(
            JSON.stringify({
              status: 'paused',
              sim_time: 0,
              dt: 1 / 60,
              model_id: null,
              objects: [],
              joints: [],
            }),
            { status: 200, headers: { 'Content-Type': 'application/json' } },
          ),
        );
      }
      if (
        url === '/api/sim/load' ||
        url === '/api/sim/reset' ||
        url === '/api/sim/joints/shoulder_joint/target' ||
        url === '/api/sim/joints/targets'
      ) {
        return Promise.resolve(
          new Response(
            JSON.stringify({
              status: 'paused',
              sim_time: 0,
              dt: 1 / 60,
              model_id: 'arm-bot',
              objects: [],
              joints: [{ name: 'shoulder_joint', position: 0, velocity: 0, effort: 0 }],
            }),
            { status: 200, headers: { 'Content-Type': 'application/json' } },
          ),
        );
      }
      return Promise.resolve(new Response('Not Found', { status: 404 }));
    });
    vi.stubGlobal('fetch', fetchMock);

    render(<App />);

    const modelBtn = await screen.findByRole('button', { name: /Arm Bot.*arm-bot/ });
    fireEvent.click(modelBtn);

    const slider = (await screen.findByTestId(
      'joint-slider-shoulder_joint',
    )) as HTMLInputElement;

    // Move slider -> calls PUT /api/sim/joints/shoulder_joint/target
    fireEvent.change(slider, { target: { value: '0.75' } });
    await waitFor(() => {
      expect(apiRequests).toContainEqual({
        url: '/api/sim/joints/shoulder_joint/target',
        method: 'PUT',
        body: { mode: 'position', target: 0.75 },
      });
    });
    expect(slider.value).toBe('0.75');

    // WS frame updates live joint telemetry
    act(() => {
      StubWebSocket.latest?.onmessage?.({
        data: JSON.stringify({
          timestamp_ms: 3000,
          sim_time: 0.5,
          status: 'running',
          model_id: 'arm-bot',
          objects: [],
          joints: [{ name: 'shoulder_joint', position: 0.712, velocity: 0.04, effort: 1.25 }],
        }),
      } as MessageEvent);
    });
    expect(screen.getByTestId('joint-state-shoulder_joint')).toHaveTextContent('0.712 rad');

    // Zero all -> calls POST /api/sim/joints/targets with target 0
    fireEvent.click(screen.getByRole('button', { name: 'ゼロリセット' }));
    await waitFor(() => {
      expect(apiRequests).toContainEqual({
        url: '/api/sim/joints/targets',
        method: 'POST',
        body: { targets: [{ name: 'shoulder_joint', mode: 'position', target: 0 }] },
      });
    });

    // Free all -> calls POST /api/sim/joints/targets with mode free
    fireEvent.click(screen.getByRole('button', { name: '全関節脱力' }));
    await waitFor(() => {
      expect(apiRequests).toContainEqual({
        url: '/api/sim/joints/targets',
        method: 'POST',
        body: { targets: [{ name: 'shoulder_joint', mode: 'free' }] },
      });
    });

    // Move slider again and hit Reset -> slider target resets back to 0 (free)
    fireEvent.change(slider, { target: { value: '1.1' } });
    expect(slider.value).toBe('1.1');
    fireEvent.click(screen.getByRole('button', { name: 'Reset' }));
    await waitFor(() => {
      expect(slider.value).toBe('0');
    });
  });
});
