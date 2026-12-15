import { afterEach, describe, expect, it, vi } from 'vitest';
import {
  SimApiError,
  getSimulationState,
  loadSimulation,
  pauseSimulation,
  playSimulation,
  resetSimulation,
  stepSimulation,
  unloadSimulation,
} from './simApi';

function jsonResponse(body: unknown, status = 200): Response {
  return new Response(JSON.stringify(body), {
    status,
    headers: { 'Content-Type': 'application/json' },
  });
}

const sampleState = {
  status: 'paused' as const,
  sim_time: 0,
  dt: 1 / 60,
  model_id: 'pendulum',
  objects: [{ id: 'base_link', position: [0, 0, 0], rotation: [0, 0, 0, 1] }],
  joints: [{ name: 'j1', position: 0, velocity: 0, effort: 0 }],
};

describe('simApi', () => {
  afterEach(() => {
    vi.unstubAllGlobals();
    vi.restoreAllMocks();
  });

  it('calls GET /api/sim/state and returns parsed SimState', async () => {
    const fetchMock = vi.fn().mockResolvedValue(jsonResponse(sampleState));
    vi.stubGlobal('fetch', fetchMock);

    const state = await getSimulationState('http://localhost:3000/');
    expect(state).toEqual(sampleState);
    expect(fetchMock).toHaveBeenCalledWith('http://localhost:3000/api/sim/state', {
      method: 'GET',
    });
  });

  it('calls POST /api/sim/load with options payload', async () => {
    const fetchMock = vi.fn().mockResolvedValue(jsonResponse(sampleState));
    vi.stubGlobal('fetch', fetchMock);

    const state = await loadSimulation({
      model_id: 'pendulum',
      fix_base: false,
      add_ground_plane: true,
      base_pose: { position: [0, 0, 1], rotation: [0, 0, 0, 1] },
    });
    expect(state).toEqual(sampleState);
    expect(fetchMock).toHaveBeenCalledWith('/api/sim/load', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        model_id: 'pendulum',
        fix_base: false,
        add_ground_plane: true,
        base_pose: { position: [0, 0, 1], rotation: [0, 0, 0, 1] },
      }),
    });
  });

  it('calls play, pause, reset, unload, and step endpoints', async () => {
    const fetchMock = vi.fn().mockImplementation(() => Promise.resolve(jsonResponse(sampleState)));
    vi.stubGlobal('fetch', fetchMock);

    await playSimulation();
    await pauseSimulation();
    await resetSimulation();
    await unloadSimulation();
    await stepSimulation({ steps: 5, dt: 0.01 });

    expect(fetchMock.mock.calls[0]).toEqual(['/api/sim/play', { method: 'POST' }]);
    expect(fetchMock.mock.calls[1]).toEqual(['/api/sim/pause', { method: 'POST' }]);
    expect(fetchMock.mock.calls[2]).toEqual(['/api/sim/reset', { method: 'POST' }]);
    expect(fetchMock.mock.calls[3]).toEqual(['/api/sim/unload', { method: 'POST' }]);
    expect(fetchMock.mock.calls[4]).toEqual([
      '/api/sim/step',
      {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ steps: 5, dt: 0.01 }),
      },
    ]);
  });

  it('throws SimApiError with server message on non-2xx response', async () => {
    const fetchMock = vi
      .fn()
      .mockResolvedValue(jsonResponse({ error: 'model not found' }, 404));
    vi.stubGlobal('fetch', fetchMock);

    await expect(loadSimulation({ model_id: 'missing' })).rejects.toMatchObject({
      name: 'SimApiError',
      status: 404,
      message: 'model not found',
    });
    await expect(loadSimulation({ model_id: 'missing' })).rejects.toBeInstanceOf(SimApiError);
  });
});
