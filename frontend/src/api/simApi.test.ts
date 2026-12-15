import { afterEach, describe, expect, it, vi } from 'vitest';
import {
  SimApiError,
  getSimulationJoints,
  getSimulationState,
  loadSimulation,
  pauseSimulation,
  playSimulation,
  resetSimulation,
  setJointTarget,
  setJointTargets,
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

  it('calls GET /api/sim/joints, PUT /api/sim/joints/:name/target, and POST /api/sim/joints/targets', async () => {
    const sampleJoints = {
      model_id: 'pendulum',
      sim_time: 0.5,
      joints: [
        {
          name: 'shoulder/joint',
          joint_type: 'revolute',
          actuated: true,
          limit: { lower: -1.5, upper: 1.5, max_effort: 10 },
          position: 0.25,
          velocity: 0.1,
          effort: 1.2,
          target: { mode: 'position', target: 0.5, stiffness: 100, damping: 10 },
        },
      ],
    };

    const fetchMock = vi
      .fn()
      .mockResolvedValueOnce(jsonResponse(sampleJoints))
      .mockResolvedValueOnce(jsonResponse(sampleState))
      .mockResolvedValueOnce(jsonResponse(sampleState));
    vi.stubGlobal('fetch', fetchMock);

    const joints = await getSimulationJoints('http://localhost:3000/');
    expect(joints).toEqual(sampleJoints);
    expect(fetchMock).toHaveBeenNthCalledWith(1, 'http://localhost:3000/api/sim/joints', {
      method: 'GET',
    });

    const singleState = await setJointTarget('shoulder/joint', {
      mode: 'position',
      target: 0.5,
    });
    expect(singleState).toEqual(sampleState);
    expect(fetchMock).toHaveBeenNthCalledWith(
      2,
      '/api/sim/joints/shoulder%2Fjoint/target',
      {
        method: 'PUT',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ mode: 'position', target: 0.5 }),
      },
    );

    const batchState = await setJointTargets([
      { name: 'j1', mode: 'position', target: 0.0 },
      { name: 'j2', mode: 'free' },
    ]);
    expect(batchState).toEqual(sampleState);
    expect(fetchMock).toHaveBeenNthCalledWith(3, '/api/sim/joints/targets', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        targets: [
          { name: 'j1', mode: 'position', target: 0.0 },
          { name: 'j2', mode: 'free' },
        ],
      }),
    });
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
