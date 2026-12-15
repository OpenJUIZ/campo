import type { JointState, ObjectPose, Quat, SimStatus, Vec3 } from '../types/pose';

export class SimApiError extends Error {
  readonly status: number;

  constructor(status: number, message: string) {
    super(message);
    this.name = 'SimApiError';
    this.status = status;
  }
}

export interface SimPose {
  position: Vec3;
  rotation: Quat;
}

export interface SimState {
  status: SimStatus;
  sim_time: number;
  dt: number;
  model_id: string | null;
  objects: ObjectPose[];
  joints: JointState[];
}

export interface LoadSimOptions {
  model_id: string;
  fix_base?: boolean;
  add_ground_plane?: boolean;
  ground_height?: number;
  base_pose?: SimPose;
}

export interface StepSimOptions {
  steps?: number;
  dt?: number;
}

export type JointTarget =
  | { mode: 'free' }
  | {
      mode: 'position';
      target: number;
      stiffness?: number;
      damping?: number;
      max_force?: number;
    }
  | {
      mode: 'velocity';
      target: number;
      damping?: number;
      max_force?: number;
    }
  | {
      mode: 'torque';
      effort: number;
    };

export type NamedJointTarget = JointTarget & { name: string };

export interface SimJointLimit {
  lower: number;
  upper: number;
  max_effort?: number;
  max_velocity?: number;
}

export interface SimJointInfo {
  name: string;
  joint_type: 'revolute' | 'continuous' | 'prismatic' | 'fixed' | 'spherical' | 'floating';
  actuated: boolean;
  limit?: SimJointLimit;
  position: number;
  velocity: number;
  effort: number;
  target: JointTarget;
}

export interface SimJointsSnapshot {
  model_id: string | null;
  sim_time: number;
  joints: SimJointInfo[];
}

function normalizeBaseUrl(baseUrl: string): string {
  return baseUrl.endsWith('/') ? baseUrl.slice(0, -1) : baseUrl;
}

async function extractErrorMessage(response: Response): Promise<string> {
  try {
    const contentType = response.headers.get('content-type') ?? '';
    if (contentType.includes('application/json')) {
      const payload = (await response.json()) as { error?: unknown };
      if (typeof payload.error === 'string' && payload.error.trim().length > 0) {
        return payload.error;
      }
    } else {
      const text = (await response.text()).trim();
      if (text.length > 0) {
        return text;
      }
    }
  } catch {
    // Ignore parse failures and fall back to HTTP status text.
  }

  return response.statusText || `HTTP ${response.status}`;
}

async function ensureOk(response: Response): Promise<Response> {
  if (!response.ok) {
    const message = await extractErrorMessage(response);
    throw new SimApiError(response.status, message);
  }
  return response;
}

export async function getSimulationState(baseUrl = ''): Promise<SimState> {
  const prefix = normalizeBaseUrl(baseUrl);
  const response = await ensureOk(
    await fetch(`${prefix}/api/sim/state`, {
      method: 'GET',
    }),
  );
  return (await response.json()) as SimState;
}

export async function loadSimulation(
  options: LoadSimOptions,
  baseUrl = '',
): Promise<SimState> {
  const prefix = normalizeBaseUrl(baseUrl);
  const response = await ensureOk(
    await fetch(`${prefix}/api/sim/load`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(options),
    }),
  );
  return (await response.json()) as SimState;
}

export async function unloadSimulation(baseUrl = ''): Promise<SimState> {
  const prefix = normalizeBaseUrl(baseUrl);
  const response = await ensureOk(
    await fetch(`${prefix}/api/sim/unload`, {
      method: 'POST',
    }),
  );
  return (await response.json()) as SimState;
}

export async function playSimulation(baseUrl = ''): Promise<SimState> {
  const prefix = normalizeBaseUrl(baseUrl);
  const response = await ensureOk(
    await fetch(`${prefix}/api/sim/play`, {
      method: 'POST',
    }),
  );
  return (await response.json()) as SimState;
}

export async function pauseSimulation(baseUrl = ''): Promise<SimState> {
  const prefix = normalizeBaseUrl(baseUrl);
  const response = await ensureOk(
    await fetch(`${prefix}/api/sim/pause`, {
      method: 'POST',
    }),
  );
  return (await response.json()) as SimState;
}

export async function resetSimulation(baseUrl = ''): Promise<SimState> {
  const prefix = normalizeBaseUrl(baseUrl);
  const response = await ensureOk(
    await fetch(`${prefix}/api/sim/reset`, {
      method: 'POST',
    }),
  );
  return (await response.json()) as SimState;
}

export async function stepSimulation(
  options?: StepSimOptions,
  baseUrl = '',
): Promise<SimState> {
  const prefix = normalizeBaseUrl(baseUrl);
  const init: RequestInit = options
    ? {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(options),
      }
    : { method: 'POST' };

  const response = await ensureOk(await fetch(`${prefix}/api/sim/step`, init));
  return (await response.json()) as SimState;
}

export async function getSimulationJoints(baseUrl = ''): Promise<SimJointsSnapshot> {
  const prefix = normalizeBaseUrl(baseUrl);
  const response = await ensureOk(
    await fetch(`${prefix}/api/sim/joints`, {
      method: 'GET',
    }),
  );
  return (await response.json()) as SimJointsSnapshot;
}

export async function setJointTarget(
  jointName: string,
  target: JointTarget,
  baseUrl = '',
): Promise<SimState> {
  const prefix = normalizeBaseUrl(baseUrl);
  const encodedName = encodeURIComponent(jointName);
  const response = await ensureOk(
    await fetch(`${prefix}/api/sim/joints/${encodedName}/target`, {
      method: 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(target),
    }),
  );
  return (await response.json()) as SimState;
}

export async function setJointTargets(
  targets: NamedJointTarget[],
  baseUrl = '',
): Promise<SimState> {
  const prefix = normalizeBaseUrl(baseUrl);
  const response = await ensureOk(
    await fetch(`${prefix}/api/sim/joints/targets`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ targets }),
    }),
  );
  return (await response.json()) as SimState;
}
