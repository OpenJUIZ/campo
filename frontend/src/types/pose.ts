export type Vec3 = [number, number, number];
export type Quat = [number, number, number, number];

export type SimStatus = 'paused' | 'running';

export interface ObjectPose {
  id: string;
  position: Vec3;
  rotation: Quat;
}

export interface JointState {
  name: string;
  position: number;
  velocity: number;
  effort: number;
}

export interface PoseFrame {
  timestamp_ms: number;
  objects: ObjectPose[];
  sim_time?: number;
  status?: SimStatus;
  model_id?: string | null;
  joints?: JointState[];
}

export type ConnectionStatus = 'connecting' | 'connected' | 'disconnected' | 'error';

function isFiniteNumber(value: unknown): value is number {
  return typeof value === 'number' && Number.isFinite(value);
}

function isNumberTuple(value: unknown, length: number): boolean {
  return Array.isArray(value) && value.length === length && value.every(isFiniteNumber);
}

function isObjectPose(value: unknown): value is ObjectPose {
  if (typeof value !== 'object' || value === null) {
    return false;
  }
  const candidate = value as Record<string, unknown>;
  return (
    typeof candidate.id === 'string' &&
    candidate.id.length > 0 &&
    isNumberTuple(candidate.position, 3) &&
    isNumberTuple(candidate.rotation, 4)
  );
}

function isJointState(value: unknown): value is JointState {
  if (typeof value !== 'object' || value === null) {
    return false;
  }
  const candidate = value as Record<string, unknown>;
  return (
    typeof candidate.name === 'string' &&
    candidate.name.length > 0 &&
    isFiniteNumber(candidate.position) &&
    isFiniteNumber(candidate.velocity) &&
    isFiniteNumber(candidate.effort)
  );
}

function isSimStatus(value: unknown): value is SimStatus {
  return value === 'paused' || value === 'running';
}

export function parsePoseFrame(raw: string): PoseFrame | null {
  let parsed: unknown;
  try {
    parsed = JSON.parse(raw);
  } catch {
    return null;
  }

  if (typeof parsed !== 'object' || parsed === null) {
    return null;
  }

  const candidate = parsed as Record<string, unknown>;
  if (
    !isFiniteNumber(candidate.timestamp_ms) ||
    !Array.isArray(candidate.objects) ||
    !candidate.objects.every(isObjectPose)
  ) {
    return null;
  }

  const frame: PoseFrame = {
    timestamp_ms: candidate.timestamp_ms,
    objects: candidate.objects,
  };

  if ('sim_time' in candidate && candidate.sim_time !== undefined) {
    if (!isFiniteNumber(candidate.sim_time)) {
      return null;
    }
    frame.sim_time = candidate.sim_time;
  }

  if ('status' in candidate && candidate.status !== undefined) {
    if (!isSimStatus(candidate.status)) {
      return null;
    }
    frame.status = candidate.status;
  }

  if ('model_id' in candidate && candidate.model_id !== undefined) {
    if (candidate.model_id !== null && typeof candidate.model_id !== 'string') {
      return null;
    }
    frame.model_id = candidate.model_id;
  }

  if ('joints' in candidate && candidate.joints !== undefined) {
    if (!Array.isArray(candidate.joints) || !candidate.joints.every(isJointState)) {
      return null;
    }
    frame.joints = candidate.joints;
  }

  return frame;
}
