export type Vec3 = [number, number, number];
export type Quat = [number, number, number, number];

export interface ObjectPose {
  id: string;
  position: Vec3;
  rotation: Quat;
}

export interface PoseFrame {
  timestamp_ms: number;
  objects: ObjectPose[];
}

export type ConnectionStatus = 'connecting' | 'connected' | 'disconnected' | 'error';

function isNumberTuple(value: unknown, length: number): boolean {
  return (
    Array.isArray(value) &&
    value.length === length &&
    value.every((item) => typeof item === 'number' && Number.isFinite(item))
  );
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
    typeof candidate.timestamp_ms !== 'number' ||
    !Number.isFinite(candidate.timestamp_ms) ||
    !Array.isArray(candidate.objects) ||
    !candidate.objects.every(isObjectPose)
  ) {
    return null;
  }

  return {
    timestamp_ms: candidate.timestamp_ms,
    objects: candidate.objects,
  };
}
