import type { JointInfo, JointTypeInfo, ModelStructure } from '../types/model';

export type ActuatedJointType = 'revolute' | 'continuous' | 'prismatic';

export interface JointSliderRange {
  min: number;
  max: number;
  step: number;
  positionUnit: string;
  velocityUnit: string;
  effortUnit: string;
}

const DEFAULT_REVOLUTE_LIMIT = Number(Math.PI.toFixed(2));

export function isActuatedJointType(jointType: JointTypeInfo): jointType is ActuatedJointType {
  return jointType === 'revolute' || jointType === 'continuous' || jointType === 'prismatic';
}

export function getActuatedJoints(modelStructure: ModelStructure | null): JointInfo[] {
  if (!modelStructure) {
    return [];
  }
  return modelStructure.joints.filter((joint) => isActuatedJointType(joint.joint_type));
}

export function getJointSliderRange(joint: JointInfo): JointSliderRange {
  const isPrismatic = joint.joint_type === 'prismatic';
  const positionUnit = isPrismatic ? 'm' : 'rad';
  const velocityUnit = isPrismatic ? 'm/s' : 'rad/s';
  const effortUnit = isPrismatic ? 'N' : 'N·m';

  const hasValidLimit =
    joint.joint_type !== 'continuous' &&
    joint.limit !== undefined &&
    Number.isFinite(joint.limit.lower) &&
    Number.isFinite(joint.limit.upper) &&
    joint.limit.lower < joint.limit.upper;

  if (hasValidLimit && joint.limit) {
    return {
      min: joint.limit.lower,
      max: joint.limit.upper,
      step: 0.01,
      positionUnit,
      velocityUnit,
      effortUnit,
    };
  }

  const fallback = isPrismatic ? 1 : DEFAULT_REVOLUTE_LIMIT;
  return {
    min: -fallback,
    max: fallback,
    step: 0.01,
    positionUnit,
    velocityUnit,
    effortUnit,
  };
}

export function clampToRange(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value));
}
