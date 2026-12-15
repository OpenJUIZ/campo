import * as THREE from 'three';
import type { ObjectPose } from '../types/pose';
import type { BuiltUrdfModel } from './urdfBuilder';

// Scratch math objects reused across 60Hz frames to avoid per-frame GC allocations.
const scratchStepPos = new THREE.Vector3();
const scratchParentPos = new THREE.Vector3();
const scratchParentQuat = new THREE.Quaternion();
const scratchInvParentQuat = new THREE.Quaternion();
const scratchTargetPos = new THREE.Vector3();
const scratchTargetQuat = new THREE.Quaternion();

export function applyObjectPose(mesh: THREE.Object3D, pose: ObjectPose): void {
  mesh.position.set(pose.position[0], pose.position[1], pose.position[2]);
  mesh.quaternion.set(
    pose.rotation[0],
    pose.rotation[1],
    pose.rotation[2],
    pose.rotation[3],
  );
}

function getDepthFromRoot(node: THREE.Object3D, root: THREE.Object3D): number {
  let depth = 0;
  let current: THREE.Object3D | null = node;
  while (current && current !== root) {
    depth += 1;
    current = current.parent;
  }
  return depth;
}

/**
 * Computes `node`'s rigid transform (`position`, `quaternion`) in `root`'s local
 * coordinate frame (URDF Z-up world frame) by composing ancestor transforms up to `root`.
 */
function computeTransformRelativeToRoot(
  node: THREE.Object3D | null,
  root: THREE.Object3D,
  outPosition: THREE.Vector3,
  outQuaternion: THREE.Quaternion,
): void {
  const chain: THREE.Object3D[] = [];
  let current: THREE.Object3D | null = node;
  while (current && current !== root) {
    chain.push(current);
    current = current.parent;
  }

  outPosition.set(0, 0, 0);
  outQuaternion.identity();

  for (let i = chain.length - 1; i >= 0; i -= 1) {
    const ancestor = chain[i];
    scratchStepPos.copy(ancestor.position).applyQuaternion(outQuaternion);
    outPosition.add(scratchStepPos);
    outQuaternion.multiply(ancestor.quaternion);
  }
}

/**
 * Applies URDF Z-up world-space link poses to a hierarchical `BuiltUrdfModel`.
 *
 * `model.root` holds the single Z-up -> Y-up rotation (`rotation.x = -PI / 2`),
 * so `model.root`'s local frame equals the physics engine's URDF world frame.
 * Links are updated strictly from shallowest to deepest, converting each target
 * world pose into the link's local frame relative to its parent (`jointGroup` or
 * `root`) so nested parent/joint origins are never double-applied.
 */
export function applyUrdfLinkPoses(
  model: BuiltUrdfModel,
  poses: readonly ObjectPose[],
): void {
  if (poses.length === 0 || model.links.size === 0) {
    return;
  }

  const poseById = new Map<string, ObjectPose>();
  for (const pose of poses) {
    poseById.set(pose.id, pose);
  }

  const entries: Array<{ group: THREE.Group; pose: ObjectPose; depth: number }> = [];
  for (const [linkName, linkGroup] of model.links.entries()) {
    const pose = poseById.get(linkName);
    if (!pose) {
      continue;
    }
    entries.push({
      group: linkGroup,
      pose,
      depth: getDepthFromRoot(linkGroup, model.root),
    });
  }

  entries.sort((a, b) => a.depth - b.depth);

  for (const { group, pose } of entries) {
    scratchTargetPos.set(pose.position[0], pose.position[1], pose.position[2]);
    scratchTargetQuat.set(pose.rotation[0], pose.rotation[1], pose.rotation[2], pose.rotation[3]);
    if (scratchTargetQuat.lengthSq() > 0) {
      scratchTargetQuat.normalize();
    } else {
      scratchTargetQuat.identity();
    }

    if (!group.parent || group.parent === model.root) {
      group.position.copy(scratchTargetPos);
      group.quaternion.copy(scratchTargetQuat);
      continue;
    }

    computeTransformRelativeToRoot(
      group.parent,
      model.root,
      scratchParentPos,
      scratchParentQuat,
    );
    scratchInvParentQuat.copy(scratchParentQuat).invert();

    group.position.copy(scratchTargetPos).sub(scratchParentPos).applyQuaternion(scratchInvParentQuat);
    group.quaternion.copy(scratchInvParentQuat).multiply(scratchTargetQuat).normalize();
  }
}
