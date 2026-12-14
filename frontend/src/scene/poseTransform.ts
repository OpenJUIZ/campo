import * as THREE from 'three';
import type { ObjectPose } from '../types/pose';

export function applyObjectPose(mesh: THREE.Object3D, pose: ObjectPose): void {
  mesh.position.set(pose.position[0], pose.position[1], pose.position[2]);
  mesh.quaternion.set(
    pose.rotation[0],
    pose.rotation[1],
    pose.rotation[2],
    pose.rotation[3],
  );
}
