import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { applyObjectPose } from '../scene/poseTransform';

describe('applyObjectPose', () => {
  it('updates Object3D position and quaternion from ObjectPose', () => {
    const obj = new THREE.Object3D();
    applyObjectPose(obj, {
      id: 'dummy_box',
      position: [0.5, 0.7, -0.25],
      rotation: [0, 0.382683, 0, 0.923879],
    });

    expect(obj.position.x).toBeCloseTo(0.5);
    expect(obj.position.y).toBeCloseTo(0.7);
    expect(obj.position.z).toBeCloseTo(-0.25);

    expect(obj.quaternion.x).toBeCloseTo(0);
    expect(obj.quaternion.y).toBeCloseTo(0.382683);
    expect(obj.quaternion.z).toBeCloseTo(0);
    expect(obj.quaternion.w).toBeCloseTo(0.923879);
  });
});
