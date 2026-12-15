import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import type { ModelStructure } from '../types/model';
import type { ObjectPose } from '../types/pose';
import { applyUrdfLinkPoses } from './poseTransform';
import { buildUrdfModel } from './urdfBuilder';

const URDF_TO_THREE_QUAT = new THREE.Quaternion().setFromAxisAngle(
  new THREE.Vector3(1, 0, 0),
  -Math.PI / 2,
);

function urdfPosToThree(pos: [number, number, number]): THREE.Vector3 {
  return new THREE.Vector3(pos[0], pos[1], pos[2]).applyQuaternion(URDF_TO_THREE_QUAT);
}

function urdfQuatToThree(quat: [number, number, number, number]): THREE.Quaternion {
  return URDF_TO_THREE_QUAT.clone().multiply(
    new THREE.Quaternion(quat[0], quat[1], quat[2], quat[3]),
  );
}

function expectQuatEqualUpToSign(actual: THREE.Quaternion, expected: THREE.Quaternion): void {
  const dot = Math.abs(actual.dot(expected));
  expect(dot).toBeCloseTo(1, 5);
}

function createThreeLinkChain(): ModelStructure {
  return {
    name: 'three_link_arm',
    links: [
      { name: 'base_link', visuals: [], collisions: [] },
      { name: 'arm_link', visuals: [], collisions: [] },
      { name: 'forearm_link', visuals: [], collisions: [] },
    ],
    joints: [
      {
        name: 'shoulder',
        joint_type: 'revolute',
        parent: 'base_link',
        child: 'arm_link',
        origin: { xyz: [1, 0, 0.5], rpy: [0, 0, Math.PI / 2] },
        axis: [0, 0, 1],
      },
      {
        name: 'elbow',
        joint_type: 'revolute',
        parent: 'arm_link',
        child: 'forearm_link',
        origin: { xyz: [0.5, 0, 0.2], rpy: [0, Math.PI / 4, 0] },
        axis: [0, 1, 0],
      },
    ],
    materials: [],
  };
}

describe('applyUrdfLinkPoses', () => {
  it('maps URDF Z-up world poses to Three.js Y-up without double-transforming child hierarchy', () => {
    const built = buildUrdfModel(createThreeLinkChain());

    // Arbitrary world poses in URDF Z-up space:
    // base_link moved to (0.2, -0.3, 1.0) and rotated by yaw 45 deg
    const qBase = new THREE.Quaternion().setFromAxisAngle(
      new THREE.Vector3(0, 0, 1),
      Math.PI / 4,
    );
    // arm_link rotated to pitch 30 deg + yaw 120 deg at (1.1, 0.4, 1.5)
    const qArm = new THREE.Quaternion().setFromEuler(
      new THREE.Euler(0, Math.PI / 6, (2 * Math.PI) / 3, 'ZYX'),
    );
    // forearm_link at (1.8, -0.2, 2.1) with arbitrary roll/pitch/yaw
    const qForearm = new THREE.Quaternion().setFromEuler(
      new THREE.Euler(0.3, -0.4, 0.9, 'ZYX'),
    );

    // Intentionally pass poses in child-before-parent order to ensure parent-first ordering works.
    const poses: ObjectPose[] = [
      {
        id: 'forearm_link',
        position: [1.8, -0.2, 2.1],
        rotation: [qForearm.x, qForearm.y, qForearm.z, qForearm.w],
      },
      {
        id: 'arm_link',
        position: [1.1, 0.4, 1.5],
        rotation: [qArm.x, qArm.y, qArm.z, qArm.w],
      },
      {
        id: 'base_link',
        position: [0.2, -0.3, 1.0],
        rotation: [qBase.x, qBase.y, qBase.z, qBase.w],
      },
    ];

    applyUrdfLinkPoses(built, poses);
    built.root.updateMatrixWorld(true);

    for (const pose of poses) {
      const linkGroup = built.links.get(pose.id);
      expect(linkGroup).toBeDefined();

      const worldPos = new THREE.Vector3();
      const worldQuat = new THREE.Quaternion();
      linkGroup!.getWorldPosition(worldPos);
      linkGroup!.getWorldQuaternion(worldQuat);

      const expectedPos = urdfPosToThree(pose.position);
      const expectedQuat = urdfQuatToThree(pose.rotation);

      expect(worldPos.x).toBeCloseTo(expectedPos.x, 5);
      expect(worldPos.y).toBeCloseTo(expectedPos.y, 5);
      expect(worldPos.z).toBeCloseTo(expectedPos.z, 5);
      expectQuatEqualUpToSign(worldQuat, expectedQuat);
    }

    built.dispose();
  });

  it('restores exact zero-joint kinematic world poses when initial poses are applied after motion', () => {
    const built = buildUrdfModel(createThreeLinkChain());
    built.root.updateMatrixWorld(true);

    // Record initial kinematic world positions from buildUrdfModel
    const initArmPos = new THREE.Vector3();
    built.links.get('arm_link')!.getWorldPosition(initArmPos);

    // Move arm to displaced pose
    applyUrdfLinkPoses(built, [
      { id: 'base_link', position: [0, 0, 0], rotation: [0, 0, 0, 1] },
      { id: 'arm_link', position: [2, 3, 4], rotation: [0, 0, 0, 1] },
    ]);
    built.root.updateMatrixWorld(true);
    const movedPos = new THREE.Vector3();
    built.links.get('arm_link')!.getWorldPosition(movedPos);
    expect(movedPos.y).toBeCloseTo(4, 5);

    // Re-apply initial URDF world poses (shoulder origin = [1, 0, 0.5], yaw = pi/2)
    const qYaw90 = new THREE.Quaternion().setFromAxisAngle(
      new THREE.Vector3(0, 0, 1),
      Math.PI / 2,
    );
    applyUrdfLinkPoses(built, [
      { id: 'base_link', position: [0, 0, 0], rotation: [0, 0, 0, 1] },
      {
        id: 'arm_link',
        position: [1, 0, 0.5],
        rotation: [qYaw90.x, qYaw90.y, qYaw90.z, qYaw90.w],
      },
    ]);
    built.root.updateMatrixWorld(true);

    const restoredPos = new THREE.Vector3();
    built.links.get('arm_link')!.getWorldPosition(restoredPos);
    expect(restoredPos.x).toBeCloseTo(initArmPos.x, 5);
    expect(restoredPos.y).toBeCloseTo(initArmPos.y, 5);
    expect(restoredPos.z).toBeCloseTo(initArmPos.z, 5);

    built.dispose();
  });
});
