import * as THREE from 'three';
import { describe, expect, it, vi } from 'vitest';
import type { ModelStructure } from '../types/model';
import {
  type MeshLoaderAdapter,
  buildUrdfModel,
  detectMeshFormat,
  findRootLinks,
} from './urdfBuilder';

function createBaseStructure(overrides?: Partial<ModelStructure>): ModelStructure {
  return {
    name: 'test_robot',
    links: [
      {
        name: 'base_link',
        visuals: [],
        collisions: [],
      },
    ],
    joints: [],
    materials: [],
    ...overrides,
  };
}

describe('urdfBuilder', () => {
  describe('findRootLinks', () => {
    it('identifies links that are not children of any joint', () => {
      const structure = createBaseStructure({
        links: [
          { name: 'child_link', visuals: [], collisions: [] },
          { name: 'base_link', visuals: [], collisions: [] },
          { name: 'leaf_link', visuals: [], collisions: [] },
        ],
        joints: [
          {
            name: 'joint1',
            joint_type: 'revolute',
            parent: 'base_link',
            child: 'child_link',
            origin: { xyz: [0, 0, 0.5], rpy: [0, 0, 0] },
            axis: [0, 0, 1],
          },
          {
            name: 'joint2',
            joint_type: 'fixed',
            parent: 'child_link',
            child: 'leaf_link',
            origin: { xyz: [0, 0, 0.3], rpy: [0, 0, 0] },
            axis: [0, 0, 1],
          },
        ],
      });

      const roots = findRootLinks(structure);
      expect(roots.map((link) => link.name)).toEqual(['base_link']);
    });

    it('falls back to first link when joints form a cycle', () => {
      const structure = createBaseStructure({
        links: [
          { name: 'link_a', visuals: [], collisions: [] },
          { name: 'link_b', visuals: [], collisions: [] },
        ],
        joints: [
          {
            name: 'j1',
            joint_type: 'fixed',
            parent: 'link_a',
            child: 'link_b',
            origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
            axis: [0, 0, 1],
          },
          {
            name: 'j2',
            joint_type: 'fixed',
            parent: 'link_b',
            child: 'link_a',
            origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
            axis: [0, 0, 1],
          },
        ],
      });

      const roots = findRootLinks(structure);
      expect(roots.map((link) => link.name)).toEqual(['link_a']);
    });
  });

  describe('detectMeshFormat', () => {
    it('detects supported mesh formats case-insensitively and ignores query strings', () => {
      expect(detectMeshFormat('/api/models/m1/meshes/body.STL')).toBe('stl');
      expect(detectMeshFormat('/api/models/m1/meshes/body.obj?v=1')).toBe('obj');
      expect(detectMeshFormat('/api/models/m1/meshes/arm.DAE#mesh')).toBe('dae');
      expect(detectMeshFormat('/api/models/m1/meshes/wheel.glb')).toBe('glb');
      expect(detectMeshFormat('/api/models/m1/meshes/sensor.GLTF')).toBe('gltf');
      expect(detectMeshFormat('/api/models/m1/meshes/file', 'package://pkg/part.stl')).toBe('stl');
      expect(detectMeshFormat('/api/models/m1/meshes/unknown.ply')).toBe('unknown');
    });
  });

  describe('buildUrdfModel', () => {
    it('rotates root from URDF Z-up to Three.js Y-up and builds joint xyz/rpy hierarchy', async () => {
      const structure = createBaseStructure({
        links: [
          {
            name: 'base_link',
            visuals: [
              {
                name: 'base_vis',
                origin: { xyz: [0, 0, 0.1], rpy: [0, 0, 0] },
                geometry: { type: 'box', size: [0.4, 0.3, 0.2] },
              },
            ],
            collisions: [],
          },
          {
            name: 'arm_link',
            visuals: [
              {
                origin: { xyz: [0, 0, 0.25], rpy: [0, 0, 0] },
                geometry: { type: 'box', size: [0.1, 0.1, 0.5] },
              },
            ],
            collisions: [],
          },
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
        ],
      });

      const built = buildUrdfModel(structure);
      await built.ready;

      expect(built.root.rotation.x).toBeCloseTo(-Math.PI / 2);

      const baseGroup = built.links.get('base_link');
      const jointGroup = built.joints.get('shoulder');
      const armGroup = built.links.get('arm_link');
      expect(baseGroup).toBeDefined();
      expect(jointGroup).toBeDefined();
      expect(armGroup).toBeDefined();

      expect(jointGroup?.parent).toBe(baseGroup);
      expect(armGroup?.parent).toBe(jointGroup);
      expect(jointGroup?.position.toArray()).toEqual([1, 0, 0.5]);

      // Verify URDF (1, 0, 0.5) maps to Three.js Y-up world position (1, 0.5, 0)
      built.root.updateMatrixWorld(true);
      const armWorldPos = new THREE.Vector3();
      armGroup?.getWorldPosition(armWorldPos);
      expect(armWorldPos.x).toBeCloseTo(1);
      expect(armWorldPos.y).toBeCloseTo(0.5);
      expect(armWorldPos.z).toBeCloseTo(0);

      // Verify child local +X vector rotated by yaw +90 deg in URDF becomes URDF +Y -> Three.js -Z
      const localX = new THREE.Vector3(1, 0, 0);
      const armWorldQuat = new THREE.Quaternion();
      armGroup?.getWorldQuaternion(armWorldQuat);
      localX.applyQuaternion(armWorldQuat);
      expect(localX.x).toBeCloseTo(0);
      expect(localX.y).toBeCloseTo(0);
      expect(localX.z).toBeCloseTo(-1);

      built.dispose();
    });

    it('creates Box, Cylinder, Sphere, and Capsule primitives with proper axis alignment and RGBA material', async () => {
      const structure = createBaseStructure({
        materials: [{ name: 'shared_red', rgba: [1, 0, 0, 0.5] }],
        links: [
          {
            name: 'primitives',
            visuals: [
              {
                name: 'box_vis',
                origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
                geometry: { type: 'box', size: [1, 2, 3] },
                material: { name: 'blue', rgba: [0, 0.25, 1, 1] },
              },
              {
                name: 'cyl_vis',
                origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
                geometry: { type: 'cylinder', radius: 0.2, length: 0.8 },
                material: { name: 'shared_red' },
              },
              {
                name: 'sphere_vis',
                origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
                geometry: { type: 'sphere', radius: 0.35 },
              },
              {
                name: 'capsule_vis',
                origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
                geometry: { type: 'capsule', radius: 0.15, length: 0.6 },
              },
            ],
            collisions: [],
          },
        ],
      });

      const built = buildUrdfModel(structure);
      await built.ready;

      const meshes: THREE.Mesh[] = [];
      built.root.traverse((obj) => {
        if (obj instanceof THREE.Mesh) {
          meshes.push(obj);
        }
      });

      expect(meshes).toHaveLength(4);

      const [boxMesh, cylMesh, sphereMesh, capsuleMesh] = meshes;
      expect(boxMesh.geometry).toBeInstanceOf(THREE.BoxGeometry);
      const boxMat = boxMesh.material as THREE.MeshStandardMaterial;
      expect(boxMat.color.r).toBeCloseTo(0);
      expect(boxMat.color.g).toBeCloseTo(0.25);
      expect(boxMat.color.b).toBeCloseTo(1);
      expect(boxMat.transparent).toBe(false);

      expect(cylMesh.geometry).toBeInstanceOf(THREE.CylinderGeometry);
      expect(cylMesh.rotation.x).toBeCloseTo(Math.PI / 2);
      const cylMat = cylMesh.material as THREE.MeshStandardMaterial;
      expect(cylMat.color.r).toBeCloseTo(1);
      expect(cylMat.transparent).toBe(true);
      expect(cylMat.opacity).toBeCloseTo(0.5);

      expect(sphereMesh.geometry).toBeInstanceOf(THREE.SphereGeometry);

      expect(capsuleMesh.geometry).toBeInstanceOf(THREE.CapsuleGeometry);
      expect(capsuleMesh.rotation.x).toBeCloseTo(Math.PI / 2);

      built.dispose();
    });

    it('loads meshes via adapter for supported formats and applies mesh scale', async () => {
      const loadMesh = vi.fn(
        async (
          url: string,
          _format: 'stl' | 'obj' | 'dae' | 'glb' | 'gltf',
          material: THREE.Material,
        ) => {
          const mesh = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.1, 0.1), material);
          mesh.name = `loaded:${url}`;
          return mesh;
        },
      );
      const adapter: MeshLoaderAdapter = { loadMesh };

      const structure = createBaseStructure({
        links: [
          {
            name: 'mesh_link',
            visuals: [
              {
                origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
                geometry: {
                  type: 'mesh',
                  filename: 'package://bot/meshes/a.stl',
                  url: '/api/models/m1/meshes/a.stl',
                  scale: [2, 3, 4],
                },
              },
              {
                origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
                geometry: {
                  type: 'mesh',
                  filename: 'b.obj',
                  url: '/api/models/m1/meshes/b.obj',
                },
              },
              {
                origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
                geometry: {
                  type: 'mesh',
                  filename: 'c.dae',
                  url: '/api/models/m1/meshes/c.dae',
                },
              },
              {
                origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
                geometry: {
                  type: 'mesh',
                  filename: 'd.glb',
                  url: '/api/models/m1/meshes/d.glb',
                },
              },
            ],
            collisions: [],
          },
        ],
      });

      const built = buildUrdfModel(structure, { meshLoader: adapter });
      await built.ready;

      expect(loadMesh).toHaveBeenCalledTimes(4);
      expect(loadMesh.mock.calls[0][0]).toBe('/api/models/m1/meshes/a.stl');
      expect(loadMesh.mock.calls[0][1]).toBe('stl');
      expect(loadMesh.mock.calls[1][1]).toBe('obj');
      expect(loadMesh.mock.calls[2][1]).toBe('dae');
      expect(loadMesh.mock.calls[3][1]).toBe('glb');

      const loadedStl = built.root.getObjectByName('loaded:/api/models/m1/meshes/a.stl');
      expect(loadedStl).toBeDefined();
      expect(loadedStl?.parent?.scale.toArray()).toEqual([2, 3, 4]);

      built.dispose();
    });

    it('creates fallback placeholder and invokes onMeshError when format is unsupported or load fails', async () => {
      const onMeshError = vi.fn();
      const adapter: MeshLoaderAdapter = {
        loadMesh: vi.fn().mockRejectedValue(new Error('network error')),
      };

      const structure = createBaseStructure({
        links: [
          {
            name: 'error_link',
            visuals: [
              {
                origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
                geometry: {
                  type: 'mesh',
                  filename: 'broken.stl',
                  url: '/api/models/m1/meshes/broken.stl',
                },
              },
              {
                origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
                geometry: {
                  type: 'mesh',
                  filename: 'unsupported.ply',
                  url: '/api/models/m1/meshes/unsupported.ply',
                },
              },
            ],
            collisions: [],
          },
        ],
      });

      const built = buildUrdfModel(structure, { meshLoader: adapter, onMeshError });
      await built.ready;

      expect(onMeshError).toHaveBeenCalledTimes(2);

      const fallbacks: THREE.Object3D[] = [];
      built.root.traverse((obj) => {
        if (obj.userData.isFallback === true) {
          fallbacks.push(obj);
        }
      });
      expect(fallbacks).toHaveLength(2);

      built.dispose();
    });

    it('does not attach late-resolving mesh after dispose is called', async () => {
      let resolveLoad!: (obj: THREE.Object3D) => void;
      const deferredMesh = new THREE.Mesh(
        new THREE.BoxGeometry(0.1, 0.1, 0.1),
        new THREE.MeshStandardMaterial(),
      );
      deferredMesh.name = 'late_mesh';
      const disposeGeomSpy = vi.spyOn(deferredMesh.geometry, 'dispose');

      const adapter: MeshLoaderAdapter = {
        loadMesh: vi.fn(
          () =>
            new Promise<THREE.Object3D>((resolve) => {
              resolveLoad = resolve;
            }),
        ),
      };

      const structure = createBaseStructure({
        links: [
          {
            name: 'async_link',
            visuals: [
              {
                origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
                geometry: {
                  type: 'mesh',
                  filename: 'slow.stl',
                  url: '/api/models/m1/meshes/slow.stl',
                },
              },
            ],
            collisions: [],
          },
        ],
      });

      const built = buildUrdfModel(structure, { meshLoader: adapter });
      built.dispose();

      resolveLoad(deferredMesh);
      await built.ready;

      expect(built.root.getObjectByName('late_mesh')).toBeUndefined();
      expect(disposeGeomSpy).toHaveBeenCalled();
    });
  });
});
