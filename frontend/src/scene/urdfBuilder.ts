import * as THREE from 'three';
import type {
  JointInfo,
  LinkInfo,
  MaterialInfo,
  ModelStructure,
  OriginInfo,
  VisualInfo,
} from '../types/model';

export type SupportedMeshFormat = 'stl' | 'obj' | 'dae' | 'glb' | 'gltf';
export type MeshFormat = SupportedMeshFormat | 'unknown';

export interface MeshLoaderAdapter {
  loadMesh(
    url: string,
    format: SupportedMeshFormat,
    material: THREE.Material,
  ): Promise<THREE.Object3D>;
}

export interface BuildUrdfOptions {
  meshLoader?: MeshLoaderAdapter;
  onMeshError?: (url: string, error: Error) => void;
}

export interface BuiltUrdfModel {
  root: THREE.Group;
  links: Map<string, THREE.Group>;
  joints: Map<string, THREE.Group>;
  ready: Promise<void>;
  dispose: () => void;
}

const DEFAULT_MATERIAL_COLOR = 0x94a3b8;
const FALLBACK_MATERIAL_COLOR = 0xf59e0b;

export function findRootLinks(structure: ModelStructure): LinkInfo[] {
  const childNames = new Set(structure.joints.map((joint) => joint.child));
  const roots = structure.links.filter((link) => !childNames.has(link.name));
  if (roots.length === 0 && structure.links.length > 0) {
    return [structure.links[0]];
  }
  return roots;
}

function extractExtension(pathLike: string): string {
  const withoutQueryOrHash = pathLike.split(/[?#]/, 1)[0] ?? '';
  const lastDot = withoutQueryOrHash.lastIndexOf('.');
  if (lastDot < 0) {
    return '';
  }
  return withoutQueryOrHash.slice(lastDot + 1).toLowerCase();
}

function toMeshFormat(ext: string): MeshFormat {
  switch (ext) {
    case 'stl':
    case 'obj':
    case 'dae':
    case 'glb':
    case 'gltf':
      return ext;
    default:
      return 'unknown';
  }
}

export function detectMeshFormat(url: string, filename?: string): MeshFormat {
  const fromUrl = toMeshFormat(extractExtension(url));
  if (fromUrl !== 'unknown') {
    return fromUrl;
  }
  if (filename) {
    return toMeshFormat(extractExtension(filename));
  }
  return 'unknown';
}

export function applyUrdfOrigin(target: THREE.Object3D, origin: OriginInfo): void {
  const [x, y, z] = origin.xyz;
  const [roll, pitch, yaw] = origin.rpy;
  target.position.set(x, y, z);
  // URDF rpy is fixed-axis X (roll), Y (pitch), Z (yaw) = intrinsic ZYX.
  target.rotation.set(roll, pitch, yaw, 'ZYX');
}

export function createUrdfMaterial(
  material?: MaterialInfo,
  materialLookup?: Map<string, MaterialInfo>,
): THREE.MeshStandardMaterial {
  const fallback =
    material?.name && materialLookup ? materialLookup.get(material.name) : undefined;
  const rgba = material?.rgba ?? fallback?.rgba;

  if (rgba) {
    const [r, g, b, a] = rgba;
    const clampedAlpha = Math.max(0, Math.min(1, a));
    return new THREE.MeshStandardMaterial({
      color: new THREE.Color(r, g, b),
      roughness: 0.5,
      metalness: 0.1,
      transparent: clampedAlpha < 1,
      opacity: clampedAlpha,
    });
  }

  return new THREE.MeshStandardMaterial({
    color: DEFAULT_MATERIAL_COLOR,
    roughness: 0.5,
    metalness: 0.1,
  });
}

function createFallbackMesh(reason: string): THREE.Mesh {
  const geometry = new THREE.BoxGeometry(0.12, 0.12, 0.12);
  const material = new THREE.MeshStandardMaterial({
    color: FALLBACK_MATERIAL_COLOR,
    wireframe: true,
    transparent: true,
    opacity: 0.85,
  });
  const mesh = new THREE.Mesh(geometry, material);
  mesh.name = 'mesh_fallback';
  mesh.userData = { isFallback: true, reason };
  return mesh;
}

export function createDefaultMeshLoaderAdapter(): MeshLoaderAdapter {
  return {
    async loadMesh(
      url: string,
      format: SupportedMeshFormat,
      material: THREE.Material,
    ): Promise<THREE.Object3D> {
      switch (format) {
        case 'stl': {
          const { STLLoader } = await import('three/examples/jsm/loaders/STLLoader.js');
          const geometry = await new STLLoader().loadAsync(url);
          geometry.computeVertexNormals();
          return new THREE.Mesh(geometry, material);
        }
        case 'obj': {
          const { OBJLoader } = await import('three/examples/jsm/loaders/OBJLoader.js');
          const group = await new OBJLoader().loadAsync(url);
          group.traverse((child) => {
            if (child instanceof THREE.Mesh && !child.material) {
              child.material = material;
            }
          });
          return group;
        }
        case 'dae': {
          const { ColladaLoader } = await import('three/examples/jsm/loaders/ColladaLoader.js');
          const collada = await new ColladaLoader().loadAsync(url);
          if (!collada) {
            throw new Error(`Empty Collada document: ${url}`);
          }
          return collada.scene;
        }
        case 'glb':
        case 'gltf': {
          const { GLTFLoader } = await import('three/examples/jsm/loaders/GLTFLoader.js');
          const gltf = await new GLTFLoader().loadAsync(url);
          return gltf.scene;
        }
      }
    },
  };
}

function disposeMaterial(material: THREE.Material): void {
  const candidate = material as THREE.MeshStandardMaterial;
  candidate.map?.dispose();
  candidate.normalMap?.dispose();
  candidate.roughnessMap?.dispose();
  candidate.metalnessMap?.dispose();
  candidate.emissiveMap?.dispose();
  material.dispose();
}

export function disposeObject3D(object: THREE.Object3D): void {
  const geometries = new Set<THREE.BufferGeometry>();
  const materials = new Set<THREE.Material>();

  object.traverse((node) => {
    if (node instanceof THREE.Mesh) {
      if (node.geometry) {
        geometries.add(node.geometry);
      }
      if (Array.isArray(node.material)) {
        for (const mat of node.material) {
          materials.add(mat);
        }
      } else if (node.material) {
        materials.add(node.material);
      }
    }
  });

  for (const geometry of geometries) {
    geometry.dispose();
  }
  for (const material of materials) {
    disposeMaterial(material);
  }
}

export function buildUrdfModel(
  structure: ModelStructure,
  options: BuildUrdfOptions = {},
): BuiltUrdfModel {
  const meshLoader = options.meshLoader ?? createDefaultMeshLoaderAdapter();
  const onMeshError = options.onMeshError;

  const root = new THREE.Group();
  root.name = structure.name || 'urdf_model';
  root.userData = { urdfType: 'robot', modelName: structure.name };
  // Rotate from URDF right-handed Z-up into Three.js right-handed Y-up.
  root.rotation.x = -Math.PI / 2;

  const materialLookup = new Map<string, MaterialInfo>();
  for (const mat of structure.materials ?? []) {
    if (mat.name) {
      materialLookup.set(mat.name, mat);
    }
  }

  const linkByName = new Map<string, LinkInfo>();
  for (const link of structure.links) {
    linkByName.set(link.name, link);
  }

  const jointsByParent = new Map<string, JointInfo[]>();
  for (const joint of structure.joints) {
    const list = jointsByParent.get(joint.parent) ?? [];
    list.push(joint);
    jointsByParent.set(joint.parent, list);
  }

  const linksMap = new Map<string, THREE.Group>();
  const jointsMap = new Map<string, THREE.Group>();
  const pendingLoads: Promise<void>[] = [];
  let disposed = false;

  const attachVisual = (linkGroup: THREE.Group, visual: VisualInfo) => {
    const visualGroup = new THREE.Group();
    visualGroup.name = visual.name ?? '';
    visualGroup.userData = { urdfType: 'visual' };
    applyUrdfOrigin(visualGroup, visual.origin);

    const material = createUrdfMaterial(visual.material, materialLookup);
    const geom = visual.geometry;

    switch (geom.type) {
      case 'box': {
        const [sx, sy, sz] = geom.size;
        const mesh = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), material);
        visualGroup.add(mesh);
        break;
      }
      case 'cylinder': {
        const mesh = new THREE.Mesh(
          new THREE.CylinderGeometry(geom.radius, geom.radius, geom.length, 24),
          material,
        );
        // Three.js CylinderGeometry is Y-aligned, whereas URDF cylinders are Z-aligned.
        mesh.rotation.x = Math.PI / 2;
        visualGroup.add(mesh);
        break;
      }
      case 'capsule': {
        const mesh = new THREE.Mesh(
          new THREE.CapsuleGeometry(geom.radius, geom.length, 8, 16),
          material,
        );
        // Three.js CapsuleGeometry is Y-aligned, whereas URDF capsules are Z-aligned.
        mesh.rotation.x = Math.PI / 2;
        visualGroup.add(mesh);
        break;
      }
      case 'sphere': {
        const mesh = new THREE.Mesh(new THREE.SphereGeometry(geom.radius, 24, 16), material);
        visualGroup.add(mesh);
        break;
      }
      case 'mesh': {
        const meshHolder = new THREE.Group();
        meshHolder.name = geom.filename;
        if (geom.scale) {
          meshHolder.scale.set(geom.scale[0], geom.scale[1], geom.scale[2]);
        }
        visualGroup.add(meshHolder);

        const format = detectMeshFormat(geom.url, geom.filename);
        if (format === 'unknown') {
          material.dispose();
          const err = new Error(`Unsupported mesh format: ${geom.filename}`);
          meshHolder.add(createFallbackMesh(err.message));
          onMeshError?.(geom.url, err);
          break;
        }

        const task = meshLoader
          .loadMesh(geom.url, format, material)
          .then((loadedObject) => {
            if (disposed) {
              disposeObject3D(loadedObject);
              material.dispose();
              return;
            }
            meshHolder.add(loadedObject);
          })
          .catch((reason: unknown) => {
            material.dispose();
            const err =
              reason instanceof Error ? reason : new Error(`Failed to load mesh: ${String(reason)}`);
            if (disposed) {
              return;
            }
            meshHolder.add(createFallbackMesh(err.message));
            onMeshError?.(geom.url, err);
          });
        pendingLoads.push(task);
        break;
      }
    }

    linkGroup.add(visualGroup);
  };

  const visited = new Set<string>();

  const buildLinkSubtree = (link: LinkInfo): THREE.Group => {
    const linkGroup = new THREE.Group();
    linkGroup.name = link.name;
    linkGroup.userData = { urdfType: 'link', linkName: link.name };
    linksMap.set(link.name, linkGroup);
    visited.add(link.name);

    for (const visual of link.visuals) {
      attachVisual(linkGroup, visual);
    }

    const childJoints = jointsByParent.get(link.name) ?? [];
    for (const joint of childJoints) {
      const jointGroup = new THREE.Group();
      jointGroup.name = joint.name;
      jointGroup.userData = {
        urdfType: 'joint',
        jointName: joint.name,
        jointType: joint.joint_type,
      };
      applyUrdfOrigin(jointGroup, joint.origin);
      jointsMap.set(joint.name, jointGroup);
      linkGroup.add(jointGroup);

      const childLink = linkByName.get(joint.child);
      if (childLink && !visited.has(childLink.name)) {
        jointGroup.add(buildLinkSubtree(childLink));
      }
    }

    return linkGroup;
  };

  const rootLinks = findRootLinks(structure);
  for (const rootLink of rootLinks) {
    if (!visited.has(rootLink.name)) {
      root.add(buildLinkSubtree(rootLink));
    }
  }

  // Attach any disconnected links that were not reachable from rootLinks.
  for (const link of structure.links) {
    if (!visited.has(link.name)) {
      root.add(buildLinkSubtree(link));
    }
  }

  const ready = Promise.all(pendingLoads).then(() => undefined);

  const dispose = () => {
    if (disposed) {
      return;
    }
    disposed = true;
    disposeObject3D(root);
    root.clear();
  };

  return {
    root,
    links: linksMap,
    joints: jointsMap,
    ready,
    dispose,
  };
}
