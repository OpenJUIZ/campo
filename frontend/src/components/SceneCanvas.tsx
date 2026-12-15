import { useEffect, useRef } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { applyObjectPose, applyUrdfLinkPoses } from '../scene/poseTransform';
import { type BuiltUrdfModel, buildUrdfModel } from '../scene/urdfBuilder';
import type { ModelStructure } from '../types/model';
import type { ObjectPose } from '../types/pose';

export interface SceneCanvasProps {
  objects: ObjectPose[];
  modelStructure?: ModelStructure | null;
  onModelLoadError?: (message: string) => void;
}

export function SceneCanvas({
  objects,
  modelStructure = null,
  onModelLoadError,
}: SceneCanvasProps) {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const objectsRef = useRef<ObjectPose[]>(objects);
  const sceneRef = useRef<THREE.Scene | null>(null);
  const dummyGroupRef = useRef<THREE.Group | null>(null);
  const activeModelRef = useRef<BuiltUrdfModel | null>(null);
  const onModelLoadErrorRef = useRef<SceneCanvasProps['onModelLoadError']>(onModelLoadError);

  useEffect(() => {
    objectsRef.current = objects;
  }, [objects]);

  useEffect(() => {
    onModelLoadErrorRef.current = onModelLoadError;
  }, [onModelLoadError]);

  useEffect(() => {
    const container = containerRef.current;
    if (!container) {
      return;
    }

    let renderer: THREE.WebGLRenderer;
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true });
    } catch {
      // WebGL is not available in headless test environments such as jsdom.
      return;
    }

    const width = container.clientWidth || 800;
    const height = container.clientHeight || 600;
    renderer.setSize(width, height);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    container.appendChild(renderer.domElement);

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x111827);
    sceneRef.current = scene;

    const camera = new THREE.PerspectiveCamera(60, width / height, 0.05, 200);
    camera.position.set(2.5, 2.0, 2.5);
    camera.lookAt(0, 0.3, 0);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.target.set(0, 0.3, 0);
    controls.enableDamping = true;

    const ambientLight = new THREE.AmbientLight(0xffffff, 0.7);
    scene.add(ambientLight);

    const directionalLight = new THREE.DirectionalLight(0xffffff, 1.0);
    directionalLight.position.set(4, 6, 3);
    scene.add(directionalLight);

    const grid = new THREE.GridHelper(10, 10, 0x6b7280, 0x374151);
    scene.add(grid);

    const axes = new THREE.AxesHelper(1);
    scene.add(axes);

    const dummyGroup = new THREE.Group();
    dummyGroup.name = 'dummy_objects';
    scene.add(dummyGroup);
    dummyGroupRef.current = dummyGroup;

    const boxGeometry = new THREE.BoxGeometry(0.4, 0.4, 0.4);
    const boxMaterial = new THREE.MeshStandardMaterial({
      color: 0x38bdf8,
      roughness: 0.4,
      metalness: 0.1,
    });
    const dummyBox = new THREE.Mesh(boxGeometry, boxMaterial);
    dummyBox.position.set(0, 0.2, 0);
    dummyGroup.add(dummyBox);

    const meshById = new Map<string, THREE.Mesh>([['dummy_box', dummyBox]]);

    const handleResize = () => {
      const nextWidth = container.clientWidth || 800;
      const nextHeight = container.clientHeight || 600;
      camera.aspect = nextWidth / nextHeight;
      camera.updateProjectionMatrix();
      renderer.setSize(nextWidth, nextHeight);
    };
    window.addEventListener('resize', handleResize);

    const resizeObserver =
      typeof ResizeObserver !== 'undefined' ? new ResizeObserver(handleResize) : null;
    resizeObserver?.observe(container);

    let animationFrameId = 0;
    const renderLoop = () => {
      const activeModel = activeModelRef.current;
      if (activeModel) {
        applyUrdfLinkPoses(activeModel, objectsRef.current);
      } else {
        for (const pose of objectsRef.current) {
          let mesh = meshById.get(pose.id);
          if (!mesh) {
            mesh = new THREE.Mesh(boxGeometry, boxMaterial);
            meshById.set(pose.id, mesh);
            dummyGroup.add(mesh);
          }
          applyObjectPose(mesh, pose);
        }
      }

      controls.update();
      renderer.render(scene, camera);
      animationFrameId = window.requestAnimationFrame(renderLoop);
    };
    animationFrameId = window.requestAnimationFrame(renderLoop);

    return () => {
      window.cancelAnimationFrame(animationFrameId);
      window.removeEventListener('resize', handleResize);
      resizeObserver?.disconnect();
      if (activeModelRef.current) {
        scene.remove(activeModelRef.current.root);
        activeModelRef.current.dispose();
        activeModelRef.current = null;
      }
      sceneRef.current = null;
      dummyGroupRef.current = null;
      controls.dispose();
      boxGeometry.dispose();
      boxMaterial.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
    };
  }, []);

  useEffect(() => {
    const scene = sceneRef.current;
    const dummyGroup = dummyGroupRef.current;
    if (!scene) {
      return;
    }

    if (activeModelRef.current) {
      scene.remove(activeModelRef.current.root);
      activeModelRef.current.dispose();
      activeModelRef.current = null;
    }

    if (!modelStructure) {
      if (dummyGroup) {
        dummyGroup.visible = true;
      }
      return;
    }

    if (dummyGroup) {
      dummyGroup.visible = false;
    }

    const built = buildUrdfModel(modelStructure, {
      onMeshError: (url, error) => {
        onModelLoadErrorRef.current?.(`メッシュの読み込みに失敗しました (${url}): ${error.message}`);
      },
    });
    activeModelRef.current = built;
    scene.add(built.root);

    return () => {
      scene.remove(built.root);
      built.dispose();
      if (activeModelRef.current === built) {
        activeModelRef.current = null;
      }
    };
  }, [modelStructure]);

  return (
    <div
      ref={containerRef}
      data-testid="scene-canvas"
      data-active-model={modelStructure?.name ?? ''}
      style={{
        width: '100%',
        height: '100%',
        minHeight: '480px',
        backgroundColor: '#111827',
        borderRadius: '0.5rem',
        overflow: 'hidden',
      }}
    />
  );
}
