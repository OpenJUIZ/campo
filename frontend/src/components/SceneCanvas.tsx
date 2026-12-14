import { useEffect, useRef } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { applyObjectPose } from '../scene/poseTransform';
import type { ObjectPose } from '../types/pose';

export interface SceneCanvasProps {
  objects: ObjectPose[];
}

export function SceneCanvas({ objects }: SceneCanvasProps) {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const objectsRef = useRef<ObjectPose[]>(objects);

  useEffect(() => {
    objectsRef.current = objects;
  }, [objects]);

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

    const camera = new THREE.PerspectiveCamera(60, width / height, 0.1, 100);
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

    const boxGeometry = new THREE.BoxGeometry(0.4, 0.4, 0.4);
    const boxMaterial = new THREE.MeshStandardMaterial({
      color: 0x38bdf8,
      roughness: 0.4,
      metalness: 0.1,
    });
    const dummyBox = new THREE.Mesh(boxGeometry, boxMaterial);
    dummyBox.position.set(0, 0.2, 0);
    scene.add(dummyBox);

    const meshById = new Map<string, THREE.Mesh>([['dummy_box', dummyBox]]);

    const handleResize = () => {
      const nextWidth = container.clientWidth || 800;
      const nextHeight = container.clientHeight || 600;
      camera.aspect = nextWidth / nextHeight;
      camera.updateProjectionMatrix();
      renderer.setSize(nextWidth, nextHeight);
    };
    window.addEventListener('resize', handleResize);

    let animationFrameId = 0;
    const renderLoop = () => {
      for (const pose of objectsRef.current) {
        let mesh = meshById.get(pose.id);
        if (!mesh) {
          mesh = new THREE.Mesh(boxGeometry, boxMaterial);
          meshById.set(pose.id, mesh);
          scene.add(mesh);
        }
        applyObjectPose(mesh, pose);
      }

      controls.update();
      renderer.render(scene, camera);
      animationFrameId = window.requestAnimationFrame(renderLoop);
    };
    animationFrameId = window.requestAnimationFrame(renderLoop);

    return () => {
      window.cancelAnimationFrame(animationFrameId);
      window.removeEventListener('resize', handleResize);
      controls.dispose();
      boxGeometry.dispose();
      boxMaterial.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
    };
  }, []);

  return (
    <div
      ref={containerRef}
      data-testid="scene-canvas"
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
