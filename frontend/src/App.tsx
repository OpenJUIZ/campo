import { useEffect, useState } from 'react';
import { ConnectionStatusBadge } from './components/ConnectionStatusBadge';
import { SceneCanvas } from './components/SceneCanvas';
import type { ConnectionStatus, PoseFrame } from './types/pose';
import { createPoseWebSocketClient, getDefaultWsUrl } from './ws/poseClient';

function App() {
  const [status, setStatus] = useState<ConnectionStatus>('connecting');
  const [latestFrame, setLatestFrame] = useState<PoseFrame | null>(null);

  useEffect(() => {
    const client = createPoseWebSocketClient({
      url: getDefaultWsUrl(),
      onStatusChange: setStatus,
      onFrame: setLatestFrame,
    });
    return () => client.dispose();
  }, []);

  const objects = latestFrame?.objects ?? [];
  const primaryObject = objects[0];

  return (
    <main
      style={{
        display: 'flex',
        flexDirection: 'column',
        gap: '0.75rem',
        height: '100vh',
        padding: '1rem',
        boxSizing: 'border-box',
        backgroundColor: '#030712',
        color: '#f9fafb',
        fontFamily: 'system-ui, -apple-system, sans-serif',
      }}
    >
      <header
        style={{
          display: 'flex',
          alignItems: 'center',
          justifyContent: 'space-between',
          flexWrap: 'wrap',
          gap: '0.75rem',
        }}
      >
        <h1 style={{ margin: 0, fontSize: '1.25rem' }}>OpenJUIZ Campo</h1>
        <div style={{ display: 'flex', alignItems: 'center', gap: '1rem' }}>
          <span data-testid="pose-telemetry" style={{ fontSize: '0.85rem', color: '#9ca3af' }}>
            {primaryObject
              ? `${primaryObject.id}: [${primaryObject.position.map((v) => v.toFixed(2)).join(', ')}]`
              : 'Waiting for pose data...'}
          </span>
          <ConnectionStatusBadge status={status} />
        </div>
      </header>
      <div style={{ flex: 1, minHeight: 0 }}>
        <SceneCanvas objects={objects} />
      </div>
    </main>
  );
}

export default App;
