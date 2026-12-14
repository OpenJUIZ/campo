import { useCallback, useEffect, useRef, useState } from 'react';
import {
  type UploadModelOptions,
  deleteModel,
  getModelStructure,
  listModels,
  uploadModel,
} from './api/modelsApi';
import { ConnectionStatusBadge } from './components/ConnectionStatusBadge';
import { ModelPanel } from './components/ModelPanel';
import { SceneCanvas } from './components/SceneCanvas';
import type { ModelMetadata, ModelStructure } from './types/model';
import type { ConnectionStatus, PoseFrame } from './types/pose';
import { createPoseWebSocketClient, getDefaultWsUrl } from './ws/poseClient';

function toErrorMessage(err: unknown, fallback: string): string {
  if (err instanceof Error && err.message) {
    return err.message;
  }
  return fallback;
}

function App() {
  const [status, setStatus] = useState<ConnectionStatus>('connecting');
  const [latestFrame, setLatestFrame] = useState<PoseFrame | null>(null);

  const [models, setModels] = useState<ModelMetadata[]>([]);
  const [selectedModelId, setSelectedModelId] = useState<string | null>(null);
  const [selectedStructure, setSelectedStructure] = useState<ModelStructure | null>(null);
  const [isLoadingList, setIsLoadingList] = useState(false);
  const [isUploading, setIsUploading] = useState(false);
  const [deletingModelId, setDeletingModelId] = useState<string | null>(null);
  const [modelError, setModelError] = useState<string | null>(null);

  const structureRequestSeqRef = useRef(0);

  useEffect(() => {
    const client = createPoseWebSocketClient({
      url: getDefaultWsUrl(),
      onStatusChange: setStatus,
      onFrame: setLatestFrame,
    });
    return () => client.dispose();
  }, []);

  const refreshModels = useCallback(async () => {
    setIsLoadingList(true);
    try {
      const items = await listModels();
      setModels(items);
      setModelError(null);
    } catch (err: unknown) {
      setModelError(toErrorMessage(err, 'モデル一覧の取得に失敗しました'));
    } finally {
      setIsLoadingList(false);
    }
  }, []);

  useEffect(() => {
    let active = true;
    const loadInitialModels = async () => {
      setIsLoadingList(true);
      try {
        const items = await listModels();
        if (active) {
          setModels(items);
          setModelError(null);
        }
      } catch (err: unknown) {
        if (active) {
          setModelError(toErrorMessage(err, 'モデル一覧の取得に失敗しました'));
        }
      } finally {
        if (active) {
          setIsLoadingList(false);
        }
      }
    };

    void loadInitialModels();
    return () => {
      active = false;
    };
  }, []);

  const handleSelectModel = useCallback(async (modelId: string | null) => {
    const requestSeq = ++structureRequestSeqRef.current;
    setSelectedModelId(modelId);
    setModelError(null);

    if (modelId === null) {
      setSelectedStructure(null);
      return;
    }

    try {
      const structure = await getModelStructure(modelId);
      if (structureRequestSeqRef.current === requestSeq) {
        setSelectedStructure(structure);
      }
    } catch (err: unknown) {
      if (structureRequestSeqRef.current === requestSeq) {
        setSelectedStructure(null);
        setModelError(toErrorMessage(err, 'モデル構造の取得に失敗しました'));
      }
    }
  }, []);

  const handleUploadModel = useCallback(
    async (options: UploadModelOptions) => {
      setIsUploading(true);
      setModelError(null);
      try {
        const created = await uploadModel(options);
        setModels((prev) => {
          const filtered = prev.filter((item) => item.id !== created.id);
          return [...filtered, created].sort((a, b) => a.id.localeCompare(b.id));
        });
        await handleSelectModel(created.id);
      } catch (err: unknown) {
        setModelError(toErrorMessage(err, 'モデルのアップロードに失敗しました'));
      } finally {
        setIsUploading(false);
      }
    },
    [handleSelectModel],
  );

  const handleDeleteModel = useCallback(
    async (modelId: string) => {
      setDeletingModelId(modelId);
      setModelError(null);
      try {
        await deleteModel(modelId);
        setModels((prev) => prev.filter((item) => item.id !== modelId));
        if (selectedModelId === modelId) {
          structureRequestSeqRef.current += 1;
          setSelectedModelId(null);
          setSelectedStructure(null);
        }
      } catch (err: unknown) {
        setModelError(toErrorMessage(err, 'モデルの削除に失敗しました'));
      } finally {
        setDeletingModelId(null);
      }
    },
    [selectedModelId],
  );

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
      <div style={{ display: 'flex', gap: '0.75rem', flex: 1, minHeight: 0 }}>
        <ModelPanel
          models={models}
          selectedModelId={selectedModelId}
          isLoadingList={isLoadingList}
          isUploading={isUploading}
          deletingModelId={deletingModelId}
          errorMessage={modelError}
          onSelectModel={(modelId) => void handleSelectModel(modelId)}
          onUploadModel={handleUploadModel}
          onDeleteModel={handleDeleteModel}
          onRefresh={() => void refreshModels()}
        />
        <div style={{ flex: 1, minWidth: 0, minHeight: 0 }}>
          <SceneCanvas
            objects={objects}
            modelStructure={selectedStructure}
            onModelLoadError={setModelError}
          />
        </div>
      </div>
    </main>
  );
}

export default App;
