import { useCallback, useEffect, useRef, useState } from 'react';
import {
  type UploadModelOptions,
  deleteModel,
  getModelStructure,
  listModels,
  uploadModel,
} from './api/modelsApi';
import {
  type JointTarget,
  type NamedJointTarget,
  type SimState,
  getSimulationJoints,
  getSimulationState,
  loadSimulation,
  pauseSimulation,
  playSimulation,
  resetSimulation,
  setJointTarget,
  setJointTargets,
  stepSimulation,
  unloadSimulation,
} from './api/simApi';
import { ConnectionStatusBadge } from './components/ConnectionStatusBadge';
import { JointControlPanel } from './components/JointControlPanel';
import { clampToRange, getActuatedJoints, getJointSliderRange } from './components/jointUtils';
import { ModelPanel } from './components/ModelPanel';
import { SceneCanvas } from './components/SceneCanvas';
import { SimulationControls } from './components/SimulationControls';
import type { ModelMetadata, ModelStructure } from './types/model';
import type { ConnectionStatus, JointState, PoseFrame, SimStatus } from './types/pose';
import { createPoseWebSocketClient, getDefaultWsUrl } from './ws/poseClient';

function toErrorMessage(err: unknown, fallback: string): string {
  if (err instanceof Error && err.message) {
    return err.message;
  }
  return fallback;
}

function isValidSimState(value: unknown): value is SimState {
  if (typeof value !== 'object' || value === null) {
    return false;
  }
  const candidate = value as Record<string, unknown>;
  return (
    (candidate.status === 'paused' || candidate.status === 'running') &&
    typeof candidate.sim_time === 'number' &&
    Number.isFinite(candidate.sim_time)
  );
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

  const [simStatus, setSimStatus] = useState<SimStatus>('paused');
  const [simTime, setSimTime] = useState(0);
  const [simModelId, setSimModelId] = useState<string | null>(null);
  const [simJoints, setSimJoints] = useState<JointState[]>([]);
  const [jointTargets, setJointTargetsState] = useState<Record<string, JointTarget>>({});
  const [jointError, setJointError] = useState<string | null>(null);
  const [isSimBusy, setIsSimBusy] = useState(false);
  const [simError, setSimError] = useState<string | null>(null);

  const structureRequestSeqRef = useRef(0);

  const applySimState = useCallback((state: SimState) => {
    setSimStatus(state.status);
    setSimTime(state.sim_time);
    setSimModelId(state.model_id);
    if (Array.isArray(state.joints)) {
      setSimJoints(state.joints);
    }
  }, []);

  useEffect(() => {
    const client = createPoseWebSocketClient({
      url: getDefaultWsUrl(),
      onStatusChange: setStatus,
      onFrame: (frame) => {
        setLatestFrame(frame);
        if (frame.status !== undefined) {
          setSimStatus(frame.status);
        }
        if (frame.sim_time !== undefined) {
          setSimTime(frame.sim_time);
        }
        if (frame.model_id !== undefined) {
          setSimModelId(frame.model_id);
        }
        if (frame.joints !== undefined) {
          setSimJoints(frame.joints);
        }
      },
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
    const loadInitialData = async () => {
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

      try {
        const state = await getSimulationState();
        if (active && isValidSimState(state)) {
          applySimState(state);
          if (state.model_id && structureRequestSeqRef.current === 0) {
            const initialModelId = state.model_id;
            setSelectedModelId(initialModelId);
            try {
              const structure = await getModelStructure(initialModelId);
              if (active && structureRequestSeqRef.current === 0) {
                setSelectedStructure(structure);
              }
            } catch {
              // Non-fatal: model may have been removed between requests.
            }
            try {
              const jointsSnapshot = await getSimulationJoints();
              if (active && structureRequestSeqRef.current === 0 && Array.isArray(jointsSnapshot.joints)) {
                const restoredTargets: Record<string, JointTarget> = {};
                for (const joint of jointsSnapshot.joints) {
                  restoredTargets[joint.name] = joint.target;
                }
                setJointTargetsState(restoredTargets);
              }
            } catch {
              // Non-fatal: joint target restoration is best-effort.
            }
          }
        }
      } catch {
        // Ignore initial sim state fetch errors if backend simulation API is unavailable.
      }
    };

    void loadInitialData();
    return () => {
      active = false;
    };
  }, [applySimState]);

  const handleSelectModel = useCallback(
    async (modelId: string | null) => {
      const requestSeq = ++structureRequestSeqRef.current;
      setSelectedModelId(modelId);
      setModelError(null);
      setSimError(null);
      setJointError(null);
      setJointTargetsState({});

      if (modelId === null) {
        setSelectedStructure(null);
        setSimJoints([]);
        try {
          const state = await unloadSimulation();
          if (structureRequestSeqRef.current === requestSeq && isValidSimState(state)) {
            applySimState(state);
          }
        } catch {
          // Non-fatal: viewer already returned to default mode.
        }
        return;
      }

      try {
        const structure = await getModelStructure(modelId);
        if (structureRequestSeqRef.current !== requestSeq) {
          return;
        }
        setSelectedStructure(structure);
      } catch (err: unknown) {
        if (structureRequestSeqRef.current === requestSeq) {
          setSelectedStructure(null);
          setModelError(toErrorMessage(err, 'モデル構造の取得に失敗しました'));
        }
        return;
      }

      setIsSimBusy(true);
      try {
        const state = await loadSimulation({ model_id: modelId });
        if (structureRequestSeqRef.current === requestSeq && isValidSimState(state)) {
          applySimState(state);
        }
      } catch (err: unknown) {
        if (structureRequestSeqRef.current === requestSeq) {
          setSimError(toErrorMessage(err, '物理シミュレーションへのモデルロードに失敗しました'));
        }
      } finally {
        if (structureRequestSeqRef.current === requestSeq) {
          setIsSimBusy(false);
        }
      }
    },
    [applySimState],
  );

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
          setSimModelId(null);
          setSimStatus('paused');
          setSimTime(0);
          setSimJoints([]);
          setJointTargetsState({});
          setJointError(null);
        }
      } catch (err: unknown) {
        setModelError(toErrorMessage(err, 'モデルの削除に失敗しました'));
      } finally {
        setDeletingModelId(null);
      }
    },
    [selectedModelId],
  );

  const runSimAction = useCallback(
    async (action: () => Promise<SimState>, fallbackMessage: string) => {
      setIsSimBusy(true);
      setSimError(null);
      try {
        const nextState = await action();
        if (isValidSimState(nextState)) {
          applySimState(nextState);
        }
        return true;
      } catch (err: unknown) {
        setSimError(toErrorMessage(err, fallbackMessage));
        return false;
      } finally {
        setIsSimBusy(false);
      }
    },
    [applySimState],
  );

  const handlePlay = useCallback(() => {
    void runSimAction(playSimulation, 'シミュレーションの再生に失敗しました');
  }, [runSimAction]);

  const handlePause = useCallback(() => {
    void runSimAction(pauseSimulation, 'シミュレーションの一時停止に失敗しました');
  }, [runSimAction]);

  const handleStep = useCallback(() => {
    void runSimAction(() => stepSimulation({ steps: 1 }), 'ステップ実行に失敗しました');
  }, [runSimAction]);

  const handleReset = useCallback(() => {
    void (async () => {
      const succeeded = await runSimAction(
        resetSimulation,
        'シミュレーションのリセットに失敗しました',
      );
      if (succeeded) {
        setJointTargetsState({});
        setJointError(null);
      }
    })();
  }, [runSimAction]);

  const handleSetJointTarget = useCallback(
    (jointName: string, target: JointTarget) => {
      setJointError(null);
      setJointTargetsState((prev) => ({
        ...prev,
        [jointName]: target,
      }));
      void (async () => {
        try {
          const nextState = await setJointTarget(jointName, target);
          if (isValidSimState(nextState)) {
            applySimState(nextState);
          }
        } catch (err: unknown) {
          setJointError(toErrorMessage(err, `関節 ${jointName} の目標指令に失敗しました`));
        }
      })();
    },
    [applySimState],
  );

  const handleZeroAllJoints = useCallback(() => {
    const actuated = getActuatedJoints(selectedStructure);
    if (actuated.length === 0) {
      return;
    }
    const batch = actuated.map((joint) => {
      const range = getJointSliderRange(joint);
      return {
        name: joint.name,
        mode: 'position' as const,
        target: clampToRange(0, range.min, range.max),
      };
    });
    setJointError(null);
    setJointTargetsState((prev) => {
      const next = { ...prev };
      for (const entry of batch) {
        next[entry.name] = { mode: 'position', target: entry.target };
      }
      return next;
    });
    void (async () => {
      try {
        const nextState = await setJointTargets(batch);
        if (isValidSimState(nextState)) {
          applySimState(nextState);
        }
      } catch (err: unknown) {
        setJointError(toErrorMessage(err, '全関節のゼロリセットに失敗しました'));
      }
    })();
  }, [applySimState, selectedStructure]);

  const handleFreeAllJoints = useCallback(() => {
    const actuated = getActuatedJoints(selectedStructure);
    if (actuated.length === 0) {
      return;
    }
    const batch: NamedJointTarget[] = actuated.map((joint) => ({
      name: joint.name,
      mode: 'free',
    }));
    setJointError(null);
    setJointTargetsState((prev) => {
      const next = { ...prev };
      for (const entry of batch) {
        next[entry.name] = { mode: 'free' };
      }
      return next;
    });
    void (async () => {
      try {
        const nextState = await setJointTargets(batch);
        if (isValidSimState(nextState)) {
          applySimState(nextState);
        }
      } catch (err: unknown) {
        setJointError(toErrorMessage(err, '全関節の脱力に失敗しました'));
      }
    })();
  }, [applySimState, selectedStructure]);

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
      <SimulationControls
        status={simStatus}
        simTime={simTime}
        modelId={simModelId}
        isBusy={isSimBusy}
        errorMessage={simError}
        onPlay={handlePlay}
        onPause={handlePause}
        onStep={handleStep}
        onReset={handleReset}
      />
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
        <JointControlPanel
          modelStructure={selectedStructure}
          jointStates={simJoints}
          jointTargets={jointTargets}
          isDisabled={isSimBusy || simModelId === null}
          errorMessage={jointError}
          onSetJointTarget={handleSetJointTarget}
          onZeroAll={handleZeroAllJoints}
          onFreeAll={handleFreeAllJoints}
        />
      </div>
    </main>
  );
}

export default App;
