import type { SimStatus } from '../types/pose';

export interface SimulationControlsProps {
  status: SimStatus;
  simTime: number;
  modelId: string | null;
  isBusy: boolean;
  errorMessage?: string | null;
  onPlay: () => void;
  onPause: () => void;
  onStep: () => void;
  onReset: () => void;
}

const buttonStyle = (disabled: boolean, accent?: string) => ({
  padding: '0.35rem 0.65rem',
  fontSize: '0.82rem',
  fontWeight: 600,
  borderRadius: '0.35rem',
  border: '1px solid #374151',
  backgroundColor: disabled ? '#1f2937' : (accent ?? '#1f2937'),
  color: disabled ? '#6b7280' : '#f9fafb',
  cursor: disabled ? 'not-allowed' : 'pointer',
});

export function SimulationControls({
  status,
  simTime,
  modelId,
  isBusy,
  errorMessage,
  onPlay,
  onPause,
  onStep,
  onReset,
}: SimulationControlsProps) {
  const isRunning = status === 'running';

  return (
    <section
      data-testid="sim-controls"
      aria-label="シミュレーション制御"
      style={{
        display: 'flex',
        alignItems: 'center',
        flexWrap: 'wrap',
        gap: '0.5rem',
        padding: '0.45rem 0.75rem',
        backgroundColor: '#111827',
        border: '1px solid #1f2937',
        borderRadius: '0.5rem',
      }}
    >
      <div style={{ display: 'flex', alignItems: 'center', gap: '0.4rem' }}>
        <button
          type="button"
          onClick={onPlay}
          disabled={isBusy || isRunning}
          style={buttonStyle(isBusy || isRunning, '#065f46')}
        >
          Play
        </button>
        <button
          type="button"
          onClick={onPause}
          disabled={isBusy || !isRunning}
          style={buttonStyle(isBusy || !isRunning, '#92400e')}
        >
          Pause
        </button>
        <button
          type="button"
          onClick={onStep}
          disabled={isBusy}
          style={buttonStyle(isBusy, '#1e3a8a')}
        >
          Step
        </button>
        <button
          type="button"
          onClick={onReset}
          disabled={isBusy}
          style={buttonStyle(isBusy, '#374151')}
        >
          Reset
        </button>
      </div>

      <div
        style={{
          display: 'flex',
          alignItems: 'center',
          gap: '0.65rem',
          fontSize: '0.82rem',
          color: '#d1d5db',
          marginLeft: '0.25rem',
        }}
      >
        <span
          data-testid="sim-status"
          style={{
            padding: '0.15rem 0.5rem',
            borderRadius: '9999px',
            fontWeight: 600,
            backgroundColor: isRunning ? '#064e3b' : '#374151',
            color: isRunning ? '#6ee7b7' : '#e5e7eb',
          }}
        >
          {isRunning ? 'Running' : 'Paused'}
        </span>
        <span data-testid="sim-time" style={{ fontVariantNumeric: 'tabular-nums' }}>
          t = {simTime.toFixed(2)}s
        </span>
        {modelId && (
          <span style={{ color: '#9ca3af' }} data-testid="sim-model-id">
            model: {modelId}
          </span>
        )}
      </div>

      {errorMessage && (
        <span
          role="alert"
          style={{
            fontSize: '0.8rem',
            color: '#fca5a5',
            marginLeft: 'auto',
          }}
        >
          {errorMessage}
        </span>
      )}
    </section>
  );
}
