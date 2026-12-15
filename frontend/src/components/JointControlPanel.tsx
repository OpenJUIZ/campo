import type { JointTarget } from '../api/simApi';
import type { JointTypeInfo, ModelStructure } from '../types/model';
import type { JointState } from '../types/pose';
import { clampToRange, getActuatedJoints, getJointSliderRange } from './jointUtils';

export interface JointControlPanelProps {
  modelStructure: ModelStructure | null;
  jointStates: JointState[];
  jointTargets: Record<string, JointTarget>;
  isDisabled?: boolean;
  errorMessage?: string | null;
  onSetJointTarget: (jointName: string, target: JointTarget) => void;
  onZeroAll: () => void;
  onFreeAll: () => void;
}

function getTypeBadgeStyle(jointType: JointTypeInfo): { backgroundColor: string; color: string } {
  switch (jointType) {
    case 'revolute':
      return { backgroundColor: '#1e3a8a', color: '#bfdbfe' };
    case 'continuous':
      return { backgroundColor: '#3b0764', color: '#e9d5ff' };
    case 'prismatic':
      return { backgroundColor: '#064e3b', color: '#a7f3d0' };
    default:
      return { backgroundColor: '#374151', color: '#e5e7eb' };
  }
}

function formatTargetLabel(target: JointTarget | undefined, unit: string): string {
  if (!target || target.mode === 'free') {
    return 'Free';
  }
  if (target.mode === 'position') {
    return `${target.target.toFixed(2)} ${unit}`;
  }
  if (target.mode === 'velocity') {
    return `${target.target.toFixed(2)} ${unit}/s`;
  }
  return `${target.effort.toFixed(2)} eff`;
}

export function JointControlPanel({
  modelStructure,
  jointStates,
  jointTargets,
  isDisabled = false,
  errorMessage,
  onSetJointTarget,
  onZeroAll,
  onFreeAll,
}: JointControlPanelProps) {
  const actuatedJoints = getActuatedJoints(modelStructure);
  const stateByName = new Map(jointStates.map((item) => [item.name, item]));
  const hasActuatedJoints = actuatedJoints.length > 0;

  return (
    <aside
      aria-label="関節操作"
      data-testid="joint-control-panel"
      style={{
        width: '300px',
        minWidth: '260px',
        display: 'flex',
        flexDirection: 'column',
        gap: '0.75rem',
        padding: '0.9rem',
        backgroundColor: '#111827',
        border: '1px solid #1f2937',
        borderRadius: '0.5rem',
        overflowY: 'auto',
        boxSizing: 'border-box',
      }}
    >
      <div
        style={{
          display: 'flex',
          alignItems: 'center',
          justifyContent: 'space-between',
          gap: '0.5rem',
        }}
      >
        <h2 style={{ margin: 0, fontSize: '1rem', fontWeight: 600 }}>関節操作</h2>
        {hasActuatedJoints && (
          <span style={{ fontSize: '0.75rem', color: '#9ca3af' }}>
            {actuatedJoints.length} DoF
          </span>
        )}
      </div>

      {hasActuatedJoints && (
        <div style={{ display: 'flex', gap: '0.45rem' }}>
          <button
            type="button"
            disabled={isDisabled}
            onClick={onZeroAll}
            style={{
              flex: 1,
              padding: '0.35rem 0.5rem',
              fontSize: '0.78rem',
              fontWeight: 600,
              borderRadius: '0.35rem',
              border: '1px solid #374151',
              backgroundColor: isDisabled ? '#1f2937' : '#1e3a8a',
              color: isDisabled ? '#6b7280' : '#f9fafb',
              cursor: isDisabled ? 'not-allowed' : 'pointer',
            }}
          >
            ゼロリセット
          </button>
          <button
            type="button"
            disabled={isDisabled}
            onClick={onFreeAll}
            style={{
              flex: 1,
              padding: '0.35rem 0.5rem',
              fontSize: '0.78rem',
              fontWeight: 600,
              borderRadius: '0.35rem',
              border: '1px solid #374151',
              backgroundColor: isDisabled ? '#1f2937' : '#374151',
              color: isDisabled ? '#6b7280' : '#f9fafb',
              cursor: isDisabled ? 'not-allowed' : 'pointer',
            }}
          >
            全関節脱力
          </button>
        </div>
      )}

      {errorMessage && (
        <div
          role="alert"
          data-testid="joint-control-error"
          style={{
            padding: '0.5rem 0.65rem',
            fontSize: '0.8rem',
            borderRadius: '0.35rem',
            backgroundColor: '#450a0a',
            border: '1px solid #dc2626',
            color: '#fecaca',
            wordBreak: 'break-word',
          }}
        >
          {errorMessage}
        </div>
      )}

      {!modelStructure ? (
        <p style={{ margin: '0.25rem 0', fontSize: '0.82rem', color: '#9ca3af' }}>
          モデルを選択すると関節操作スライダーが表示されます
        </p>
      ) : !hasActuatedJoints ? (
        <p style={{ margin: '0.25rem 0', fontSize: '0.82rem', color: '#9ca3af' }}>
          可動ジョイントはありません
        </p>
      ) : (
        <ul
          style={{
            listStyle: 'none',
            margin: 0,
            padding: 0,
            display: 'flex',
            flexDirection: 'column',
            gap: '0.65rem',
          }}
        >
          {actuatedJoints.map((joint) => {
            const range = getJointSliderRange(joint);
            const liveState = stateByName.get(joint.name);
            const currentTarget = jointTargets[joint.name];
            const sliderValue =
              currentTarget?.mode === 'position'
                ? clampToRange(currentTarget.target, range.min, range.max)
                : clampToRange(0, range.min, range.max);
            const badgeStyle = getTypeBadgeStyle(joint.joint_type);
            const isFree = !currentTarget || currentTarget.mode === 'free';

            return (
              <li
                key={joint.name}
                style={{
                  display: 'flex',
                  flexDirection: 'column',
                  gap: '0.35rem',
                  padding: '0.6rem',
                  backgroundColor: '#0b1220',
                  borderRadius: '0.4rem',
                  border: '1px solid #1f2937',
                }}
              >
                <div
                  style={{
                    display: 'flex',
                    alignItems: 'center',
                    justifyContent: 'space-between',
                    gap: '0.4rem',
                  }}
                >
                  <span
                    style={{
                      fontSize: '0.84rem',
                      fontWeight: 600,
                      overflow: 'hidden',
                      textOverflow: 'ellipsis',
                      whiteSpace: 'nowrap',
                    }}
                    title={joint.name}
                  >
                    {joint.name}
                  </span>
                  <span
                    data-testid={`joint-type-${joint.name}`}
                    style={{
                      padding: '0.1rem 0.4rem',
                      borderRadius: '9999px',
                      fontSize: '0.68rem',
                      fontWeight: 600,
                      flexShrink: 0,
                      ...badgeStyle,
                    }}
                  >
                    {joint.joint_type}
                  </span>
                </div>

                <div
                  style={{
                    display: 'flex',
                    alignItems: 'center',
                    justifyContent: 'space-between',
                    fontSize: '0.75rem',
                    color: '#9ca3af',
                  }}
                >
                  <span>
                    目標:{' '}
                    <strong style={{ color: isFree ? '#9ca3af' : '#38bdf8' }}>
                      {formatTargetLabel(currentTarget, range.positionUnit)}
                    </strong>
                  </span>
                  <button
                    type="button"
                    disabled={isDisabled || isFree}
                    aria-label={`${joint.name} を脱力`}
                    onClick={() => onSetJointTarget(joint.name, { mode: 'free' })}
                    style={{
                      padding: '0.1rem 0.4rem',
                      fontSize: '0.7rem',
                      borderRadius: '0.25rem',
                      border: '1px solid #374151',
                      backgroundColor: '#1f2937',
                      color: isDisabled || isFree ? '#6b7280' : '#e5e7eb',
                      cursor: isDisabled || isFree ? 'not-allowed' : 'pointer',
                    }}
                  >
                    Free
                  </button>
                </div>

                <input
                  type="range"
                  aria-label={`${joint.name} 目標値`}
                  data-testid={`joint-slider-${joint.name}`}
                  min={range.min}
                  max={range.max}
                  step={range.step}
                  value={sliderValue}
                  disabled={isDisabled}
                  onChange={(event) => {
                    const nextValue = Number(event.target.value);
                    if (Number.isFinite(nextValue)) {
                      onSetJointTarget(joint.name, {
                        mode: 'position',
                        target: nextValue,
                      });
                    }
                  }}
                  style={{ width: '100%', accentColor: '#38bdf8' }}
                />

                <div
                  style={{
                    display: 'flex',
                    justifyContent: 'space-between',
                    fontSize: '0.68rem',
                    color: '#6b7280',
                    fontVariantNumeric: 'tabular-nums',
                  }}
                >
                  <span>
                    {range.min.toFixed(2)} {range.positionUnit}
                  </span>
                  <span>
                    {range.max.toFixed(2)} {range.positionUnit}
                  </span>
                </div>

                <div
                  data-testid={`joint-state-${joint.name}`}
                  style={{
                    display: 'grid',
                    gridTemplateColumns: 'repeat(3, minmax(0, 1fr))',
                    gap: '0.25rem',
                    paddingTop: '0.25rem',
                    borderTop: '1px solid #1f2937',
                    fontSize: '0.72rem',
                    color: '#d1d5db',
                    fontVariantNumeric: 'tabular-nums',
                  }}
                >
                  <span>
                    pos: {(liveState?.position ?? 0).toFixed(3)} {range.positionUnit}
                  </span>
                  <span>
                    vel: {(liveState?.velocity ?? 0).toFixed(3)} {range.velocityUnit}
                  </span>
                  <span>
                    eff: {(liveState?.effort ?? 0).toFixed(2)} {range.effortUnit}
                  </span>
                </div>
              </li>
            );
          })}
        </ul>
      )}
    </aside>
  );
}
