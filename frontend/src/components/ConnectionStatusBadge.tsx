import type { ConnectionStatus } from '../types/pose';

const STATUS_LABELS: Record<ConnectionStatus, string> = {
  connecting: 'Connecting',
  connected: 'Connected',
  disconnected: 'Disconnected',
  error: 'Error',
};

const STATUS_COLORS: Record<ConnectionStatus, string> = {
  connecting: '#d97706',
  connected: '#16a34a',
  disconnected: '#6b7280',
  error: '#dc2626',
};

export interface ConnectionStatusBadgeProps {
  status: ConnectionStatus;
}

export function ConnectionStatusBadge({ status }: ConnectionStatusBadgeProps) {
  return (
    <span
      data-testid="connection-status"
      role="status"
      style={{
        display: 'inline-flex',
        alignItems: 'center',
        gap: '0.4rem',
        padding: '0.25rem 0.65rem',
        borderRadius: '9999px',
        fontSize: '0.85rem',
        fontWeight: 600,
        backgroundColor: '#1f2937',
        color: '#f9fafb',
        border: `1px solid ${STATUS_COLORS[status]}`,
      }}
    >
      <span
        aria-hidden="true"
        style={{
          width: '0.55rem',
          height: '0.55rem',
          borderRadius: '50%',
          backgroundColor: STATUS_COLORS[status],
        }}
      />
      {STATUS_LABELS[status]}
    </span>
  );
}
