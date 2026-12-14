import { render, screen } from '@testing-library/react';
import { describe, expect, it } from 'vitest';
import { ConnectionStatusBadge } from './ConnectionStatusBadge';

describe('ConnectionStatusBadge', () => {
  it('renders connecting, connected, disconnected, and error states', () => {
    const { rerender } = render(<ConnectionStatusBadge status="connecting" />);
    expect(screen.getByTestId('connection-status')).toHaveTextContent('Connecting');

    rerender(<ConnectionStatusBadge status="connected" />);
    expect(screen.getByTestId('connection-status')).toHaveTextContent('Connected');

    rerender(<ConnectionStatusBadge status="disconnected" />);
    expect(screen.getByTestId('connection-status')).toHaveTextContent('Disconnected');

    rerender(<ConnectionStatusBadge status="error" />);
    expect(screen.getByTestId('connection-status')).toHaveTextContent('Error');
  });
});
