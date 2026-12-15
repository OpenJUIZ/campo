import { fireEvent, render, screen } from '@testing-library/react';
import { describe, expect, it, vi } from 'vitest';
import { SimulationControls } from './SimulationControls';

describe('SimulationControls', () => {
  it('renders paused status, formatted sim_time, and invokes callbacks', () => {
    const onPlay = vi.fn();
    const onPause = vi.fn();
    const onStep = vi.fn();
    const onReset = vi.fn();

    render(
      <SimulationControls
        status="paused"
        simTime={1.234}
        modelId="pendulum"
        isBusy={false}
        onPlay={onPlay}
        onPause={onPause}
        onStep={onStep}
        onReset={onReset}
      />,
    );

    expect(screen.getByTestId('sim-status')).toHaveTextContent('Paused');
    expect(screen.getByTestId('sim-time')).toHaveTextContent('1.23s');

    const playBtn = screen.getByRole('button', { name: 'Play' });
    const pauseBtn = screen.getByRole('button', { name: 'Pause' });
    const stepBtn = screen.getByRole('button', { name: 'Step' });
    const resetBtn = screen.getByRole('button', { name: 'Reset' });

    expect(playBtn).toBeEnabled();
    expect(pauseBtn).toBeDisabled();
    expect(stepBtn).toBeEnabled();
    expect(resetBtn).toBeEnabled();

    fireEvent.click(playBtn);
    fireEvent.click(stepBtn);
    fireEvent.click(resetBtn);

    expect(onPlay).toHaveBeenCalledTimes(1);
    expect(onStep).toHaveBeenCalledTimes(1);
    expect(onReset).toHaveBeenCalledTimes(1);
    expect(onPause).not.toHaveBeenCalled();
  });

  it('disables Play and enables Pause while running, and shows error message', () => {
    const onPause = vi.fn();
    render(
      <SimulationControls
        status="running"
        simTime={0.5}
        modelId="pendulum"
        isBusy={false}
        errorMessage="sim error"
        onPlay={vi.fn()}
        onPause={onPause}
        onStep={vi.fn()}
        onReset={vi.fn()}
      />,
    );

    expect(screen.getByTestId('sim-status')).toHaveTextContent('Running');
    expect(screen.getByRole('button', { name: 'Play' })).toBeDisabled();
    expect(screen.getByRole('button', { name: 'Pause' })).toBeEnabled();
    expect(screen.getByRole('alert')).toHaveTextContent('sim error');

    fireEvent.click(screen.getByRole('button', { name: 'Pause' }));
    expect(onPause).toHaveBeenCalledTimes(1);
  });
});
