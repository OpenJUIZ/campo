import { fireEvent, render, screen } from '@testing-library/react';
import { describe, expect, it, vi } from 'vitest';
import type { ModelStructure } from '../types/model';
import { JointControlPanel } from './JointControlPanel';

const sampleStructure: ModelStructure = {
  name: 'test_arm',
  links: [
    { name: 'base_link', visuals: [], collisions: [] },
    { name: 'upper_arm', visuals: [], collisions: [] },
    { name: 'wheel_link', visuals: [], collisions: [] },
    { name: 'slider_link', visuals: [], collisions: [] },
    { name: 'sensor_link', visuals: [], collisions: [] },
  ],
  joints: [
    {
      name: 'shoulder_joint',
      joint_type: 'revolute',
      parent: 'base_link',
      child: 'upper_arm',
      origin: { xyz: [0, 0, 0.5], rpy: [0, 0, 0] },
      axis: [0, 0, 1],
      limit: { lower: -1.5, upper: 2.0, effort: 50, velocity: 5 },
    },
    {
      name: 'wheel_joint',
      joint_type: 'continuous',
      parent: 'upper_arm',
      child: 'wheel_link',
      origin: { xyz: [0, 0, 0.2], rpy: [0, 0, 0] },
      axis: [0, 1, 0],
    },
    {
      name: 'lift_joint',
      joint_type: 'prismatic',
      parent: 'upper_arm',
      child: 'slider_link',
      origin: { xyz: [0, 0, 0.3], rpy: [0, 0, 0] },
      axis: [1, 0, 0],
      limit: { lower: -0.2, upper: 0.4, effort: 30, velocity: 1 },
    },
    {
      name: 'sensor_mount',
      joint_type: 'fixed',
      parent: 'slider_link',
      child: 'sensor_link',
      origin: { xyz: [0, 0, 0.1], rpy: [0, 0, 0] },
      axis: [0, 0, 1],
    },
  ],
};

describe('JointControlPanel', () => {
  it('shows empty guidance when no model is loaded or when model has no movable joints', () => {
    const { rerender } = render(
      <JointControlPanel
        modelStructure={null}
        jointStates={[]}
        jointTargets={{}}
        onSetJointTarget={vi.fn()}
        onZeroAll={vi.fn()}
        onFreeAll={vi.fn()}
      />,
    );

    expect(screen.getByTestId('joint-control-panel')).toBeInTheDocument();
    expect(screen.getByText(/モデルを選択/)).toBeInTheDocument();

    rerender(
      <JointControlPanel
        modelStructure={{
          name: 'static_box',
          links: [{ name: 'base', visuals: [], collisions: [] }],
          joints: [
            {
              name: 'weld',
              joint_type: 'fixed',
              parent: 'base',
              child: 'base',
              origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
              axis: [0, 0, 1],
            },
          ],
        }}
        jointStates={[]}
        jointTargets={{}}
        onSetJointTarget={vi.fn()}
        onZeroAll={vi.fn()}
        onFreeAll={vi.fn()}
      />,
    );

    expect(screen.getByText(/可動ジョイントはありません/)).toBeInTheDocument();
  });

  it('lists actuated joints only, shows live state, and invokes callbacks on slider and action buttons', () => {
    const onSetJointTarget = vi.fn();
    const onZeroAll = vi.fn();
    const onFreeAll = vi.fn();

    render(
      <JointControlPanel
        modelStructure={sampleStructure}
        jointStates={[
          { name: 'shoulder_joint', position: 0.425, velocity: -0.125, effort: 3.5 },
          { name: 'lift_joint', position: 0.15, velocity: 0.05, effort: 9.81 },
        ]}
        jointTargets={{
          shoulder_joint: { mode: 'position', target: 0.5 },
          wheel_joint: { mode: 'free' },
        }}
        onSetJointTarget={onSetJointTarget}
        onZeroAll={onZeroAll}
        onFreeAll={onFreeAll}
      />,
    );

    // Actuated joints appear with type badges; fixed joint is excluded
    expect(screen.getByText('shoulder_joint')).toBeInTheDocument();
    expect(screen.getByText('wheel_joint')).toBeInTheDocument();
    expect(screen.getByText('lift_joint')).toBeInTheDocument();
    expect(screen.queryByText('sensor_mount')).not.toBeInTheDocument();

    expect(screen.getByTestId('joint-type-shoulder_joint')).toHaveTextContent('revolute');
    expect(screen.getByTestId('joint-type-wheel_joint')).toHaveTextContent('continuous');
    expect(screen.getByTestId('joint-type-lift_joint')).toHaveTextContent('prismatic');

    // Slider ranges match URDF limits or fallback defaults
    const shoulderSlider = screen.getByTestId('joint-slider-shoulder_joint') as HTMLInputElement;
    expect(shoulderSlider.min).toBe('-1.5');
    expect(shoulderSlider.max).toBe('2');
    expect(shoulderSlider.value).toBe('0.5');

    const liftSlider = screen.getByTestId('joint-slider-lift_joint') as HTMLInputElement;
    expect(liftSlider.min).toBe('-0.2');
    expect(liftSlider.max).toBe('0.4');

    // Live position / velocity / effort values rendered
    const shoulderState = screen.getByTestId('joint-state-shoulder_joint');
    expect(shoulderState).toHaveTextContent('0.425 rad');
    expect(shoulderState).toHaveTextContent('-0.125 rad/s');
    expect(shoulderState).toHaveTextContent('3.50 N·m');

    const liftState = screen.getByTestId('joint-state-lift_joint');
    expect(liftState).toHaveTextContent('0.150 m');
    expect(liftState).toHaveTextContent('0.050 m/s');
    expect(liftState).toHaveTextContent('9.81 N');

    // Moving slider sends position target command
    fireEvent.change(shoulderSlider, { target: { value: '1.15' } });
    expect(onSetJointTarget).toHaveBeenCalledWith('shoulder_joint', {
      mode: 'position',
      target: 1.15,
    });

    // Global Zero All & Free All buttons
    fireEvent.click(screen.getByRole('button', { name: 'ゼロリセット' }));
    expect(onZeroAll).toHaveBeenCalledTimes(1);

    fireEvent.click(screen.getByRole('button', { name: '全関節脱力' }));
    expect(onFreeAll).toHaveBeenCalledTimes(1);
  });

  it('displays error banner when errorMessage is provided', () => {
    render(
      <JointControlPanel
        modelStructure={sampleStructure}
        jointStates={[]}
        jointTargets={{}}
        errorMessage="関節指令に失敗しました"
        onSetJointTarget={vi.fn()}
        onZeroAll={vi.fn()}
        onFreeAll={vi.fn()}
      />,
    );

    expect(screen.getByRole('alert')).toHaveTextContent('関節指令に失敗しました');
  });
});
