import { fireEvent, render, screen, waitFor } from '@testing-library/react';
import { describe, expect, it, vi } from 'vitest';
import type { ModelMetadata } from '../types/model';
import { ModelPanel } from './ModelPanel';

const sampleModels: ModelMetadata[] = [
  {
    id: 'rover-1',
    name: 'Mars Rover',
    created_at: '2026-12-14T00:00:00Z',
  },
  {
    id: 'arm-2',
    name: 'Six DOF Arm',
    created_at: '2026-12-14T01:00:00Z',
  },
];

describe('ModelPanel', () => {
  it('renders empty state when there are no models', () => {
    render(
      <ModelPanel
        models={[]}
        selectedModelId={null}
        isLoadingList={false}
        isUploading={false}
        deletingModelId={null}
        errorMessage={null}
        onSelectModel={vi.fn()}
        onUploadModel={vi.fn()}
        onDeleteModel={vi.fn()}
      />,
    );

    expect(screen.getByText('登録されたモデルはありません')).toBeInTheDocument();
  });

  it('lists models, switches selection, and supports returning to default dummy_box view', () => {
    const onSelectModel = vi.fn();
    render(
      <ModelPanel
        models={sampleModels}
        selectedModelId="rover-1"
        isLoadingList={false}
        isUploading={false}
        deletingModelId={null}
        errorMessage={null}
        onSelectModel={onSelectModel}
        onUploadModel={vi.fn()}
        onDeleteModel={vi.fn()}
      />,
    );

    const roverBtn = screen.getByRole('button', { name: /Mars Rover.*rover-1/ });
    const armBtn = screen.getByRole('button', { name: /Six DOF Arm.*arm-2/ });
    expect(roverBtn).toHaveAttribute('aria-pressed', 'true');
    expect(armBtn).toHaveAttribute('aria-pressed', 'false');

    fireEvent.click(armBtn);
    expect(onSelectModel).toHaveBeenCalledWith('arm-2');

    const defaultViewBtn = screen.getByRole('button', { name: /デフォルト表示/ });
    fireEvent.click(defaultViewBtn);
    expect(onSelectModel).toHaveBeenCalledWith(null);
  });

  it('uploads a selected .urdf or .zip file with optional model name', async () => {
    const onUploadModel = vi.fn().mockResolvedValue(undefined);
    render(
      <ModelPanel
        models={sampleModels}
        selectedModelId={null}
        isLoadingList={false}
        isUploading={false}
        deletingModelId={null}
        errorMessage={null}
        onSelectModel={vi.fn()}
        onUploadModel={onUploadModel}
        onDeleteModel={vi.fn()}
      />,
    );

    const fileInput = screen.getByLabelText(/URDF \/ ZIP ファイル/);
    const nameInput = screen.getByLabelText(/モデル名/);
    const submitBtn = screen.getByRole('button', { name: 'アップロード' });

    expect(submitBtn).toBeDisabled();

    const zipFile = new File(['PK\x03\x04'], 'robot.zip', { type: 'application/zip' });
    fireEvent.change(fileInput, { target: { files: [zipFile] } });
    fireEvent.change(nameInput, { target: { value: 'Custom Robot' } });

    expect(submitBtn).toBeEnabled();
    fireEvent.click(submitBtn);

    await waitFor(() => {
      expect(onUploadModel).toHaveBeenCalledWith({
        file: zipFile,
        name: 'Custom Robot',
      });
    });
  });

  it('triggers deletion for a model and disables delete button while deleting', () => {
    const onDeleteModel = vi.fn();
    const { rerender } = render(
      <ModelPanel
        models={sampleModels}
        selectedModelId="rover-1"
        isLoadingList={false}
        isUploading={false}
        deletingModelId={null}
        errorMessage={null}
        onSelectModel={vi.fn()}
        onUploadModel={vi.fn()}
        onDeleteModel={onDeleteModel}
      />,
    );

    const deleteRoverBtn = screen.getByRole('button', { name: 'Mars Rover を削除' });
    fireEvent.click(deleteRoverBtn);
    expect(onDeleteModel).toHaveBeenCalledWith('rover-1');

    rerender(
      <ModelPanel
        models={sampleModels}
        selectedModelId="rover-1"
        isLoadingList={false}
        isUploading={false}
        deletingModelId="rover-1"
        errorMessage={null}
        onSelectModel={vi.fn()}
        onUploadModel={vi.fn()}
        onDeleteModel={onDeleteModel}
      />,
    );

    expect(screen.getByRole('button', { name: 'Mars Rover を削除' })).toBeDisabled();
  });

  it('displays error banner when errorMessage is provided', () => {
    render(
      <ModelPanel
        models={[]}
        selectedModelId={null}
        isLoadingList={false}
        isUploading={false}
        deletingModelId={null}
        errorMessage="URDF のパースに失敗しました"
        onSelectModel={vi.fn()}
        onUploadModel={vi.fn()}
        onDeleteModel={vi.fn()}
      />,
    );

    const alert = screen.getByRole('alert');
    expect(alert).toHaveTextContent('URDF のパースに失敗しました');
  });
});
