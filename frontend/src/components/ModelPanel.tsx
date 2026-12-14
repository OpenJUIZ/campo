import { useRef, useState } from 'react';
import type { FormEvent } from 'react';
import type { UploadModelOptions } from '../api/modelsApi';
import type { ModelMetadata } from '../types/model';

export interface ModelPanelProps {
  models: ModelMetadata[];
  selectedModelId: string | null;
  isLoadingList: boolean;
  isUploading: boolean;
  deletingModelId: string | null;
  errorMessage: string | null;
  onSelectModel: (modelId: string | null) => void;
  onUploadModel: (options: UploadModelOptions) => Promise<void> | void;
  onDeleteModel: (modelId: string) => Promise<void> | void;
  onRefresh?: () => void;
}

export function ModelPanel({
  models,
  selectedModelId,
  isLoadingList,
  isUploading,
  deletingModelId,
  errorMessage,
  onSelectModel,
  onUploadModel,
  onDeleteModel,
  onRefresh,
}: ModelPanelProps) {
  const [selectedFile, setSelectedFile] = useState<File | null>(null);
  const [modelName, setModelName] = useState('');
  const fileInputRef = useRef<HTMLInputElement | null>(null);

  const handleSubmit = async (event: FormEvent<HTMLFormElement>) => {
    event.preventDefault();
    if (!selectedFile || isUploading) {
      return;
    }

    const trimmedName = modelName.trim();
    const payload: UploadModelOptions = trimmedName
      ? { file: selectedFile, name: trimmedName }
      : { file: selectedFile };

    await onUploadModel(payload);
    setSelectedFile(null);
    setModelName('');
    if (fileInputRef.current) {
      fileInputRef.current.value = '';
    }
  };

  return (
    <aside
      aria-label="モデル管理"
      data-testid="model-panel"
      style={{
        width: '300px',
        minWidth: '260px',
        display: 'flex',
        flexDirection: 'column',
        gap: '0.85rem',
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
        <h2 style={{ margin: 0, fontSize: '1rem', fontWeight: 600 }}>URDF モデル</h2>
        {onRefresh && (
          <button
            type="button"
            onClick={onRefresh}
            disabled={isLoadingList}
            style={{
              padding: '0.25rem 0.55rem',
              fontSize: '0.75rem',
              borderRadius: '0.35rem',
              border: '1px solid #374151',
              backgroundColor: '#1f2937',
              color: '#e5e7eb',
              cursor: isLoadingList ? 'not-allowed' : 'pointer',
            }}
          >
            更新
          </button>
        )}
      </div>

      <form
        onSubmit={handleSubmit}
        style={{
          display: 'flex',
          flexDirection: 'column',
          gap: '0.5rem',
          padding: '0.65rem',
          backgroundColor: '#0b1220',
          borderRadius: '0.4rem',
          border: '1px solid #1f2937',
        }}
      >
        <label
          htmlFor="urdf-file-input"
          style={{ fontSize: '0.8rem', color: '#d1d5db', fontWeight: 500 }}
        >
          URDF / ZIP ファイル
        </label>
        <input
          id="urdf-file-input"
          ref={fileInputRef}
          type="file"
          accept=".urdf,.zip"
          disabled={isUploading}
          onChange={(event) => {
            const file = event.target.files?.[0] ?? null;
            setSelectedFile(file);
          }}
          style={{
            fontSize: '0.8rem',
            color: '#d1d5db',
          }}
        />

        <label
          htmlFor="urdf-model-name-input"
          style={{ fontSize: '0.8rem', color: '#d1d5db', fontWeight: 500 }}
        >
          モデル名（任意）
        </label>
        <input
          id="urdf-model-name-input"
          type="text"
          value={modelName}
          disabled={isUploading}
          placeholder="未入力時は URDF から自動設定"
          onChange={(event) => setModelName(event.target.value)}
          style={{
            padding: '0.35rem 0.5rem',
            fontSize: '0.82rem',
            borderRadius: '0.35rem',
            border: '1px solid #374151',
            backgroundColor: '#111827',
            color: '#f9fafb',
          }}
        />

        <button
          type="submit"
          disabled={!selectedFile || isUploading}
          style={{
            padding: '0.45rem 0.75rem',
            fontSize: '0.85rem',
            fontWeight: 600,
            borderRadius: '0.35rem',
            border: 'none',
            backgroundColor: !selectedFile || isUploading ? '#374151' : '#2563eb',
            color: '#f9fafb',
            cursor: !selectedFile || isUploading ? 'not-allowed' : 'pointer',
          }}
        >
          {isUploading ? 'アップロード中...' : 'アップロード'}
        </button>
      </form>

      {errorMessage && (
        <div
          role="alert"
          data-testid="model-error"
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

      <div style={{ display: 'flex', flexDirection: 'column', gap: '0.45rem', flex: 1 }}>
        <button
          type="button"
          aria-pressed={selectedModelId === null}
          onClick={() => onSelectModel(null)}
          style={{
            textAlign: 'left',
            padding: '0.45rem 0.6rem',
            fontSize: '0.82rem',
            borderRadius: '0.35rem',
            border: selectedModelId === null ? '1px solid #38bdf8' : '1px solid #374151',
            backgroundColor: selectedModelId === null ? '#0c4a6e' : '#1f2937',
            color: '#f9fafb',
            cursor: 'pointer',
          }}
        >
          デフォルト表示 (dummy_box)
        </button>

        {isLoadingList ? (
          <p style={{ margin: '0.4rem 0', fontSize: '0.82rem', color: '#9ca3af' }}>
            読み込み中...
          </p>
        ) : models.length === 0 ? (
          <p style={{ margin: '0.4rem 0', fontSize: '0.82rem', color: '#9ca3af' }}>
            登録されたモデルはありません
          </p>
        ) : (
          <ul
            style={{
              listStyle: 'none',
              margin: 0,
              padding: 0,
              display: 'flex',
              flexDirection: 'column',
              gap: '0.4rem',
            }}
          >
            {models.map((model) => {
              const isSelected = model.id === selectedModelId;
              const isDeleting = deletingModelId === model.id;
              return (
                <li
                  key={model.id}
                  style={{
                    display: 'flex',
                    alignItems: 'center',
                    gap: '0.4rem',
                  }}
                >
                  <button
                    type="button"
                    aria-pressed={isSelected}
                    onClick={() => onSelectModel(model.id)}
                    style={{
                      flex: 1,
                      minWidth: 0,
                      textAlign: 'left',
                      padding: '0.45rem 0.6rem',
                      borderRadius: '0.35rem',
                      border: isSelected ? '1px solid #38bdf8' : '1px solid #374151',
                      backgroundColor: isSelected ? '#0c4a6e' : '#1f2937',
                      color: '#f9fafb',
                      cursor: 'pointer',
                    }}
                  >
                    <div
                      style={{
                        fontSize: '0.85rem',
                        fontWeight: 600,
                        overflow: 'hidden',
                        textOverflow: 'ellipsis',
                        whiteSpace: 'nowrap',
                      }}
                    >
                      {model.name}
                    </div>
                    <div
                      style={{
                        fontSize: '0.72rem',
                        color: '#9ca3af',
                        overflow: 'hidden',
                        textOverflow: 'ellipsis',
                        whiteSpace: 'nowrap',
                      }}
                    >
                      {model.id}
                    </div>
                  </button>
                  <button
                    type="button"
                    aria-label={`${model.name} を削除`}
                    disabled={isDeleting}
                    onClick={() => onDeleteModel(model.id)}
                    style={{
                      padding: '0.45rem 0.55rem',
                      fontSize: '0.78rem',
                      borderRadius: '0.35rem',
                      border: '1px solid #7f1d1d',
                      backgroundColor: isDeleting ? '#374151' : '#450a0a',
                      color: '#fecaca',
                      cursor: isDeleting ? 'not-allowed' : 'pointer',
                    }}
                  >
                    {isDeleting ? '削除中' : '削除'}
                  </button>
                </li>
              );
            })}
          </ul>
        )}
      </div>
    </aside>
  );
}
