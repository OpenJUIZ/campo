import type { ModelMetadata, ModelStructure } from '../types/model';

export class ModelsApiError extends Error {
  readonly status: number;

  constructor(status: number, message: string) {
    super(message);
    this.name = 'ModelsApiError';
    this.status = status;
  }
}

export interface UploadModelOptions {
  file: File;
  name?: string;
  id?: string;
  description?: string;
}

function normalizeBaseUrl(baseUrl: string): string {
  return baseUrl.endsWith('/') ? baseUrl.slice(0, -1) : baseUrl;
}

async function extractErrorMessage(response: Response): Promise<string> {
  try {
    const contentType = response.headers.get('content-type') ?? '';
    if (contentType.includes('application/json')) {
      const payload = (await response.json()) as { error?: unknown };
      if (typeof payload.error === 'string' && payload.error.trim().length > 0) {
        return payload.error;
      }
    } else {
      const text = (await response.text()).trim();
      if (text.length > 0) {
        return text;
      }
    }
  } catch {
    // Ignore parse failures and fall back to HTTP status text.
  }

  return response.statusText || `HTTP ${response.status}`;
}

async function ensureOk(response: Response): Promise<Response> {
  if (!response.ok) {
    const message = await extractErrorMessage(response);
    throw new ModelsApiError(response.status, message);
  }
  return response;
}

export async function listModels(baseUrl = ''): Promise<ModelMetadata[]> {
  const prefix = normalizeBaseUrl(baseUrl);
  const response = await ensureOk(
    await fetch(`${prefix}/api/models`, {
      method: 'GET',
    }),
  );
  return (await response.json()) as ModelMetadata[];
}

export async function uploadModel(
  options: UploadModelOptions,
  baseUrl = '',
): Promise<ModelMetadata> {
  const prefix = normalizeBaseUrl(baseUrl);
  const formData = new FormData();
  formData.append('file', options.file);

  const trimmedName = options.name?.trim();
  if (trimmedName) {
    formData.append('name', trimmedName);
  }

  const trimmedId = options.id?.trim();
  if (trimmedId) {
    formData.append('id', trimmedId);
  }

  const trimmedDescription = options.description?.trim();
  if (trimmedDescription) {
    formData.append('description', trimmedDescription);
  }

  const response = await ensureOk(
    await fetch(`${prefix}/api/models`, {
      method: 'POST',
      body: formData,
    }),
  );
  return (await response.json()) as ModelMetadata;
}

export async function getModelStructure(
  modelId: string,
  baseUrl = '',
): Promise<ModelStructure> {
  const prefix = normalizeBaseUrl(baseUrl);
  const encodedId = encodeURIComponent(modelId);
  const response = await ensureOk(
    await fetch(`${prefix}/api/models/${encodedId}/structure`, {
      method: 'GET',
    }),
  );
  return (await response.json()) as ModelStructure;
}

export async function deleteModel(modelId: string, baseUrl = ''): Promise<void> {
  const prefix = normalizeBaseUrl(baseUrl);
  const encodedId = encodeURIComponent(modelId);
  await ensureOk(
    await fetch(`${prefix}/api/models/${encodedId}`, {
      method: 'DELETE',
    }),
  );
}
