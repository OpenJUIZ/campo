import { afterEach, describe, expect, it, vi } from 'vitest';
import {
  ModelsApiError,
  deleteModel,
  getModelStructure,
  listModels,
  uploadModel,
} from './modelsApi';
import type { ModelMetadata, ModelStructure } from '../types/model';

const sampleMeta: ModelMetadata = {
  id: 'two-link-arm',
  name: 'Two Link Arm',
  created_at: '2026-12-14T00:00:00Z',
  description: 'Sample arm robot',
};

const sampleStructure: ModelStructure = {
  name: 'two_link_arm',
  links: [
    {
      name: 'base_link',
      visuals: [
        {
          origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
          geometry: { type: 'box', size: [0.5, 0.5, 0.2] },
        },
      ],
      collisions: [],
    },
  ],
  joints: [],
  materials: [],
};

describe('modelsApi', () => {
  afterEach(() => {
    vi.unstubAllGlobals();
    vi.restoreAllMocks();
  });

  describe('listModels', () => {
    it('fetches GET /api/models and returns metadata list', async () => {
      const fetchMock = vi.fn().mockResolvedValue(
        new Response(JSON.stringify([sampleMeta]), {
          status: 200,
          headers: { 'Content-Type': 'application/json' },
        }),
      );
      vi.stubGlobal('fetch', fetchMock);

      const result = await listModels();

      expect(fetchMock).toHaveBeenCalledWith('/api/models', { method: 'GET' });
      expect(result).toEqual([sampleMeta]);
    });

    it('throws ModelsApiError with server message when request fails', async () => {
      const fetchMock = vi.fn().mockResolvedValue(
        new Response(JSON.stringify({ error: 'storage unavailable' }), {
          status: 500,
          statusText: 'Internal Server Error',
          headers: { 'Content-Type': 'application/json' },
        }),
      );
      vi.stubGlobal('fetch', fetchMock);

      await expect(listModels()).rejects.toMatchObject({
        name: 'ModelsApiError',
        status: 500,
        message: 'storage unavailable',
      });
    });
  });

  describe('uploadModel', () => {
    it('posts multipart FormData with file and optional fields to /api/models', async () => {
      const fetchMock = vi.fn().mockResolvedValue(
        new Response(JSON.stringify(sampleMeta), {
          status: 201,
          headers: { 'Content-Type': 'application/json' },
        }),
      );
      vi.stubGlobal('fetch', fetchMock);

      const file = new File(['<robot name="arm"><link name="base"/></robot>'], 'arm.urdf', {
        type: 'application/xml',
      });
      const result = await uploadModel({
        file,
        name: 'Two Link Arm',
        description: 'Sample arm robot',
      });

      expect(result).toEqual(sampleMeta);
      expect(fetchMock).toHaveBeenCalledTimes(1);
      const [url, init] = fetchMock.mock.calls[0] as [string, RequestInit];
      expect(url).toBe('/api/models');
      expect(init.method).toBe('POST');
      expect(init.body).toBeInstanceOf(FormData);

      const formData = init.body as FormData;
      expect(formData.get('file')).toBe(file);
      expect(formData.get('name')).toBe('Two Link Arm');
      expect(formData.get('description')).toBe('Sample arm robot');
      expect(formData.get('id')).toBeNull();
    });

    it('omits blank optional fields from FormData', async () => {
      const fetchMock = vi.fn().mockResolvedValue(
        new Response(JSON.stringify(sampleMeta), {
          status: 201,
          headers: { 'Content-Type': 'application/json' },
        }),
      );
      vi.stubGlobal('fetch', fetchMock);

      const file = new File(['PK\x03\x04'], 'robot.zip', { type: 'application/zip' });
      await uploadModel({ file, name: '   ', id: '', description: '  ' });

      const [, init] = fetchMock.mock.calls[0] as [string, RequestInit];
      const formData = init.body as FormData;
      expect(formData.get('file')).toBe(file);
      expect(formData.get('name')).toBeNull();
      expect(formData.get('id')).toBeNull();
      expect(formData.get('description')).toBeNull();
    });

    it('throws ModelsApiError on 400 invalid URDF response', async () => {
      const fetchMock = vi.fn().mockImplementation(() =>
        Promise.resolve(
          new Response(JSON.stringify({ error: 'invalid URDF: missing link' }), {
            status: 400,
            headers: { 'Content-Type': 'application/json' },
          }),
        ),
      );
      vi.stubGlobal('fetch', fetchMock);

      const file = new File(['invalid'], 'broken.urdf', { type: 'application/xml' });
      await expect(uploadModel({ file })).rejects.toBeInstanceOf(ModelsApiError);
      await expect(uploadModel({ file })).rejects.toThrow('invalid URDF: missing link');
    });
  });

  describe('getModelStructure', () => {
    it('fetches GET /api/models/:id/structure with URL-encoded id', async () => {
      const fetchMock = vi.fn().mockResolvedValue(
        new Response(JSON.stringify(sampleStructure), {
          status: 200,
          headers: { 'Content-Type': 'application/json' },
        }),
      );
      vi.stubGlobal('fetch', fetchMock);

      const structure = await getModelStructure('arm model/1');

      expect(fetchMock).toHaveBeenCalledWith('/api/models/arm%20model%2F1/structure', {
        method: 'GET',
      });
      expect(structure).toEqual(sampleStructure);
    });

    it('throws ModelsApiError on 404 not found', async () => {
      const fetchMock = vi.fn().mockResolvedValue(
        new Response(JSON.stringify({ error: 'model not found: ghost' }), {
          status: 404,
          headers: { 'Content-Type': 'application/json' },
        }),
      );
      vi.stubGlobal('fetch', fetchMock);

      await expect(getModelStructure('ghost')).rejects.toMatchObject({
        status: 404,
        message: 'model not found: ghost',
      });
    });
  });

  describe('deleteModel', () => {
    it('sends DELETE /api/models/:id and resolves on 204 No Content', async () => {
      const fetchMock = vi.fn().mockResolvedValue(new Response(null, { status: 204 }));
      vi.stubGlobal('fetch', fetchMock);

      await expect(deleteModel('two-link-arm')).resolves.toBeUndefined();
      expect(fetchMock).toHaveBeenCalledWith('/api/models/two-link-arm', {
        method: 'DELETE',
      });
    });

    it('falls back to status text when error body is not JSON', async () => {
      const fetchMock = vi.fn().mockResolvedValue(
        new Response('Not Found', {
          status: 404,
          statusText: 'Not Found',
          headers: { 'Content-Type': 'text/plain' },
        }),
      );
      vi.stubGlobal('fetch', fetchMock);

      await expect(deleteModel('missing')).rejects.toMatchObject({
        status: 404,
        message: 'Not Found',
      });
    });
  });
});
