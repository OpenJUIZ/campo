import { describe, expect, it } from 'vitest';
import { parsePoseFrame } from './pose';

describe('parsePoseFrame', () => {
  it('parses a valid PoseFrame JSON payload', () => {
    const raw = JSON.stringify({
      timestamp_ms: 1700000000000,
      objects: [
        {
          id: 'dummy_box',
          position: [0.5, 0.7, -0.2],
          rotation: [0, 0.382683, 0, 0.923879],
        },
      ],
    });

    const parsed = parsePoseFrame(raw);
    expect(parsed).toEqual({
      timestamp_ms: 1700000000000,
      objects: [
        {
          id: 'dummy_box',
          position: [0.5, 0.7, -0.2],
          rotation: [0, 0.382683, 0, 0.923879],
        },
      ],
    });
  });

  it('returns null for invalid JSON', () => {
    expect(parsePoseFrame('not-json')).toBeNull();
  });

  it('returns null when timestamp_ms or objects are missing or malformed', () => {
    expect(parsePoseFrame(JSON.stringify({ objects: [] }))).toBeNull();
    expect(
      parsePoseFrame(
        JSON.stringify({
          timestamp_ms: 123,
          objects: [{ id: 'box', position: [1, 2], rotation: [0, 0, 0, 1] }],
        }),
      ),
    ).toBeNull();
    expect(
      parsePoseFrame(
        JSON.stringify({
          timestamp_ms: 123,
          objects: [{ id: 'box', position: [1, 2, 3], rotation: [0, 0, 1] }],
        }),
      ),
    ).toBeNull();
  });
});
