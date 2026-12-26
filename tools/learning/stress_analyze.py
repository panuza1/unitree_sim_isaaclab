"""Audit fixture capture sequence, timestamps, action mapping and episode boundaries."""
import argparse
import json
from pathlib import Path
from statistics import mean

import cv2
import numpy as np

from . import record
from .data import vector


def decode(path):
    frame = cv2.imread(str(path))
    if frame is None:
        raise ValueError(f'Unreadable frame {path}')
    value = 0
    for bit in range(24):
        x, y = 4 + (bit % 12) * 10, 4 + (bit // 12) * 14
        value |= int(float(frame[y+2:y+8, x+2:x+6].mean()) > 125) << bit
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    records = []
    for path in sorted((args.run / 'raw').glob('episode_*/data.json')):
        try:
            data = json.loads(path.read_text())
        except json.JSONDecodeError as error:
            records.append({'episode': path.parent.name, 'status': 'malformed', 'error': str(error)})
            continue
        frames = data['data']
        if not frames:
            records.append({'episode': path.parent.name, 'status': 'empty'})
            continue
        sequences, times, ages, mapping_errors = [], [], [], []
        hand_expected = np.array([.30 + .01*i for i in record.HAND_IDS], dtype=np.float32)
        cmd_expected = np.array([.55 + .01*i for i in record.HAND_IDS], dtype=np.float32)
        arm_ids = np.array(record.ARM_IDS, dtype=np.float32)
        for frame in frames:
            sequences.append(decode(path.parent / frame['colors']['color_0']))
            now = frame['monotonic_ns']
            times.append(now)
            ages.extend((now - frame[name + '_ns']) / 1e6 for name in
                        ('arm_state', 'arm_command', 'hand_state', 'hand_command'))
            state = vector(frame['states'])
            action = vector(frame['actions'])
            # Every arm channel has a distinct fixed offset plus a common time-varying signal.
            mapping_errors.extend([float(np.max(np.abs(state[10:] - hand_expected))),
                                   float(np.max(np.abs(action[10:] - cmd_expected))),
                                   float(np.ptp(state[:10] - arm_ids*.001)),
                                   float(np.ptp(action[:10] - arm_ids*.002))])
        gaps = np.diff(times) / 1e6
        diffs = np.diff(sequences)
        errors = []
        if any(frame['idx'] != index for index, frame in enumerate(frames)):
            errors.append('frame index')
        if any(frame['camera_receive_ns'] != frame['monotonic_ns'] for frame in frames):
            errors.append('camera timestamp')
        if len(gaps) and (np.any(gaps <= 0) or np.any(gaps > 50)):
            errors.append('timestamp gap')
        if min(ages) < 0 or max(ages) > 50:
            errors.append('stale timestamp')
        if max(mapping_errors) > 1e-5:
            errors.append('mapping')
        if len(diffs) and np.any(diffs <= 0):
            errors.append('camera sequence repeated or reversed')
        records.append({'episode': path.parent.name, 'status': 'invalid' if errors else 'valid',
            'errors': errors, 'outcome': data.get('success'), 'frames': len(frames),
            'first_seq': sequences[0], 'last_seq': sequences[-1],
            'missing_published_frames_within_episode': int(np.maximum(diffs - 1, 0).sum()),
            'sequence_nonpositive': int((diffs <= 0).sum()),
            'gap_max_ms': float(max(gaps, default=0)), 'gap_mean_ms': float(mean(gaps)) if len(gaps) else None,
            'maximum_sample_age_ms': max(ages), 'maximum_mapping_error': max(mapping_errors),
            'start_ns': times[0], 'end_ns': times[-1]})
    result = {'episodes': records, 'episode_count': len(records),
              'total_frames': sum(r.get('frames', 0) for r in records),
              'missing_published_frames_within_episodes': sum(r.get('missing_published_frames_within_episode', 0) for r in records),
              'invalid_episodes': sum(r['status'] != 'valid' for r in records)}
    (args.run / 'audit.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps({key: value for key, value in result.items() if key != 'episodes'}, indent=2))


if __name__ == '__main__':
    main()
