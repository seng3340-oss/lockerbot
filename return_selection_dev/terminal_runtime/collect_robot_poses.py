"""Collect read-only SDK stdout into a bounded, atomic pose history."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import sys


def valid_sample(sample):
    if sample.get('source') != 'actual_robot_monitoring' or sample.get('robot_motion_enabled') is not False:
        raise ValueError('Only actual read-only monitoring samples are accepted')
    for field in ('tcp_pos_mm_zyz_deg','flange_pos_mm_zyz_deg','joint_pos_deg'):
        values = sample[field]
        if len(values)!=6 or any(type(v) not in (int,float) or not math.isfinite(v) for v in values):
            raise ValueError('Invalid monitoring values')
    stamp=sample['received_at_unix']
    if type(stamp) not in (int,float) or not math.isfinite(stamp) or stamp<=0:
        raise ValueError('Invalid monitoring timestamp')
    return sample


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    args.output.parent.mkdir(parents=True,exist_ok=True)
    history=deque(maxlen=200)
    for line in sys.stdin:
        if not line.startswith('LOCKERBOT_POSE '):
            continue
        sample=valid_sample(json.loads(line.split(' ',1)[1]))
        if history and sample['received_at_unix']<history[-1]['received_at_unix']:
            history.clear()
        history.append(sample)
        while history and sample['received_at_unix']-history[0]['received_at_unix']>15:
            history.popleft()
        temporary=args.output.with_suffix('.tmp')
        temporary.write_text(json.dumps({'samples':list(history),'robot_motion_enabled':False},indent=2)+'\n')
        temporary.replace(args.output)


if __name__=='__main__':
    main()
