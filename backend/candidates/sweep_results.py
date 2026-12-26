"""Metrics from offline single-axis simulation, not an estimate of hardware braking."""
from collections import Counter
from statistics import median
import json
import math
import sys


def metrics(row):
    if not row['complete'] or not row['writes']:
        raise ValueError("missing_receipt_or_unsettled")
    radius = row['radius']
    samples = row['samples']
    release = row['release']
    if any(t>=release for t,*_ in row['writes']):
        raise ValueError('post_release_target')
    if not samples[-1][0] > release:
        raise ValueError('missing_tail')
    at_release = next(i for i,s in enumerate(samples) if s[0] >= release)
    a,b = samples[at_release-1:at_release+1]
    f = (release-a[0])/(b[0]-a[0])
    origin = [x+f*(y-x) for x,y in zip(a[3:],b[3:])]
    residual = max(math.dist(origin,s[3:]) for s in samples[at_release:])*1000
    def yaw(t):
        return min(samples, key=lambda s:abs(s[0]-t))[1]
    # Use equivalent 100 ms displacement estimates across runs.
    velocity = [10000*radius*(yaw(i*.1)-yaw((i-1)*.1)) for i in range(2,8)]
    variation = median(abs(a-b) for a,b in zip(velocity,velocity[1:]))
    start = row['scenario']['onset'] if row.get('series') in ('coast','glide','brake','cruise','sprint','link','near','stride','ramp') and row['case']=='turn' else .50
    at_turn = yaw(start)
    peak = max(s[1] for s in samples if start <= s[0] <= release) if row['case']=='turn' else None
    reverse = next((s[0]-start for i,s in enumerate(samples[:-2])
                    if start <= s[0] <= release and all(j[2]<-.02 for j in samples[i:i+3])), None)
    arrival = next((s[0] for s in samples if (1.1-s[1])*radius <= .020),None)
    return dict(run=row['round'],case=row['case'],cap=round(row['cap']*1000),rebase=row['rebase'],
                writes=len(row['writes']),residual_mm=round(residual,1),
                release_interval_ms=round((b[0]-a[0])*1000,1),
                max_gap_ms=round(1000*max(b[0]-a[0] for a,b in zip(row['writes'],row['writes'][1:]))),
                speed_mmps=round(sum(velocity)/len(velocity),1) if row['case']=='long' else None,
                gap_one_second_mm=round(1000*radius*abs(1.1-yaw(1.))) if row['case']=='long' else None,
                variation_mmps=round(variation,1) if row['case']=='long' else None,
                to20_ms=round(arrival*1000) if row['case']=='long' and arrival is not None else None,
                reverse_ms=round(1000*reverse) if row['case']=='turn' and reverse is not None else None,
                forward_mm=round(1000*radius*(peak-at_turn),1) if row['case']=='turn' else None)


if __name__ == '__main__':
    with open(sys.argv[1], encoding='utf8') as stream:
        rows = [metrics(json.loads(line)) for line in stream]
    expected = Counter((run, case, cap, True) for run in (1,2)
                       for case in ('long','turn','release') for cap in (60,100,200))
    expected.update((run,'turn',60,False) for run in (1,2))
    if Counter((r['run'],r['case'],r['cap'],r['rebase']) for r in rows)!=expected:
        raise ValueError('missing_or_duplicate_run')
    print(json.dumps(rows))
