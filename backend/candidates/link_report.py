"""Matched field/link Docker comparisons. All tool distances are in mm."""
from collections import defaultdict
import json
import math
from statistics import mean

from candidates.staged_report import compare


def approach(row):
    """Signed J1 arc speeds on a 50 ms grid during the last 350 to 20 mm.

    A monotonic deceleration has zero reacceleration by construction. Report
    both accumulated rises and the largest rise after a preceding trough.
    """
    trace=row['scenario']
    sign=trace['sign']
    goal=trace['start_yaw']+sign*trace['span']
    radius=row['radius']*1000
    samples=row['samples']
    rates=row['target_rate']
    if not rates or len(rates)>len(samples):
        raise ValueError('missing_rates')
    grid=[]
    for i,(t,v) in enumerate(rates):
        if t!=samples[i][0] or not math.isfinite(v):
            raise ValueError('unmatched_rates')
        if not i:
            continue
        start,old=rates[i-1]
        a,b=samples[i-1],samples[i]
        for n in range(math.ceil(start*20),math.ceil(t*20)):
            f=(n*.05-start)/(t-start)
            yaw=a[1]+f*(b[1]-a[1])
            left=(goal-yaw)*sign*radius
            if left<=20:
                break
            if left<=350:
                grid.append((n,(old+f*(v-old))*sign*radius,
                             (a[2]+f*(b[2]-a[2]))*sign*radius))
        else:
            continue
        break
    if len(grid)<5 or (goal-samples[len(rates)-1][1])*sign*radius>20:
        raise ValueError('incomplete_approach')
    out={}
    for j,key in ((1,'target'),(2,'actual')):
        speeds=[s[j] for s in grid]
        rises=[max(0,b-a) for a,b in zip(speeds,speeds[1:])]
        out[key+'_rises']=sum(rises)
        out[key+'_rebound']=max(x-min(speeds[:i+1]) for i,x in enumerate(speeds))
    out['near_zero_ms']=50*sum(abs(s[2])<10 for s in grid)
    return out


def zone_speed(row):
    """Mean signed speed at the first crossing of 120,125,...,175 mm to go."""
    trace=row['scenario']
    sign=trace['sign']
    goal=trace['start_yaw']+sign*trace['span']
    radius=row['radius']*1000
    speeds=[]
    for mm in range(120,180,5):
        yaw=goal-sign*mm/radius
        for a,b in zip(row['samples'],row['samples'][1:]):
            if (a[1]-yaw)*sign<=0<(b[1]-yaw)*sign:
                f=(yaw-a[1])/(b[1]-a[1])
                speeds.append((a[2]+f*(b[2]-a[2]))*radius*sign)
                break
        else:
            raise ValueError('missing_zone')
    return mean(speeds)


def report(rows):
    data=compare(rows,rows[0]['series'])
    groups=defaultdict(list)
    for metrics,row in zip(data,rows,strict=True):
        if metrics['case']=='wide':
            metrics.update(approach(row))
            metrics['zone_mmps']=zone_speed(row)
        if metrics['case']=='turn' and metrics['reverse_ms'] is None:
            raise ValueError('missing_reverse')
        groups[metrics['run'],metrics['profile']].append(metrics)
    keys={'wide':('cruise_mmps','zone_mmps','mean_speed_change_50ms','gap_one_second_mm','to20_ms',
                  'target_rises','actual_rises','target_rebound','actual_rebound','near_zero_ms'),
          'turn':('reverse_ms','aligned_forward_mm'),'peak_release':('residual_mm',)}
    for (n,p),items in sorted(groups.items()):
        result={k:round(mean(x[k] for x in items if x['case']==case),2)
                for case,fields in keys.items() for k in fields}
        yield dict(run=n,profile=p,**result,
                   max_chord_mm=max(x['max_chord_mm'] for x in items),
                   writes=sum(x['writes'] for x in items),
                   phases=[(x['case'],x['scenario']['sign'],
                            x['scenario']['onset'] if x['case']=='turn' else x['scenario']['end'],
                            x['reverse_ms'] if x['case']=='turn'
                            else x['residual_mm'] if x['case']=='peak_release' else round(x['actual_rises'],1))
                           for x in items])


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('file')
    parser.add_argument('--replacement-pair')
    args=parser.parse_args()
    def read(path):
        with open(path,encoding='utf8') as src:
            return [json.loads(line) for line in src]
    rows=read(args.file)
    if args.replacement_pair:
        pair=read(args.replacement_pair)
        if len(pair)!=2 or rows[-1]['complete'] or any(
                old[k]!=new[k] for old,new in zip(rows[-2:],pair,strict=True)
                for k in ('series','scenario','round','profile','image')):
            raise ValueError('not_an_interrupted_final_pair')
        rows[-2:]=pair
    for item in report(rows):
        print(json.dumps(item,allow_nan=False))
