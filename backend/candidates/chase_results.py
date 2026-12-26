"""Read local chase logs. Never import the simulator client or issue commands."""
from collections import Counter
import json
import math
from statistics import mean

from candidates.sweep_results import metrics


def sweep_drawdown(samples):
    """Largest backwards arc estimate for a monotonically increasing sweep."""
    peak = -math.inf
    worst = 0.
    for t,yaw,v,x,y,z in samples:
        peak = max(peak,yaw)
        worst = max(worst,(peak-yaw)*math.hypot(x,y)*1000)
    return round(worst,2)


def lateral_trough(samples):
    """Signed sweep component only, during the mixed input radial reversal."""
    values = [v*math.hypot(x,y)*1000 for t,_,v,x,y,z in samples if 1.20 <= t <= 1.70]
    if not values:
        raise ValueError('missing_return_window')
    return round(min(values),1)


def analyze(row):
    out = metrics(row)
    samples = row['samples']
    r = row['radius']
    case = row['case']
    cap = .060 if row['profile']=='arc60' else .200
    if (not row['rebase'] or row['cap']!=cap or any(
            not 0 < dist <= lead+1e-7 or not 0 < lead <= cap or mid<=0
            for _,_,_,_,mid,lead,dist in row['writes'])):
        raise ValueError('invalid_lead_or_receipt')
    if (samples[0][0]>=row['release'] or samples[-1][0]<row['release']+1.
            or any(b[0]<=a[0] for a,b in zip(samples,samples[1:]))
            or any(not all(map(math.isfinite,s)) for s in samples)):
        raise ValueError('incomplete_samples')
    costs=sorted(elapsed for t,elapsed,result in row['plans'])
    out.update(profile=row['profile'],
               max_lead_mm=round(max(w[5] for w in row['writes'])*1000,2),
               max_chord_mm=round(max(w[6] for w in row['writes'])*1000,2),
               full200=sum(w[5]>=.2-1e-9 for w in row['writes']),
               planner_p95_ms=round(costs[math.ceil(len(costs)*.95)-1],1),
               planner_max_ms=round(costs[-1],1))
    if case in ('long','wide','mixed','peak_release','mixed_release','release'):
        out['sweep_drawdown_mm'] = sweep_drawdown(samples)
    if case in ('long','wide'):
        # Evaluate both profiles over the same central 60% of arc length.
        # Sample speed on a fixed grid instead of weighting denser bursts more.
        goal=1.1 if case=='long' else row.get('scenario',{}).get('span',1.52)
        def crossing(angle):
            for a,b in zip(samples,samples[1:]):
                if a[1] < angle <= b[1]:
                    return a[0]+(angle-a[1])*(b[0]-a[0])/(b[1]-a[1])
            raise ValueError('arc_not_reached')
        start,end = crossing(goal*.20),crossing(goal*.80)
        closest=lambda t:min(samples,key=lambda s:abs(s[0]-t))
        rates=[closest(start+i*.05)[2]*r*1000 for i in range(int((end-start)/.05)+1)]
        out.update(cruise_mmps=round(goal*.60*r*1000/(end-start),1),
                   mean_speed_change_50ms=round(mean(abs(b-a) for a,b in zip(rates,rates[1:])),1),
                   to20_ms=round(crossing(goal-.020/r)*1000),
                   gap_one_second_mm=round(abs(goal-closest(1.)[1])*r*1000,1),
                   final_error_mm=round(abs(goal-samples[-1][1])*r*1000,2))
    if case=='mixed':
        # Input ends at 1.52 rad, -65 mm extension and +83 mm lift.
        x,y,z=samples[0][3:]
        radius=r-.065
        front=-math.sqrt(radius**2-y**2)
        c,s=math.cos(1.52),math.sin(1.52)
        expected=(front*c-y*s,front*s+y*c,z+.083)
        out.update(min_return_sweep_mmps=lateral_trough(samples),
                   unrebased_error_mm=round(math.dist(samples[-1][3:],expected)*1000,2),
                   max_extension_mm=round(1000*(max(math.hypot(*a[3:5]) for a in samples)-r),1),
                   final_extension_mm=round(1000*(math.hypot(*samples[-1][3:5])-r),1),
                   final_lift_mm=round(1000*(samples[-1][5]-z),1))
        if 'decisions' in row:
            decisions=row['decisions']
            if len(decisions)!=len(row['plans']):
                raise ValueError('missing_decision')
            pitch0=sum(decisions[0]['actual'][1:4])
            out.update(rebased_error_mm=round(math.dist(samples[-1][3:],decisions[-1]['goal'])*1000,2),
                       rejected_orientation=sum(a['reason']=='path_orientation' for a in decisions),
                       pitch_sum_change_deg=round(math.degrees(max(abs(sum(a['actual'][1:4])-pitch0)
                                                for a in decisions)),2))
    return out


def report(rows, mode='main'):
    expected=Counter((n,p,c) for n in (1,2) for p in ('arc60','arc200','adaptive')
                     for c in ('long','wide','mixed','turn','release'))
    if mode=='diagnostic':
        expected=Counter((n,p,'peak_release') for n in (1,2) for p in ('arc60','arc200','adaptive'))
        expected.update((n,'adaptive','mixed') for n in (1,2))
    elif mode in ('coupled','balanced'):
        expected=Counter((n,p,'mixed') for n in (1,2) for p in ('adaptive',mode))
    elif mode in ('responsive','pace'):
        expected=Counter((n,p,c) for n in (1,2) for p in ('balanced',mode)
                         for c in ('long','wide','mixed','turn','release','peak_release'))
        if mode=='pace':
            expected.update((n,p,'mixed_release') for n in (1,2) for p in ('balanced',mode))
    elif mode=='axis':
        expected=Counter((n,p,c) for n in (1,2) for p in ('pace','axis') for c in ('mixed','mixed_release'))
    elif mode!='main':
        raise ValueError('unknown_mode')
    if Counter((r['round'],r['profile'],r['case']) for r in rows)!=expected:
        raise ValueError('incomplete_or_duplicate_matrix')
    if len({r['image'] for r in rows})!=1:
        raise ValueError('inconsistent_simulator')
    return [analyze(r) for r in rows]


if __name__ == '__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file')
    parser.add_argument('--mode',choices=('main','diagnostic','coupled','balanced','responsive','pace','axis'),default='main')
    args=parser.parse_args()
    with open(args.file,encoding='utf8') as f:
        print(json.dumps(report([json.loads(line) for line in f],args.mode),allow_nan=False,indent=2))
