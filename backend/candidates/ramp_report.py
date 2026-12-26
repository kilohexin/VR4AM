"""Read-only analysis of balanced isolated J1 horizon and angular-cap trials."""
import json
import math
from statistics import mean
from candidates.chase_trials import profiles_for, scenarios, Scenario
from candidates.link_report import report


def load_matrix(files):
    rows=[]
    for path in files:
        with open(path,encoding='utf8') as f:
            block=[json.loads(line) for line in f]
        if not block or any(r['series']!='ramp' for r in block):
            raise ValueError('not_ramp')
        if not block[-1]['complete']:
            block.pop()  # Interrupted attempts remain on disk, never replace a completed run.
        rows.extend(block)
    jobs=[(p,s) for s in scenarios('ramp') for p in profiles_for('ramp')]
    expected=[(1,*j) for j in jobs]+[(2,*j) for j in reversed(jobs)]
    if [(r['round'],r['profile'],Scenario(**r['scenario'])) for r in rows]!=expected:
        raise ValueError('not_exact_two_rounds')
    return rows


def steps(row):
    cap=.50 if row['profile']=='cap50' else .31
    if row['j1_cap']!=cap:
        raise ValueError('wrong_j1_cap')
    plans=list(zip(row['plans'],row['decisions'],strict=True))
    for entry,yaw,_,gap,_,lead,_ in row['writes']:
        matched=[d for (t,_,p),d in plans if p and 0<=entry-t<.1
                 and p['joints'][0]==yaw and p['gap']==gap and p['lead']==lead]
        if len(matched)!=1:
            raise ValueError('ambiguous_plan')
        d=matched[0]
        a,b=(abs(yaw-d[key][0]) for key in ('actual','prior'))
        if max(a,b)>cap+1e-8 or max(a,b)*row['radius']>.200001:
            raise ValueError('excess_travel')
        yield a,b,d.get('adjustment',0.)


def shoulder(row):
    """Time and observed speed rebound during the first 180 to 120 mm crossing."""
    s=row['scenario']
    sign=s['sign']
    goal=s['start_yaw']+sign*s['span']
    r=row['radius']*1000
    data=[((goal-q)*sign*r,t,speed*r*sign) for t,q,speed,*_ in row['samples']]
    def cross(mm):
        for (x,t,v),(y,u,w) in zip(data,data[1:]):
            if y<=mm<x:
                f=(x-mm)/(x-y)
                return t+(u-t)*f,v+(w-v)*f
        raise ValueError('missing_crossing')
    start,a=cross(180)
    end,b=cross(120)
    values=[a]+[v for _,t,v in data if start<t<end]+[b]
    return (end-start)*1000,max(v-min(values[:i+1]) for i,v in enumerate(values)),min(values)


def extra_variation(row):
    """Central 60%, same 50 ms grid as cruise. Remove net speed change."""
    s=row['scenario']
    r=row['radius']*1000
    def crossing(fraction):
        goal=s['start_yaw']+s['sign']*s['span']*fraction
        for (t,q,*_), (u,p,*_) in zip(row['samples'],row['samples'][1:]):
            if (q-goal)*s['sign']<0<=(p-goal)*s['sign']:
                return t+(u-t)*(goal-q)/(p-q)
        raise ValueError('missing_cruise')
    start,end=crossing(.2),crossing(.8)
    speeds=[r*s['sign']*min(row['samples'],key=lambda x:abs(x[0]-start-i*.05))[2]
            for i in range(int((end-start)/.05)+1)]
    return (sum(abs(b-a) for a,b in zip(speeds,speeds[1:]))
            -abs(speeds[-1]-speeds[0]))/(len(speeds)-1)


def outstanding_at_release(row):
    """Chord to the last acknowledged J1 endpoint at release, and final error."""
    t=row['release']
    last=row['writes'][-1]
    if last[0]>=t:
        raise ValueError('post_release_target')
    for a,b in zip(row['samples'],row['samples'][1:]):
        if a[0]<=t<b[0]:
            yaw=a[1]+(t-a[0])/(b[0]-a[0])*(b[1]-a[1])
            def chord(q):
                return 2000*row['radius']*abs(math.sin((q-last[1])/2))
            return round(chord(yaw),2), round(chord(row['samples'][-1][1]),3)
    raise ValueError('release_not_bracketed')


def results(rows):
    for item in report(rows):
        selected=[r for r in rows if (r['round'],r['profile'])==(item['run'],item['profile'])]
        window=[shoulder(r) for r in selected if r['case']=='wide']
        item['extra_variation_50ms']=round(mean(extra_variation(r) for r in selected
                                               if r['case']=='wide'),2)
        item['zone_duration_ms'],item['zone_rebound'],item['zone_min_speed']=[
            round(mean(col),2) for col in zip(*window)]
        checks=[s for row in selected for s in steps(row)]
        item['over31']=sum(a>.310001 for a,_,_ in checks)
        item['adjusted']=sum(abs(x)>1e-9 for _,_,x in checks)
        item['max_angle']=round(max(a for a,_,_ in checks),5)
        item['max_prior']=round(max(b for _,b,_ in checks),5)
        item['dropped']=sum(len(r.get(k,())) for r in selected for k in ('late_reads','expired_slots'))
        item['release_to_last_mm']={str(r['release']):outstanding_at_release(r)
                                    for r in selected if r['case']=='peak_release'}
        item['max_release_sample_ms']=round(1000*max(b[0]-a[0] for r in selected
            if r['case']=='peak_release' for a,b in zip(r['samples'],r['samples'][1:])
            if a[0]<=r['release']<b[0]),2)
        intervals=[b[0]-a[0] for r in selected for a,b in zip(r['writes'],r['writes'][1:])]
        item['gaps200']=sum(x>.2 for x in intervals)
        item['max_interval_ms']=round(1000*max(intervals),1)
        item['wide_dt_ms']=round(1000*mean(b[0]-a[0] for r in selected if r['case']=='wide'
                                         for a,b in zip(r['writes'],r['writes'][1:])),1)
        yield item


if __name__=='__main__':
    import sys
    for result in results(load_matrix(sys.argv[1:])):
        print(json.dumps(result,allow_nan=False))
