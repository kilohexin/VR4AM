"""Offline report for a complete 2-round staged chase comparison."""
import argparse
import json
from statistics import mean

from candidates.chase_trials import summarize


def aligned_turn(samples,radius,turn,release,sign=1):
    """Forward arc after the actual hand reversal, interpolating its time."""
    for left,right in zip(samples,samples[1:]):
        if left[0]<=turn<right[0]:
            f=(turn-left[0])/(right[0]-left[0])
            start=sign*(left[1]+f*(right[1]-left[1]))
            peak=max(sign*s[1] for s in samples if turn<=s[0]<=release)
            return max(0.,peak-start)*radius*1000
    raise ValueError("missing_turn")


def validate_activation(row):
    """Count only sent full-budget targets matched to their own plan."""
    count=0
    plans=list(zip(row['plans'],row['decisions'],strict=True))
    used=set()
    for entry,q,_,gap,_,lead,_ in row['writes']:
        pairs=[(i,proposal,d) for i,((t,_,proposal),d) in enumerate(plans)
               if proposal is not None and 0<=entry-t<.100
               and q==proposal['joints'][0] and lead==proposal['lead'] and gap==proposal['gap']]
        if len(pairs)!=1 or pairs[0][0] in used:
            raise ValueError('unmatched_plan')
        idx,p,d=pairs[0]
        used.add(idx)
        if lead>.160000001 and row.get('profile')=='confirmed':
            previous=d.get('previous_used')
            if not previous or previous[1]<=.40 or not 0<d['feedback_start']-previous[0]<=.15+1e-9:
                raise ValueError('unqualified_previous')
        if lead>.160000001:
            if not (d['sustained'] and d['stage_age']>.340 and
                    p['closing']>.30 and gap>.50):
                raise ValueError('unqualified_boost')
        if lead>=.200-1e-9:
            if not (d['stage_age']>=.47-1e-5 and p['closing']>=.45-1e-5 and gap>=.585-1e-5):
                raise ValueError('unqualified_full')
            count+=1
    return count


def compare(rows,series):
    results=summarize(rows,series)
    for d,r in zip(results,rows,strict=True):
        c=d['scenario']
        if d['profile']!='axis' and validate_activation(r)!=d['full200']:
            raise ValueError('inconsistent_activation')
        if c['case']=='turn':
            d['aligned_forward_mm']=round(aligned_turn(r['samples'],r['radius'],c['onset'] if series in ('coast','glide','brake','cruise','sprint','link','near','stride','ramp') else .50,c['end'],c['sign']),1)
        d['first_lead_mm']=round(r['writes'][0][5]*1000,1)
        d['last_write_age_ms']=round((r['release']-r['writes'][-1][0])*1000,1)
    return results


def table(results):
    """Summarize only matched gestures; never mix release times or sweep rates."""
    groups={}
    for d in results:
        c=d['scenario']
        key=(c['case'],c['sweep_duration'],c['span'],c['end'],d['profile'])
        groups.setdefault(key,[]).append(d)
    for (case,duration,span,end,profile),values in groups.items():
        metrics={}
        for key in ('first_lead_mm','cruise_mmps','gap_one_second_mm',
                    'to20_ms','mean_speed_change_50ms','terminal_rebound_mmps',
                    'terminal_stall_ms','aligned_forward_mm','reverse_ms','residual_mm'):
            if values[0].get(key) is not None:
                metrics[key]=round(mean(v[key] for v in values),2)
        yield dict(case=case,duration=duration,span=span,release=end,profile=profile,
                   n=len(values),full=sum(v['full200'] for v in values),
                   max_interval_ms=max(v['max_gap_ms'] for v in values),**metrics)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('series',choices=('stage','medium','traverse','across','confirmation','coast','glide','finish','brake','cruise','sprint'))
    parser.add_argument('file')
    parser.add_argument('--detail',action='store_true')
    args=parser.parse_args()
    with open(args.file,encoding='utf8') as source:
        results=compare([json.loads(line) for line in source],args.series)
    print(json.dumps(results if args.detail else list(table(results)),indent=2,allow_nan=False))
