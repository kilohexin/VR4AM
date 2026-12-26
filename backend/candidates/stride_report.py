"""Offline analysis. Read only complete paired rows, never simulator state."""
import json
import math
from statistics import mean
from candidates.link_report import report


def strides(row):
    # Across the approach, measure both changes in angular target spacing
    # and changes in target advance rate (SDK entry spacing can vary).
    writes=row['writes']
    sign=row['scenario']['sign']
    d,rates=[],[]
    for left,right in zip(writes,writes[1:]):
        if right[0]<1 or not .08<right[3]<.35:
            continue
        dt=right[0]-left[0]
        d.append(sign*(right[1]-left[1])*row['radius']*1000)
        rates.append(d[-1]/dt)
    def change(xs):
        return mean(abs(b-a) for a,b in zip(xs,xs[1:]))
    return change(d),change(rates)


def summarize(rows):
    for result in report(rows):
        subset=[r for r in rows if (r['round'],r['profile'])==(result['run'],result['profile'])]
        wide=[strides(r) for r in subset if r['case']=='wide']
        result['stride_change_mm'],result['rate_change_mmps']=[
            round(mean(values),2) for values in zip(*wide)]
        result['late_reads']=sum(len(r.get('late_reads',())) for r in subset)
        result['expired_slots']=sum(len(r.get('expired_slots',())) for r in subset)
        result['discarded_idle_reads']=sum(len(r.get('discarded_idle_reads',())) for r in subset)
        result['gaps_over_200ms']=sum(
            right[0]-left[0]>.200 for r in subset
            for left,right in zip(r['writes'],r['writes'][1:]))
        result['peak_budget_mm']=round(max(w[5] for r in subset for w in r['writes'])*1000,2)
        # Pure J1, constant radius and zero tool in this comparison only.
        result['at_j1_cap']=sum(math.isclose(w[6],2*r['radius']*math.sin(.31/2),abs_tol=1e-8)
                                for r in subset for w in r['writes'])
        result['changes']=sum(abs(d.get('adjustment',0))>1e-8 for r in subset for d in r['decisions'])
        result['phase_detail']=[(r['case'],r['scenario']['onset'] if r['case']=='turn' else r['release'],
                                len(r.get('late_reads',())),len(r.get('expired_slots',())))
                                for r in subset if r.get('late_reads') or r.get('expired_slots')]
        yield result


if __name__=='__main__':
    import sys
    rows=[]
    for name in sys.argv[1:]:
        with open(name,encoding='utf8') as source:
            part=[json.loads(line) for line in source]
        if not part or any(r.get('series')!='stride' or not r['complete'] for r in part[:-1]) or part[-1].get('series')!='stride':
            raise ValueError('unexpected_or_missing_trial')
        if not part[-1]['complete']:
            # Exclude the entire incomplete pair. compare() validates all
            # round, profile, direction, phase and waveform identities.
            part=part[:2*((len(part)-1)//2)]
        rows.extend(part)
    for result in summarize(rows):
        print(json.dumps(result,allow_nan=False))
