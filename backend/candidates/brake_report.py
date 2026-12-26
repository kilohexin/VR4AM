"""Paired release, response, sustained speed and same-waveform comparisons."""
from collections import defaultdict
import json
from statistics import mean
from candidates.staged_report import compare


def report(rows):
    series=rows[0]["series"]
    results=compare(rows,series)
    totals=defaultdict(list)
    for row in results:
        if row['case']=='turn' and row['reverse_ms'] is None:
            raise ValueError("reverse_missing")
        for n in (row['run'],0):
            totals[(n,row['profile'])].append(row)
    def stats(rs):
        data={}
        for name,key in (("wide","cruise_mmps"),("wide","to20_ms"),("wide","mean_speed_change_50ms"),
                         ("wide","gap_one_second_mm"),("peak_release","residual_mm"),
                         ("turn","reverse_ms"),("turn","aligned_forward_mm")):
            v=[r[key] for r in rs if r['case']==name]
            data[key]=round(mean(v),1)
            if key in ('aligned_forward_mm','residual_mm'):
                data[key+'_max']=round(max(v),1)
        data['full']=sum(r['full200'] for r in rs)
        data['max_lead']=max(r['max_lead_mm'] for r in rs)
        return data
    return [(n,p,stats(rs)) for (n,p),rs in sorted(totals.items())]


if __name__=="__main__":
    import sys
    with open(sys.argv[1],encoding="utf8") as src:
        for n,p,data in report([json.loads(s) for s in src]):
            print(n,p,*data.values())
