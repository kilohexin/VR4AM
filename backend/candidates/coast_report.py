"""Audit paired full-speed trajectories from local JSONL. No network access."""
import argparse
import json
import math
from statistics import mean

from candidates.staged_report import compare
from candidates.chase_trials import Scenario, input_at


def _at(samples,t,index):
    for a,b in zip(samples,samples[1:]):
        if a[0]<=t<=b[0]:
            return a[index]+(t-a[0])*(b[index]-a[index])/(b[0]-a[0])
    raise ValueError("missing_phase_sample")


def tracking(row):
    """Compare the original hand waveform with measured J1 on the hand clock."""
    c=Scenario(**row['scenario'])
    errors=[]
    for i in range(1,141):
        t=i*.020
        wanted=c.start_yaw+input_at(c,t)[0]
        errors.append(abs(wanted-_at(row['samples'],t,1))*row['radius']*1000)
    return dict(arc_error_mean_mm=round(mean(errors),1),
                arc_error_max_mm=round(max(errors),1),arc_error_1s_mm=round(errors[49],1))


def first_update(row,t):
    """A frame exactly at the turn has not yet moved back."""
    for w,i in zip(row['writes'],row['hand_frames'],strict=True):
        if w[0]>=t:
            return dict(first_frame_ms=round(i*20-t*1000),
                        first_post_turn_lead_mm=round(w[5]*1000,1))
    raise ValueError("missing_update")


def phase_metrics(row):
    c=row['scenario']
    if row['case']=='wide':
        return tracking(row)
    turn=row['case']=='turn'
    t=c['onset'] if turn else c['end']
    scale=c['sign']*row['radius']*1000
    samples=row['samples']
    last=next(w for w in reversed(row['writes']) if w[0]<t)
    origin=_at(samples,t,1)
    result=dict(event_ms=round(t*1000),event_mmps=round(_at(samples,t,2)*scale,1),
                pending_chord_mm=round(abs(2*scale*math.sin((last[1]-origin)*.5)),1),
                last_write_age_ms=round((t-last[0])*1000,1))
    if not turn:
        return result

    # A submitted waypoint behind feedback is observable. The controller's
    # internal takeover time is not. Keep these timestamps distinct.
    first=next((w for w in row['writes'] if w[0]>=t and
                (w[1]-_at(samples,w[0],1))*scale < 0),None)
    if first is None:
        raise ValueError("no_reverse_waypoint")
    peak=max((s for s in samples if t<=s[0]<=c['end']),key=lambda s:s[1]*scale)
    before=(_at(samples,first[0],1)-origin)*scale
    drift=max([0.]+[(w[1]-first[1])*scale for w in row['writes'] if first[0]<w[0]<=peak[0]])
    result.update(command_delay_ms=round(1000*(first[0]-t),1),
                  before_command_mm=round(before,1),goal_drift_mm=round(drift,1),
                  after_command_mm=round((peak[1]-origin)*scale-before,1))
    return result


def paired(results,profile="coast"):
    groups={}
    for d in results:
        key=(d["run"],tuple(sorted(d['scenario'].items())))
        group=groups.setdefault(key,{})
        if d["profile"] in group:
            raise ValueError("duplicate_profile")
        group[d["profile"]]=d
    if not groups or any(set(g)!={"medium",profile} for g in groups.values()):
        raise ValueError("incomplete_pairs")
    return [(g["medium"],g[profile]) for g in groups.values()]


def audit(rows,series="coast"):
    results=compare(rows,series)
    for d,row in zip(results,rows,strict=True):
        if d['case']=='turn' and d['reverse_ms'] is None:
            raise ValueError('missing_reversal')
        d.update(phase_metrics(row))
        if d['case']=='turn':
            d.update(first_update(row,d['scenario']['onset']))
    return paired(results,series)


def summary(pairs):
    fields=dict(wide=('cruise_mmps','gap_one_second_mm','arc_error_1s_mm','arc_error_mean_mm',
                      'arc_error_max_mm','to20_ms','mean_speed_change_50ms',
                      'terminal_rebound_mmps','terminal_stall_ms'),
                peak_release=('event_mmps','last_write_age_ms','pending_chord_mm','residual_mm'),
                turn=('event_mmps','command_delay_ms','before_command_mm','after_command_mm',
                      'aligned_forward_mm','reverse_ms','goal_drift_mm'))
    for case,names in fields.items():
        selected=[pair for pair in pairs if pair[0]['case']==case]
        for phase in [None]+sorted({a['event_ms'] for a,b in selected if 'event_ms' in a}):
            group=[p for p in selected if phase is None or p[0]['event_ms']==phase]
            yield dict(case=case,phase_ms=phase,pairs=len(group),
                       means={name:[round(mean(p[i][name] for p in group),2) for i in (0,1)]
                              for name in names})


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file")
    parser.add_argument("--series",choices=("coast","glide"),default="coast")
    parser.add_argument("--detail",action="store_true")
    args=parser.parse_args()
    with open(args.file,encoding="utf8") as stream:
        pairs=audit([json.loads(line) for line in stream],args.series)
    print(json.dumps(pairs if args.detail else list(summary(pairs)),allow_nan=False,indent=2))
