"""Deterministic, mirrored hand traces for isolated simulator comparisons."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Scenario:
    case: str
    sign: int
    end: float
    onset: float = 1.10
    sweep_duration: float | None = None
    start_yaw: float = 0.
    span: float = 1.52


def profiles_for(series):
    if series=="ramp":
        return ("field","ramp","cap50")
    if series=="stride":
        return ("field","stride")
    if series=="near":
        return ("field","near")
    if series=="link":
        return ("field","link")
    if series in ("cruise","sprint"):
        return ("glide",series)
    if series=="brake":
        return ("glide","brake")
    if series=="finish":
        return ("glide","finish")
    if series=="glide":
        return ("medium","glide")
    if series=="coast":
        return ("medium","coast")
    if series=='confirmation':
        return ('medium','confirmed')
    if series in ('medium','across'):
        return ('axis','medium')
    if series=='phase':
        return ('axis',)
    if series in ('stage','traverse'):
        return ('axis','staged')
    return ('axis','reserve')


def scenarios(series):
    if series in ("stride","ramp"):
        return scenarios("near")
    if series=="near":
        # A late reversal and release inside the affected approach window.
        return scenarios("link")+[
            Scenario('turn',1,3.92,onset=2.32,start_yaw=-1.2,span=2.4),
            Scenario('peak_release',1,2.32,start_yaw=-1.2,span=2.4)]
    if series=="link":
        jobs=[]
        for sign,t in ((1,2.),(-1,.80)):
            origin=dict(start_yaw=-1.20*sign,span=2.40)
            jobs.extend([Scenario("wide",sign,5.,**origin),
                         Scenario("turn",sign,t+1.6,onset=t,**origin),
                         Scenario("peak_release",sign,t,**origin)])
        return jobs
    if series in ("cruise","sprint"):
        return scenarios("brake")
    if series=="brake":
        return [s for s in scenarios("glide") if s.case=="wide" or
                (s.onset if s.case=="turn" else s.end) in (.70,.80,.92,1.04)]
    if series=="finish":
        return [s for s in scenarios("coast") if s.case=="wide"]
    if series=="glide":
        return scenarios("coast")
    if series=="coast":
        # Identical pose, input prefix and turn rate within each pair.
        # Alternate directions across phases and reverse job order on pass two.
        jobs=[]
        for sign,phases in ((1,(.70,.86,1.04)),(-1,(.74,.80,.92))):
            origin=dict(start_yaw=-1.20*sign,span=2.40)
            jobs.append(Scenario("wide",sign,5.,**origin))
            for t in phases:
                jobs.extend([Scenario("peak_release",sign,t,**origin),
                             Scenario("turn",sign,t+1.6,onset=t,**origin)])
        return jobs
    if series=="confirmation":
        return scenarios("across")+[Scenario("peak_release",sign,.81,start_yaw=-1.20*sign,span=2.40)
                                    for sign in (1,-1)]
    if series in ('stage','medium'):
        return scenarios('burst')+scenarios('reserve')
    if series in ("traverse","across"):
        return [Scenario(case,sign,end,start_yaw=-1.20*sign,span=2.40)
                for sign in (1,-1) for case,end in (("wide",5.),("peak_release",.70))]
    if series == "phase":
        return [Scenario("mixed", sign, 4., onset)
                for onset in (.98, 1.10, 1.24) for sign in (1,-1)]
    if series == "burst":
        return [Scenario(case,sign,end,sweep_duration=.30) for sign in (1,-1)
                for case,end in (("wide",4.2),("peak_release",.36))]
    if series == "reserve":
        return [Scenario("wide",1,4.2),Scenario("wide",-1,4.2),
                Scenario("peak_release",1,.46),Scenario("peak_release",1,.60),
                Scenario("peak_release",-1,.76),Scenario("peak_release",-1,.87),
                Scenario("turn",1,1.4),Scenario("turn",-1,1.4),
                Scenario("release",1,.70),Scenario("long",1,4.)]
    raise ValueError("unknown_series")


def input_at(c,t):
    if c.case=="turn" and c.start_yaw:
        forward=min(c.span,2.8*min(t,c.onset))
        back=min(.55,max(0.,t-c.onset)*1.10)
        return c.sign*(forward-back),0.,0.
    if c.case == "mixed":
        a=min(1.,t/.54)
        b=min(1.,max(0.,(t-c.onset)/.65))
        return c.sign*1.52*a, .035*a-.10*b, .030*a+.053*b
    if c.case in ("wide","peak_release"):
        rate = c.span/c.sweep_duration if c.sweep_duration else 2.8
        return c.sign*min(c.span,rate*t),0.,0.
    if c.case in ("turn","release","long"):
        yaw = min(1.10, t*2.2)
        if c.case=="turn":
            yaw -= min(.55,max(0.,t-.50)*1.10)
        return c.sign*yaw,0.,0.
    raise ValueError("unknown_input")


def signed_samples(samples,sign):
    if sign not in (-1,1):
        raise ValueError('invalid_sign')
    return [[t,sign*yaw,sign*v,x,y,z] for t,yaw,v,x,y,z in samples]


def check_frames(trace,row):
    from math import isfinite
    for w,index in zip(row['writes'],row['hand_frames'],strict=True):
        if type(index) is not int or index<0:
            raise ValueError('invalid_index')
        age=w[0]-index*.02
        if not 0<=age<.100 or not isfinite(w[2]) or abs(w[2]-input_at(trace,index*.02)[0])>1e-8:
            raise ValueError('input_mismatch')


def outstanding(row,t):
    """Distance along J1 to the last issued endpoint, not a stop prediction."""
    samples=row['samples']
    if not samples[0][0]<=t<=samples[-1][0]:
        raise ValueError('missing_feedback')
    target=next((w[1] for w in reversed(row['writes']) if w[0]<=t),None)
    if target is None:
        raise ValueError('missing_target')
    for a,b in zip(samples,samples[1:]):
        if a[0]<=t<=b[0]:
            yaw=a[1]+(b[1]-a[1])*(t-a[0])/(b[0]-a[0])
            return abs(target-yaw)*row['radius']*1000
    raise ValueError('missing_interval')


def terminal_metrics(samples,goal,radius):
    """Largest speed recovery and total near-zero time with 20-160 mm to go.

    Compare positive-direction angular speed on a common 10 ms grid
    with linear interpolation. Don't count the final settling window.
    """
    from math import ceil
    low = float("inf")
    rebound = stall = 0.
    for left,right in zip(samples,samples[1:]):
        for tick in range(ceil(left[0]*100),ceil(right[0]*100)):
            f=(tick*.010-left[0])/(right[0]-left[0])
            remaining=(goal-left[1]-f*(right[1]-left[1]))*radius
            if remaining<=.020:
                return dict(terminal_rebound_mmps=round(rebound,1), terminal_stall_ms=stall)
            if remaining<=.160:
                speed=(left[2]+f*(right[2]-left[2]))*radius*1000
                low=min(low,speed)
                rebound=max(rebound,speed-low)
                if abs(speed)<10.:
                    stall+=10
    # A final sample may be the first one inside 20 mm.
    if (goal-samples[-1][1])*radius>.020:
        raise ValueError('missing_terminal_window')
    return dict(terminal_rebound_mmps=round(rebound,1), terminal_stall_ms=stall)


def summarize(rows, series):
    """Pair by exact waveform, direction, release time and round."""
    from collections import Counter
    from candidates.chase_results import analyze

    profiles = profiles_for(series)
    expected = Counter((n,p,c) for n in (1,2) for p in profiles for c in scenarios(series))
    if Counter((r['round'],r['profile'],Scenario(**r['scenario'])) for r in rows)!=expected:
        raise ValueError("incomplete_or_duplicate_matrix")
    if len({r["image"] for r in rows})!=1:
        raise ValueError("inconsistent_simulator")
    output=[]
    for r in rows:
        c=Scenario(**r["scenario"])
        if r["series"]!=series or r["case"]!=c.case or r["release"]!=c.end:
            raise ValueError("scenario_mismatch")
        if series!='phase' or 'hand_frames' in r:
            check_frames(c,r)
        # Reflect J1 only. The two physical TCP trajectories need not be
        # mirror images because the tool has a fixed offset.
        samples=signed_samples(r['samples'],c.sign)
        if c.start_yaw:
            if abs(r["samples"][0][1]-c.start_yaw)>.002:
                raise ValueError('incorrect_origin')
            for s in samples:
                s[1]-=c.sign*c.start_yaw
        d=analyze(dict(r,samples=samples))
        if c.case in ('long','wide'):
            goal=1.1 if c.case=='long' else c.span
            d.update(terminal_metrics(samples,goal,r["radius"]))
        if c.case=="mixed":
            d.pop('unrebased_error_mm')  # historical value assumes positive yaw
            trough=[v*(x*x+y*y)**.5*1000 for t,_,v,x,y,_ in samples
                    if c.onset+.10<=t<=c.onset+.60]
            if not trough:
                raise ValueError('missing_shifted_window')
            d['min_return_sweep_mmps']=round(min(trough),1)
        elif c.case=="wide":
            # Include every 10 ms between 400 and 900 ms for identical time weighting.
            arc=[outstanding(r,i/100.) for i in range(40,91)]
            d['outstanding_max_mm']=round(max(arc),1)
            d['outstanding_mean_mm']=round(sum(arc)/len(arc),1)
        elif c.case in ('peak_release','release'):
            d['at_release_arc_mm']=round(outstanding(r,c.end),1)
        output.append(dict(d,scenario=r["scenario"]))
    return output


if __name__ == "__main__":
    import argparse
    import json
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("series",choices=("phase","reserve","burst","stage","traverse","medium","across","confirmation","coast","glide"))
    parser.add_argument("file")
    args=parser.parse_args()
    with open(args.file,encoding='utf8') as stream:
        print(json.dumps(summarize([json.loads(line) for line in stream],args.series),
                         allow_nan=False,indent=2))
