"""Evaluate timestamped estimates against separate evaluator-only truth.

JSONL rows: stamp_ns, xyz (m), quat_xyzw, valid (estimates only).
Both trajectories must be in the declared same reference frame, with a fixed
initial transform applied upstream, never a post-hoc best fit.
No interpolation across invalid estimates. Truth interpolation is bounded.
"""
import argparse
import bisect
import json
import math
import statistics
from pathlib import Path

def load(path):
    return [json.loads(l) for l in path.read_text().splitlines() if l.strip()]

def validate(rows, truth=False):
    previous=None
    for row in rows:
        t=row["stamp_ns"]
        if type(t) is not int or (previous is not None and t<=previous):
            raise ValueError("timestamps must strictly increase")
        previous=t
        if not truth and type(row.get("valid")) is not bool:
            raise ValueError("estimate validity required")
        if truth or row["valid"]:
            p,q=row["xyz"],row["quat_xyzw"]
            if len(p)!=3 or len(q)!=4 or not all(math.isfinite(v) for v in p+q):
                raise ValueError("invalid pose")
            if abs(math.sqrt(sum(v*v for v in q))-1)>1e-5:
                raise ValueError("quaternion not normalized")
    if not rows:
        raise ValueError("empty input")

def slerp(q,r,a):
    dot=sum(x*y for x,y in zip(q,r))
    if dot<0:
        r=[-x for x in r];dot=-dot
    dot=min(1.,max(-1.,dot))
    if dot>.9995:
        v=[(1-a)*x+a*y for x,y in zip(q,r)]
    else:
        ang=math.acos(dot)
        v=[(math.sin((1-a)*ang)*x+math.sin(a*ang)*y)/math.sin(ang) for x,y in zip(q,r)]
    norm=math.sqrt(sum(x*x for x in v))
    return [x/norm for x in v]

def interpolate(rows,times,t,max_gap):
    i=bisect.bisect_left(times,t)
    if i<len(times) and times[i]==t:
        return rows[i]
    if i==0 or i==len(times) or times[i]-times[i-1]>max_gap:
        return None
    a=(t-times[i-1])/(times[i]-times[i-1])
    left,right=rows[i-1],rows[i]
    return dict(xyz=[(1-a)*x+a*y for x,y in zip(left["xyz"],right["xyz"])],
                quat_xyzw=slerp(left["quat_xyzw"],right["quat_xyzw"],a))

def yaw(q):
    x,y,z,w=q
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))

def errors(est,truth,space):
    dim=2 if space=="se2" else 3
    d=math.dist(est["xyz"][:dim],truth["xyz"][:dim])
    q,r=est["quat_xyzw"],truth["quat_xyzw"]
    if space=="se2":
        dy=yaw(q)-yaw(r)
        ang=abs(math.atan2(math.sin(dy),math.cos(dy)))
    else:
        ang=2*math.acos(min(1.,abs(sum(x*y for x,y in zip(q,r)))))
    return d,ang

def evaluate(truth, estimates, *, space="se2", max_gap_ns=100_000_000,
             max_estimate_age_ns=100_000_000):
    if space not in ("se2","se3") or min(max_gap_ns,max_estimate_age_ns)<=0:
        raise ValueError("invalid evaluation options")
    validate(truth,True);validate(estimates)
    times=[r["stamp_ns"] for r in truth]
    etimes=[r["stamp_ns"] for r in estimates]
    dist,angle=[],[]
    unsupported_truth=0
    for row in estimates:
        if not row["valid"]:continue
        ref=interpolate(truth,times,row["stamp_ns"],max_gap_ns)
        if ref is None:
            unsupported_truth+=1;continue
        d,a=errors(row,ref,space);dist.append(d);angle.append(a)
    # Coverage on ground-truth sample grid: a missing publication cannot
    # artificially improve availability. No future estimate used.
    fresh=invalid=missing=0
    for t in times:
        i=bisect.bisect_right(etimes,t)-1
        if i<0 or t-etimes[i]>max_estimate_age_ns:
            missing+=1
        elif estimates[i]["valid"]:
            fresh+=1
        else:
            invalid+=1
    rmse=lambda v: math.sqrt(statistics.fmean(x*x for x in v)) if v else None
    return dict(space=space,estimate_samples=len(estimates),matched_valid_samples=len(dist),
                valid_samples_without_truth=unsupported_truth,truth_samples=len(times),
                valid_fraction=fresh/len(times),invalid_fraction=invalid/len(times),
                missing_fraction=missing/len(times),ate_rmse_m=rmse(dist),
                orientation_rmse_rad=rmse(angle),max_error_m=max(dist) if dist else None)

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--truth",type=Path,required=True)
    p.add_argument("--estimates",type=Path,required=True)
    p.add_argument("--space",choices=["se2","se3"],default="se2")
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    result=evaluate(load(a.truth),load(a.estimates),space=a.space)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2)+"\n")
if __name__=="__main__":main()
