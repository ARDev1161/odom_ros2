"""Pure-Python deterministic experiment planning. No simulation success implied."""
import argparse
import hashlib
import itertools
import json
from pathlib import Path

def stable_id(record):
    return hashlib.sha256(json.dumps(record, sort_keys=True, separators=(",", ":")).encode()).hexdigest()[:20]

def masks(sources, mode):
    names = tuple(sorted(sources))
    full = frozenset(names)
    cases = {full, frozenset()}
    if mode == "exhaustive":
        cases.update(frozenset(c) for n in range(len(names)+1) for c in itertools.combinations(names,n))
    else:
        for s in names:
            cases.add(full-{s})
            cases.add(frozenset([s]))
        for order in (names, names[::-1]):
            for i in range(len(order)+1):
                cases.add(frozenset(order[i:]))
    return sorted((sorted(c) for c in cases), key=lambda c:(-len(c),c))

def build_plan(manifest, seeds, scenario="nominal", mode="smoke"):
    if seeds < 1 or seeds > 100:
        raise ValueError("seeds must be 1..100")
    if scenario not in manifest["scenarios"]:
        raise ValueError("unknown scenario")
    if mode not in ("smoke","exhaustive"):
        raise ValueError("unknown mode")
    records, evaluations = [], []
    for robot, spec in sorted(manifest["robots"].items()):
        for world in sorted(manifest["worlds"]):
            for seed in range(seeds):
                record = dict(robot=robot,world=world,seed=seed,scenario=scenario)
                record["dataset_id"] = stable_id(record)
                records.append(record)
                # Physical sources, not message names. Removing an IMU also
                # removes any producer derived from that same IMU.
                physical = sorted({p for parents in spec["sources"].values() for p in parents})
                for mask in masks(physical,mode):
                    enabled = sorted(s for s,p in spec["sources"].items() if set(p)<=set(mask))
                    evaluation = dict(dataset_id=record["dataset_id"],physical_enabled=mask,enabled=enabled)
                    evaluation["evaluation_id"] = stable_id(evaluation)
                    evaluations.append(evaluation)
    return dict(schema=1, status="planned", recordings=records,evaluations=evaluations)

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--manifest",type=Path,default=Path(__file__).with_name("manifest.json"))
    parser.add_argument("--seeds",type=int,default=1)
    parser.add_argument("--mode",choices=["smoke","exhaustive"],default="smoke")
    parser.add_argument("--scenario",default="nominal")
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    plan=build_plan(json.loads(args.manifest.read_text()),args.seeds,args.scenario,args.mode)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(plan,indent=2)+"\n")
    print(f'{len(plan["recordings"])} recordings, {len(plan["evaluations"])} evaluations; planned only')
if __name__=="__main__": main()
