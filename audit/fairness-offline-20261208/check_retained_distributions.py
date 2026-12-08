"""Small primary-time development check on fixed clustered and mixed shifts."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import pickle
from unittest.mock import patch

from check_saving_floor import RULE
from run_algorithm_comparison import digest, protocol, read, run_job, save_start
from run_inshift_experiment import make_world
from run_stability_study import verify
from td_synhgs.fan_search import ComparisonSearch
from td_synhgs.formal import atomic_write, json_bytes
from td_synhgs.params import ROOT, load_params
from td_synhgs.permutation import Decoder


OUT = ROOT/"outputs/retained_distributions"
CASES = [("C101-50",60,180),("RC101-100",61,600)]
ARMS = ["TD-SynHGS","Fan-Q","Q-original"]


def run(case,day,base,arm,spec):
    key = f"{case}_d{day}_r0"
    folder = OUT/key/arm
    start = spec["starts"][key]
    data = (OUT/key/"start.pkl").read_bytes()
    if digest(data)!=start:
        raise ValueError("Registered common start changed")
    atomic_write(folder/"start.pkl",data)
    method = "Fan-Q" if arm=="Q-original" else arm
    init = ComparisonSearch.__init__
    def initialize(solver,*args,**kwargs):
        init(solver,*args,**kwargs)
        solver.keep_sorties = arm=="Fan-Q"
    with patch.object(ComparisonSearch,"__init__",initialize):
        run_job((folder,case,day,0),method,base,start,(1,2),True)
    world = make_world(case,day,load_params())
    records = []
    for tier in (1,2):
        dest = folder/method
        row = read(dest/f"tier{tier}.json")
        raw = (dest/f"plan{tier}.pkl").read_bytes()
        state = (dest/f"state{tier}.pkl").read_bytes()
        best = pickle.loads(raw)
        if (row["start"]!=start or row["cap"]!=base*tier or abs(row["stage_seconds"]-base)>.5 or
                digest(raw)!=row["plan_sha"] or digest(state)!=row["state_sha"] or
                row["cost"]!=best.result.raw_cost or row["audit"]!=verify(best.plan,best.result,world)
                or row["audit"]["deliveries"]!=len(world.customers)):
            raise ValueError("Budget, incumbent or cold replay differs")
        if method=="Fan-Q" and pickle.loads(state).keep_sorties!=(arm=="Fan-Q"):
            raise ValueError("Unexpected Q decoder")
        records.append(dict(case=case,day=day,arm=arm,cap=row["cap"],cost=row["cost"],wall=row["stage_seconds"],
                            start=start,plan=row["plan_sha"],plateau=row["plateau"],best_at=row["time_to_best"]))
    if records[1]["cost"]>records[0]["cost"]:
        raise ValueError("Lost incumbent")
    return records


def require_retention_decoder():
    if "keep_sorties" not in Decoder.__init__.__code__.co_varnames:
        raise RuntimeError("Decoder does not accept flight retention")
    probe = ComparisonSearch("Fan-Q", 0)
    if not probe.keep_sorties or probe.distance != "road":
        raise RuntimeError("Fan-Q is not using the aligned decoder")


if __name__=="__main__":
    require_retention_decoder()
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--register-only",action="store_true")
    args=parser.parse_args()
    starts = {}
    for case,day,base in CASES:
        key = f"{case}_d{day}_r0"
        starts[key] = save_start((OUT/key,case,day,0))
    files=protocol("development",3)["files"]
    if files!=read(ROOT/"outputs/retained_comparison/registration.json")["files"]:
        raise ValueError("Different retained-move candidate")
    spec=dict(cases=CASES,arms=ARMS,rep=0,starts=starts,source=files,driver=digest(Path(__file__).read_bytes()),
              rule=RULE,comparison="Use three simultaneous arms per shift. Fan-Q keeps flights whose customers and recovery host stay together; Q-original strips them and rebuilds. Record both time levels. One start cannot establish a shift median. The decoder must actually read keep_sorties.")
    reg=OUT/"registration.json"
    if reg.exists() and reg.read_bytes()!=json_bytes(spec):
        raise ValueError("Different bounded study")
    atomic_write(reg,json_bytes(spec))
    if not args.register_only:
        results=[]
        with ProcessPoolExecutor(3) as pool:
            for case,day,base in CASES:
                work=[pool.submit(run,case,day,base,a,spec) for a in ARMS]
                for f in work:
                    records=f.result()
                    print(case,records[0]["arm"],[r["cost"] for r in records],flush=True)
                    results.extend(records)
        atomic_write(OUT/"verified.json",json_bytes(results))
