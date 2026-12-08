"""Paired offline comparisons only. No online/formal jobs are submitted."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from hashlib import sha256
import json
from pathlib import Path
import pickle
from random import Random
from statistics import mean, median
from time import perf_counter

from run_stability_study import read, verify
from run_inshift_experiment import make_world
from td_synhgs.construct import aerial_count, build_plan
from td_synhgs.fan_search import ComparisonSearch
from td_synhgs.formal import atomic_write, json_bytes
from td_synhgs.rendezvous import RendezvousFusion
from td_synhgs.coupled_pulse import CoupledPulseSearch
from td_synhgs.hgs import HGSSearch
from td_synhgs.road_hgs import RoadHGSSearch
from td_synhgs.params import ROOT, load_params
from td_synhgs.routing import clear_route_cache
from td_synhgs.simulate import simulate
from td_synhgs.speeds import SpeedModel

HGS={"TD-SynHGS":"paired","HGS-prior-paired":"paired-original","HGS-fragment-only":"paired-fragments","HGS-no-splice":"paired-single","HGS-previous":"inherit"}
BENCHMARKS=("Fan-Q","ALNS-AW","SA")
HELD=tuple(range(21000,21010))


def digest(data):
    return sha256(data).hexdigest()


def protocol(phase,workers):
    hold=phase=="holdout"
    cases=[f"{g}-{n}" for g in (("C101","R101","RC101") if hold else ("R101",)) for n in (50,100)]
    paths=[*sorted((ROOT/"td_synhgs").glob("*.py")), ROOT/"configs/scenario.yaml",ROOT/"configs/paired_online_protocol.json",
           *sorted((ROOT/"data/solomon").glob("*.txt")),Path(__file__).resolve(),ROOT/"run_stability_study.py",
           ROOT/"run_inshift_experiment.py",ROOT/"audit_frozen_shifts.py",ROOT/"certify_comparison.py"]
    return dict(phase=phase,workers=workers,cases=cases,
                days=list(HELD if hold else (0,1)),starts=2 if phase=="screen" else 5,
                arms=["TD-RCF","TD-SynHGS",*BENCHMARKS] if hold else ["TD-RCF",*HGS,*BENCHMARKS],
                base_seconds={c:(180 if c.endswith("-50") else 600)/(4 if phase=="screen" else 1) for c in cases},
                tiers=[1,2],files={str(p.relative_to(ROOT)):digest(p.read_bytes()) for p in paths},
                planned_holdout_seeds=list(HELD),primary="median raw whole-shift cost over paired starts",
                gate="Both sizes cheaper than previous HGS at T and 2T, at least 3/4 days at 2T; both sizes cheaper than no-splice and Fan-Q at 2T. Every row cold-certified.",
                extension="Development and holdout: extend all arms and all starts on a day to 4T if any arm fails repeated stability at 2T. Keep 2T as primary.",
                advantage="Per case at 2T: at least 9/10 cheaper paired day medians and positive mean paired percentage saving against each claimed rival.",
                physical="one nominal speed model, simulator and cold independent ledger for every arm; shared road-meter insertion and relatedness on that network for every arm",
                wall_time="All arms return unused local time to native search under the original absolute deadline. The 8% reserve is an upper bound. SA has no permutation-refinement reserve.",
                adaptation="Paper method is TD-RCF (rendezvous-contract fusion). A contract names one light customer and a later stop of the same truck. It is opened only when drone flight time fits inside the truck's period-dependent travel time to that stop. Extend adds another customer within 4 kg while recovery slack remains. Dissolve returns a tight free-flow sortie to the truck. Commit only after full simulation improves the shift. TD-SynHGS keeps its population. Fan-Q keeps its Q-table. Q-original drops sortie retention only. Shared peel, append, rebind, joint rebuild and structural restart stay available to every arm.",
                uncertainty="seed-level paired relative savings; percentile paired bootstrap on ten held-out seeds only")


def save_start(job):
    folder,case,day,rep=job
    path=folder/"start.pkl"
    if path.exists():
        return digest(path.read_bytes())
    w=make_world(case,day,load_params())
    rng=Random(day+100003*rep)
    clear_route_cache()
    for _ in range(100):
        p=build_plan(w,"common",rng)
        r=simulate(p,w,SpeedModel(w.params))
        if r.feasible:
            verify(p,r,w)
            data=pickle.dumps(p,protocol=5)
            atomic_write(path,data)
            return digest(data)
    raise ValueError("No common feasible start")


def run_job(job,arm,base,start_hash,tiers=(1,2),extendible=True):
    folder,case,day,rep=job
    dest=folder/arm
    start_data=(folder/"start.pkl").read_bytes()
    if digest(start_data)!=start_hash:
        raise ValueError("Common start changed")
    p=pickle.loads(start_data)
    w=make_world(case,day,load_params())
    seed=day+100003*rep
    solver=None
    for tier in tiers:
        path=dest/f"tier{tier}.json"
        if path.is_file():
            saved=read(path)
            if saved["start"]!=start_hash or digest((dest/f"plan{tier}.pkl").read_bytes())!=saved["plan_sha"]:
                raise ValueError("Inconsistent completed job")
            continue
        previous = tier // 2
        if previous and solver is None:
            state=(dest/f"state{previous}.pkl").read_bytes()
            if digest(state)!=read(dest/f"tier{previous}.json")["state_sha"]:
                raise ValueError("Invalid resume state")
            solver=pickle.loads(state)
        clear_route_cache()
        begin=perf_counter()
        if solver is None:
            if arm in ("TD-RCF", "TD-ARF"):
                solver=RendezvousFusion(w,seed,start=p)
            elif arm == "TD-CPS":
                solver=CoupledPulseSearch(w,seed,start=p)
            elif arm in ("TD-SynHGS","HGS-fragment-only","HGS-no-splice","HGS-no-window-rebuild","HGS-no-launch-refinement","HGS-no-regret","HGS-no-seed-order","HGS-no-pair-education","HGS-unranked-pairs","HGS-no-shift-split","HGS-no-ground-education","HGS-no-immigration","HGS-no-route-merge","HGS-no-ground-air-exchange","HGS-pair-only"):
                solver=RoadHGSSearch(w,seed,variant=HGS.get(arm,"paired"),start=p)
                if arm=="HGS-no-window-rebuild":
                    solver.use_window_rebuild=False
                if arm=="HGS-no-launch-refinement":
                    solver.refine_departures=None
                if arm=="HGS-no-regret":
                    solver.use_regret_seed=False
                if arm=="HGS-no-seed-order":
                    solver.use_seed_order=False
                if arm=="HGS-no-pair-education":
                    solver.educate_incumbent=None
                if arm=="HGS-unranked-pairs":
                    solver.rank_pairs=False
                if arm=="HGS-no-shift-split":
                    solver.split_overtime=False
                if arm=="HGS-no-ground-education":
                    solver.ground_education=False
                if arm=="HGS-no-immigration":
                    solver.refresh_population=None
                if arm=="HGS-no-route-merge":
                    solver.use_merge=False
                if arm=="HGS-no-ground-air-exchange":
                    solver.use_exchange=False
                if arm=="HGS-pair-only":
                    solver.group_sizes=(2,)
            elif arm in HGS:
                solver=HGSSearch(w,seed,mu=25,lam=40,variant=HGS[arm],start=p)
            else:
                solver=ComparisonSearch(arm,seed,p)
        result=solver.advance(w,max(0.,(tier-previous)*base-(perf_counter()-begin)))
        elapsed=perf_counter()-begin
        log=verify(result.plan,result.result,w)
        record=solver.record
        plan=pickle.dumps(result,protocol=5)
        atomic_write(dest/f"plan{tier}.pkl",plan)
        state_sha=None
        if tier==1 or (tier==2 and extendible):
            state=pickle.dumps(solver,protocol=5)
            atomic_write(dest/f"state{tier}.pkl",state)
            state_sha=digest(state)
        row=dict(case=case,day=day,repeat=rep,arm=arm,tier=tier,cap=tier*base,start=start_hash,
                 cost=result.result.raw_cost,feasible=log["feasible"],audit=log,air=aerial_count(result.plan),
                 active_trucks=sum(bool(tr.assigned_customers()) for tr in result.plan.trucks),
                 sorties=sum(len(tr.sorties) for tr in result.plan.trucks),
                 multi_sorties=sum(len(f.customers)>1 for tr in result.plan.trucks for f in tr.sorties),
                 seconds=record.elapsed,stage_seconds=elapsed,local_seconds=record.local_seconds,
                 returned_seconds=record.returned_seconds,returned_main_calls=record.returned_main_calls,
                 time_to_best=record.best_at,main_calls=record.main_calls,local_calls=record.local_calls,
                 plateau=record.plateau(),plan_sha=digest(plan),state_sha=state_sha)
        if hasattr(solver,"seed_order_changes"):
            row["seed_order_changes"]=solver.seed_order_changes
        row["blocks"]=record.points
        row["improvements"]=record.improvements
        for field in ("crossovers","joint_calls","shared_restarts","pulses","proxy_skips","forced_air","child_records","component_trials","component_improvements","component_records",
                      "splice_trials","splice_constructed","splice_feasible",
                      "splice_beats_parents","splice_records","decodes","steps","hg_decodes","hg_children",
                      "restart_count","refinements","pair_trials","pair_passes","pair_gain","overtime_seeds_changed","ground_gain",
                      "window_trials","window_gain","launch_trials","launch_gain","immigrant_attempts","immigrants_kept","immigrant_records","merged_members","exchange_gain"):
            if hasattr(solver,field):
                row[field]=getattr(solver,field)
        if hasattr(solver,"actions"):
            row["actions"]=dict(solver.actions)
            row["states"]=len(solver.table)
        if hasattr(solver,"shared_layer"):
            row["shared_layer"]=solver.shared_layer()
        atomic_write(path,json_bytes(row))
    return case,day,rep,arm


def repeat_stable(rows):
    costs=[r["cost"] for r in rows]
    return (len(rows)==5 and all(r["plateau"] and r["feasible"] for r in rows)
            and max(costs)-min(costs)<=.005*min(costs))


def summarize(out,proto,extensions=()):
    comparisons=[]
    for case in proto["cases"]:
        for day in proto["days"]:
            tiers=[*proto["tiers"],4] if (case,day) in extensions else proto["tiers"]
            for tier in tiers:
                methods={}
                hashes=set()
                for arm in proto["arms"]:
                    rows=[read(out/case/f"seed{day}"/f"r{i}"/arm/f"tier{tier}.json") for i in range(proto["starts"])]
                    hashes.add(tuple(r["start"] for r in rows))
                    costs=[r["cost"] for r in rows]
                    if not all(r["feasible"] for r in rows):
                        raise ValueError(f"Uncertified result on {case}, day {day}, arm {arm}")
                    methods[arm]=dict(median=median(costs),best=min(costs),worst=max(costs),
                                      stable=repeat_stable(rows),feasible=sum(r["feasible"] for r in rows),
                                      run_plateaus=sum(r["plateau"] for r in rows))
                if len(hashes)!=1 or len(set(next(iter(hashes))))!=proto["starts"]:
                    raise ValueError("Paired trials must have distinct matched starts")
                comparisons.append(dict(case=case,day=day,tier=tier,methods=methods))
    summary=[]
    for case in proto["cases"]:
        for tier in sorted({r["tier"] for r in comparisons if r["case"]==case}):
            values=[r["methods"] for r in comparisons if r["case"]==case and r["tier"]==tier]
            for rival in proto["arms"][1:]:
                diffs=[v[rival]["median"]-v["TD-SynHGS"]["median"] for v in values]
                rel=[100*d/v[rival]["median"] for d,v in zip(diffs,values)]
                item=dict(case=case,tier=tier,rival=rival,wins=sum(d>0 for d in diffs),ties=diffs.count(0.),
                          days=len(diffs),mean_saved_yuan=mean(diffs),mean_saved_percent=mean(rel),
                          paired_percent_range=[min(rel),max(rel)])
                if len(rel)>=10:
                    item["cost_advantage"]=(item["wins"]>=9 and mean(rel)>0)
                    item["both_repeat_stable"]=all(v[rival]["stable"] and v["TD-SynHGS"]["stable"] for v in values)
                    rng=Random(512)
                    boot=sorted(mean(rng.choices(rel,k=len(rel))) for _ in range(10000))
                    item["bootstrap_95_percent"]=[boot[249],boot[9749]]
                summary.append(item)
    gate=False
    if proto["phase"]=="development":
        old=[r for r in summary if r["rival"]=="HGS-previous" and r["tier"] in (1,2)]
        direct=[r for r in summary if r["rival"] in ("HGS-no-splice","Fan-Q") and r["tier"]==2]
        gate=(len(old)==4 and len(direct)==4 and all(r["mean_saved_yuan"]>0 for r in old+direct)
              and sum(r["wins"] for r in old if r["tier"]==2)>=3)
    atomic_write(out/"report.json",json_bytes(dict(days=comparisons,summary=summary,development_gate=gate)))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--phase",choices=("screen","development","holdout"),required=True)
    parser.add_argument("--tag",required=True)
    parser.add_argument("--workers",type=int,default=16)
    args=parser.parse_args()
    root=ROOT/"outputs"/"algorithm_comparison"/args.tag
    out=root/args.phase
    proto=protocol(args.phase,args.workers)
    if args.phase=="holdout":
        dev=root/"development"
        certificate=read(dev/"certificate.json")
        if (not read(dev/"report.json")["development_gate"] or read(dev/"protocol.json")["files"]!=proto["files"]
                or certificate["protocol_sha256"]!=digest((dev/"protocol.json").read_bytes())
                or certificate["report_sha256"]!=digest((dev/"report.json").read_bytes())):
            raise ValueError("Frozen development improvement required before held-out testing")
    reg=out/"protocol.json"
    if reg.exists() and read(reg)!=proto:
        raise ValueError("Existing experiment has different code or settings; choose a new tag")
    atomic_write(reg,json_bytes(proto))
    jobs=[(out/c/f"seed{d}"/f"r{i}",c,d,i) for c in proto["cases"] for d in proto["days"] for i in range(proto["starts"])]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        hashes=list(pool.map(save_start,jobs))
        tasks=[(j,arm,proto["base_seconds"][j[1]],h) for j,h in zip(jobs,hashes) for arm in proto["arms"]]
        Random(901).shuffle(tasks)
        extendible=args.phase!="screen"
        for f in as_completed([pool.submit(run_job,*task,extendible=extendible) for task in tasks]):
            print(*f.result(),flush=True)
        extensions=set()
        if extendible:
            for case in proto["cases"]:
                for day in proto["days"]:
                    if any(not repeat_stable([read(out/case/f"seed{day}"/f"r{i}"/arm/"tier2.json")
                                              for i in range(proto["starts"])]) for arm in proto["arms"]):
                        extensions.add((case,day))
            for f in as_completed([pool.submit(run_job,*task,tiers=(4,)) for task in tasks
                                   if (task[0][1],task[0][2]) in extensions]):
                print("4T",*f.result(),flush=True)
    summarize(out,proto,extensions)
    from certify_comparison import certify
    certificate=certify(out)
    print("Verified endpoints:",certificate["cold_replayed"],flush=True)


if __name__=="__main__":
    main()
