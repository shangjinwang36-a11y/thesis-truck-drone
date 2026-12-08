"""TD-CPS 短时小测。三条分布、50 和 100 客户，同一起点、同一墙钟。

这不是正式实验。正式长档只在小测不错、中测差距明显之后再开。
对照是 TD-SynHGS 和 Q-original。Q-original 只关闭航次保留，其余共用层仍开。
"""
import argparse
import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["MKL_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import multiprocessing as mp
import pickle
import traceback
from concurrent.futures import ProcessPoolExecutor, as_completed
from unittest.mock import patch

from run_algorithm_comparison import digest, run_job
from run_fusion_offline import seed_start
from run_inshift_experiment import make_world
from run_stability_study import read, verify
from td_synhgs.fan_search import ComparisonSearch
from td_synhgs.formal import atomic_write, json_bytes
from td_synhgs.params import ROOT, load_params
from td_synhgs.routing import clear_route_cache
from td_synhgs.simulate import simulate
from td_synhgs.speeds import SpeedModel


SCREEN = (
    ("C101-50", 60),
    ("R101-50", 60),
    ("RC101-50", 60),
    ("C101-100", 61),
    ("R101-100", 61),
    ("RC101-100", 61),
)


def screen_one(case, day, base, rep, arm, start_hash, out):
    parent = out / case / f"d{day}" / f"r{rep}" / arm
    parent.mkdir(parents=True, exist_ok=True)
    data = (out / case / f"d{day}" / f"r{rep}" / "start.pkl").read_bytes()
    if digest(data) != start_hash:
        raise ValueError(f"Start bytes changed for {case}")
    atomic_write(parent / "start.pkl", data)
    method = "Fan-Q" if arm == "Q-original" else arm
    original = ComparisonSearch.__init__

    def initialize(solver, *args, **kwargs):
        original(solver, *args, **kwargs)
        if arm == "Q-original":
            solver.keep_sorties = False

    with patch.object(ComparisonSearch, "__init__", initialize):
        run_job((parent, case, day, rep), method, base, start_hash, (1,), False)
    world = make_world(case, day, load_params())
    dest = parent / method
    row = read(dest / "tier1.json")
    raw = (dest / "plan1.pkl").read_bytes()
    best = pickle.loads(raw)
    clear_route_cache()
    replay = simulate(best.plan, world, SpeedModel(world.params))
    audit = verify(best.plan, replay, world)
    if (row["start"] != start_hash or row["cap"] != base or digest(raw) != row["plan_sha"]
            or abs(row["cost"] - replay.raw_cost) > 1e-6 or not audit["feasible"]
            or audit["deliveries"] != len(world.customers)):
        raise ValueError(f"Cold replay failed for {case} {arm}")
    layer = row.get("shared_layer") or {}
    if arm == "Q-original":
        if layer.get("retain"):
            raise ValueError("Q-original left retention on")
        if not layer.get("joint_rebuild") or not layer.get("structural_restart") or not layer.get("road_insertion"):
            raise ValueError(f"Q-original dropped a shared operator other than retention: {layer}")
    elif arm in ("IGP-SALNS", "TD-CPS", "TD-SynHGS"):
        if not all(layer.get(name) for name in ("retain", "joint_rebuild", "road_insertion", "structural_restart")):
            raise ValueError(f"{arm} shared layer is not fully on: {layer}")
    return dict(
        case=case, day=day, arm=arm, cap=base, cost=row["cost"], best_at=row["time_to_best"],
        main_calls=row["main_calls"], plateau=row["plateau"], pulses=row.get("pulses"),
        steps=row.get("steps"), crossovers=row.get("crossovers"), start=start_hash,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag", default="offline-cps-s1")
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--seconds50", type=float, default=40)
    parser.add_argument("--seconds100", type=float, default=70)
    parser.add_argument("--cases", default="all")
    parser.add_argument("--arms", default="IGP-SALNS,TD-SynHGS,Q-original")
    args = parser.parse_args()
    wanted = None if args.cases == "all" else {item.strip() for item in args.cases.split(",") if item.strip()}
    arms = [item.strip() for item in args.arms.split(",") if item.strip()]
    cases = []
    for case, day in SCREEN:
        if wanted is not None and case not in wanted:
            continue
        base = args.seconds50 if case.endswith("-50") else args.seconds100
        cases.append((case, day, base))
    if not cases or not arms:
        raise SystemExit("no cases or arms")
    out = ROOT / "outputs" / args.tag
    out.mkdir(parents=True, exist_ok=True)
    starts = {}
    for case, day, _base in cases:
        folder = out / case / f"d{day}" / "r0"
        digest_hex = seed_start(folder, case, day, 0)
        starts[(case, day)] = digest_hex
        print(f"start {case} d{day} {digest_hex}", flush=True)
    spec = dict(
        tag=args.tag, kind="screen", cases=cases, arms=arms,
        rule=("Short equal wall clock. Same start bytes per case. "
              "TD-CPS kernel is the dual-rail couple pulse. "
              "Shared layer on for TD-CPS and TD-SynHGS. "
              "Q-original is Fan-Q with retention off. Not a formal run."),
    )
    atomic_write(out / "registration.json", json_bytes(spec))
    ctx = mp.get_context("fork")
    rows = []
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=ctx) as pool:
        futures = []
        for case, day, base in cases:
            for arm in arms:
                futures.append(pool.submit(
                    screen_one, case, day, base, 0, arm, starts[(case, day)], out,
                ))
        for future in as_completed(futures):
            try:
                row = future.result()
            except Exception:
                traceback.print_exc()
                raise
            rows.append(row)
            atomic_write(out / "partial.json", json_bytes(rows))
            print(
                f"{row['case']} {row['arm']} cap={row['cap']} cost={row['cost']:.2f} "
                f"best_at={row['best_at']:.1f} calls={row['main_calls']}",
                flush=True,
            )
    table = []
    for case, day, base in cases:
        block = {row["arm"]: row for row in rows if row["case"] == case}
        paper = block.get("IGP-SALNS")
        item = dict(case=case, cap=base, start=starts[(case, day)])
        if paper is not None:
            item["IGP-SALNS"] = paper["cost"]
            item["IGP-SALNS_best_at"] = paper["best_at"]
            item["IGP-SALNS_calls"] = paper["main_calls"]
        for arm, row in block.items():
            if arm == "IGP-SALNS":
                continue
            item[arm] = row["cost"]
            item[f"{arm}_best_at"] = row["best_at"]
            if paper is not None:
                item[f"{arm}_gap"] = row["cost"] - paper["cost"]
        rivals = [row["cost"] for arm, row in block.items() if arm != "IGP-SALNS"]
        item["beats_all"] = bool(paper is not None and rivals and paper["cost"] < min(rivals) - 1e-6)
        table.append(item)
    atomic_write(out / "summary.json", json_bytes(table))
    print(json_bytes(table).decode(), flush=True)
    won = sum(1 for item in table if item["beats_all"])
    print(f"SCREEN {won}/{len(table)} cases IGP-SALNS strictly cheaper", flush=True)


if __name__ == "__main__":
    main()
