"""同起点离线融合重跑。标签 offline-fusion-20261208。

本文方法是 TD-CPS。TD-SynHGS、Fan-Q、Q-original 是对照。
起点字节沿用 fairness-fixed-20261208 的 start.pkl。Q-original 只关闭航次保留。
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import multiprocessing as mp
import pickle
import traceback
from pathlib import Path
from shutil import copyfile
from statistics import median
from unittest.mock import patch

from run_algorithm_comparison import digest, run_job, save_start
from run_inshift_experiment import make_world
from run_stability_study import read, verify
from td_synhgs.fan_search import ComparisonSearch
from td_synhgs.formal import atomic_write, json_bytes
from td_synhgs.params import ROOT, load_params


TAG = "offline-fusion-20261208"
CASES = [("C101-50", 60, 180), ("RC101-100", 61, 600)]
ARMS = ["TD-CPS", "TD-SynHGS", "Fan-Q", "Q-original"]
PAPER = "TD-CPS"
PREVIOUS = {
    ("C101-50", 60, 0): "780455ca9c46d382cc470ece711a82adc2e05b1f1fb695e461f01e2547860574",
    ("RC101-100", 61, 0): "35cf040fe1e02b280b480604f1a6d9ee2fac3ba7e57328b9f626960116c7defd",
}
FAIRNESS_COSTS = {
    ("C101-50", 360, "TD-SynHGS"): 255.87,
    ("C101-50", 360, "Fan-Q"): 514.76,
    ("C101-50", 360, "Q-original"): 310.75,
    ("RC101-100", 1200, "TD-SynHGS"): 576.90,
    ("RC101-100", 1200, "Fan-Q"): 1354.70,
    ("RC101-100", 1200, "Q-original"): 701.80,
}


def parent_of(out, case, day, rep, arm):
    return out / case / f"d{day}" / f"r{rep}" / arm


def seed_start(folder, case, day, rep):
    folder.mkdir(parents=True, exist_ok=True)
    source = ROOT / "results" / "fairness-fixed-20261208" / case / f"d{day}" / f"r{rep}" / "start.pkl"
    dest = folder / "start.pkl"
    if source.is_file() and not dest.exists():
        copyfile(source, dest)
    return save_start((folder, case, day, rep))


def execute(case, day, base, rep, arm, start_hash, out):
    parent = parent_of(out, case, day, rep, arm)
    parent.mkdir(parents=True, exist_ok=True)
    data = (out / case / f"d{day}" / f"r{rep}" / "start.pkl").read_bytes()
    if digest(data) != start_hash:
        raise ValueError(f"Start bytes changed for {case} d{day} r{rep}")
    atomic_write(parent / "start.pkl", data)
    method = "Fan-Q" if arm == "Q-original" else arm
    original = ComparisonSearch.__init__

    def initialize(solver, *args, **kwargs):
        original(solver, *args, **kwargs)
        if arm == "Q-original":
            solver.keep_sorties = False

    with patch.object(ComparisonSearch, "__init__", initialize):
        run_job((parent, case, day, rep), method, base, start_hash, (1, 2), True)
    world = make_world(case, day, load_params())
    records = []
    for tier in (1, 2):
        dest = parent / method
        row = read(dest / f"tier{tier}.json")
        raw = (dest / f"plan{tier}.pkl").read_bytes()
        state_bytes = (dest / f"state{tier}.pkl").read_bytes()
        best = pickle.loads(raw)
        state = pickle.loads(state_bytes)
        audit = verify(best.plan, best.result, world)
        if (row["start"] != start_hash or row["cap"] != base * tier
                or abs(row["stage_seconds"] - base) > 0.5
                or digest(raw) != row["plan_sha"] or digest(state_bytes) != row["state_sha"]
                or row["cost"] != best.result.raw_cost or row["audit"] != audit
                or audit["deliveries"] != len(world.customers) or not audit["feasible"]):
            raise ValueError(f"Cold replay failed for {case} {arm} tier {tier}")
        layer = row.get("shared_layer") or {}
        if arm == "Q-original":
            if layer.get("retain") or state.keep_sorties or state.distance != "road":
                raise ValueError(f"Q-original shared flags drifted: {layer}")
            if not layer.get("joint_rebuild") or not layer.get("structural_restart"):
                raise ValueError("Q-original turned off a shared operator other than retention")
        elif arm == "Fan-Q":
            if not state.keep_sorties or state.distance != "road" or not layer.get("retain"):
                raise ValueError("Fan-Q shared layer is not fully on")
        elif arm in ("TD-CPS", "TD-SynHGS"):
            if not layer.get("retain") or not layer.get("joint_rebuild") or not layer.get("road_insertion"):
                raise ValueError(f"{arm} shared layer is not fully on: {layer}")
            if not layer.get("structural_restart"):
                raise ValueError(f"{arm} structural restart is off")
        records.append(dict(
            case=case, day=day, repeat=rep, arm=arm, cap=row["cap"], cost=row["cost"],
            wall=row["stage_seconds"], start=start_hash, plan=row["plan_sha"],
            plateau=row["plateau"], best_at=row["time_to_best"],
            steps=row.get("steps"), main_calls=row["main_calls"],
            local_calls=row["local_calls"], crossovers=row.get("crossovers"),
            air=row["air"], sorties=row["sorties"],
            keep_sorties=getattr(state, "keep_sorties", None),
            distance=getattr(state, "distance", None),
            shared_layer=layer,
            joint_calls=row.get("joint_calls"),
            pulses=row.get("pulses"),
            proxy_skips=row.get("proxy_skips"),
            forced_air=row.get("forced_air"),
            shared_restarts=getattr(state, "shared_restarts", None),
            seconds=row["seconds"],
            fairness_cost=FAIRNESS_COSTS.get((case, row["cap"], arm)),
        ))
    if records[1]["cost"] > records[0]["cost"] + 1e-6:
        raise ValueError(f"Lost incumbent on {case} {arm} r{rep}")
    return records


def summarize(rows):
    summary = []
    keys = {(r["case"], r["repeat"], r["cap"]) for r in rows}
    for case, rep, cap in sorted(keys):
        block = [r for r in rows if r["case"] == case and r["repeat"] == rep and r["cap"] == cap]
        paper = next(r for r in block if r["arm"] == PAPER)
        item = dict(case=case, repeat=rep, cap=cap, method=PAPER, cost=paper["cost"],
                    best_at=paper["best_at"], main_calls=paper["main_calls"], plateau=paper["plateau"],
                    pulses=paper.get("pulses"), proxy_skips=paper.get("proxy_skips"))
        for arm in ("TD-SynHGS", "Fan-Q", "Q-original"):
            rival = next(r for r in block if r["arm"] == arm)
            item[arm] = rival["cost"]
            item[f"{arm}_pct_above"] = 100.0 * (rival["cost"] / paper["cost"] - 1.0)
            item[f"{arm}_best_at"] = rival["best_at"]
            item[f"{arm}_main_calls"] = rival["main_calls"]
            item[f"{arm}_plateau"] = rival["plateau"]
        old_td = FAIRNESS_COSTS.get((case, cap, "TD-SynHGS"))
        if old_td is not None:
            item["fairness_td"] = old_td
            item["cps_minus_fairness_td"] = paper["cost"] - old_td
        summary.append(item)
    medians = []
    if rows and len({r["repeat"] for r in rows}) >= 5:
        for case in {r["case"] for r in rows}:
            for cap in sorted({r["cap"] for r in rows if r["case"] == case}):
                entry = dict(case=case, cap=cap)
                for arm in ARMS:
                    costs = [r["cost"] for r in rows if r["case"] == case and r["cap"] == cap and r["arm"] == arm]
                    entry[arm] = median(costs)
                medians.append(entry)
    return summary, medians


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--starts", type=int, default=1)
    parser.add_argument("--workers", type=int, default=2)
    args = parser.parse_args()
    if not 1 <= args.starts <= 5:
        raise SystemExit("starts must be 1..5")
    out = ROOT / "outputs" / TAG
    out.mkdir(parents=True, exist_ok=True)
    starts = {}
    for case, day, _base in CASES:
        for rep in range(args.starts):
            folder = out / case / f"d{day}" / f"r{rep}"
            digest_hex = seed_start(folder, case, day, rep)
            starts[(case, day, rep)] = digest_hex
            previous = PREVIOUS.get((case, day, rep))
            print(f"start {case} d{day} r{rep} {digest_hex} previous_match={previous == digest_hex}", flush=True)
    spec = dict(
        tag=TAG, cases=CASES, arms=ARMS, starts=args.starts,
        start_sha256={f"{c}|{d}|{r}": h for (c, d, r), h in starts.items()},
        rule=("Same start bytes as fairness-fixed-20261208. Two wall tiers, cold replay. "
              "Paper method is TD-CPS. TD-SynHGS, Fan-Q and Q-original are comparators. "
              "Shared layer on for TD-CPS, TD-SynHGS and Fan-Q: giant-tour split, 12 road-meter "
              "destroy/repair moves, sortie retain-and-rebind, joint rebuild, structural restart. "
              "Q-original is Fan-Q with flight retention off. TD-CPS kernel is the three-pulse "
              "ledger, the road-proxy gate, and a forced air pulse after an accepted ground pulse. "
              "TD-CPS does not use mu/lambda. TD-SynHGS keeps mu=6 lambda=8. Ground pulses intensify "
              "at most 140 times; comparator decodes stay at 160. One start is not a five-start median. "
              "The desktop plateau network is not in git; costs are on the recovered engine."),
    )
    atomic_write(out / "registration.json", json_bytes(spec))
    ctx = mp.get_context("fork")
    rows = []
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=ctx) as pool:
        futures = []
        for case, day, base in CASES:
            for rep in range(args.starts):
                for arm in ARMS:
                    futures.append(pool.submit(
                        execute, case, day, base, rep, arm, starts[(case, day, rep)], out,
                    ))
        for future in as_completed(futures):
            try:
                done = future.result()
            except Exception:
                traceback.print_exc()
                raise
            rows.extend(done)
            atomic_write(out / "partial.json", json_bytes(rows))
            for row in done:
                print(
                    f"{row['case']} {row['arm']} cap={row['cap']} cost={row['cost']:.2f} "
                    f"best_at={row['best_at']} calls={row['main_calls']} plateau={row['plateau']}",
                    flush=True,
                )
    summary, medians = summarize(rows)
    atomic_write(out / "verified.json", json_bytes(rows))
    atomic_write(out / "summary.json", json_bytes(dict(rows=summary, medians=medians)))
    print(json_bytes(dict(rows=summary, medians=medians)).decode(), flush=True)


if __name__ == "__main__":
    main()
