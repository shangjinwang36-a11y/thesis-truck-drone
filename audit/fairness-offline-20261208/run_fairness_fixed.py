"""Rerun the retained-distribution comparison after the fairness fix.

Tag fairness-fixed-20261208. The protocol text changed, so this does not
touch retained_verified.json or the old registration. Q-original turns flight
retention off. Fan-Q keeps the comparator default (retention and road meters).
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import multiprocessing as mp
import pickle
import traceback
from pathlib import Path
from statistics import median
from unittest.mock import patch

from run_algorithm_comparison import digest, run_job, save_start
from run_inshift_experiment import make_world
from run_stability_study import read, verify
from td_synhgs.fan_search import ComparisonSearch
from td_synhgs.formal import atomic_write, json_bytes
from td_synhgs.params import ROOT, load_params


TAG = "fairness-fixed-20261208"
CASES = [("C101-50", 60, 180), ("RC101-100", 61, 600)]
ARMS = ["TD-SynHGS", "Fan-Q", "Q-original"]
# Hashes from the pre-fix retained_verified.json, for the same day and rep 0.
PREVIOUS = {
    ("C101-50", 60, 0): "780455ca9c46d382cc470ece711a82adc2e05b1f1fb695e461f01e2547860574",
    ("RC101-100", 61, 0): "35cf040fe1e02b280b480604f1a6d9ee2fac3ba7e57328b9f626960116c7defd",
}


def parent_of(out, case, day, rep, arm):
    return out / case / f"d{day}" / f"r{rep}" / arm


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
        if method == "Fan-Q":
            if state.keep_sorties != (arm == "Fan-Q") or state.distance != "road":
                raise ValueError(f"Decoder flags drifted for {arm}")
        records.append(dict(
            case=case, day=day, repeat=rep, arm=arm, cap=row["cap"], cost=row["cost"],
            wall=row["stage_seconds"], start=start_hash, plan=row["plan_sha"],
            plateau=row["plateau"], best_at=row["time_to_best"],
            steps=row.get("steps"), main_calls=row["main_calls"],
            local_calls=row["local_calls"], crossovers=row.get("crossovers"),
            air=row["air"], sorties=row["sorties"],
            keep_sorties=getattr(state, "keep_sorties", None),
            distance=getattr(state, "distance", None),
            seconds=row["seconds"],
        ))
    if records[1]["cost"] > records[0]["cost"] + 1e-6:
        raise ValueError(f"Lost incumbent on {case} {arm} r{rep}")
    return records


def summarize(rows):
    summary = []
    keys = {(r["case"], r["repeat"], r["cap"]) for r in rows}
    for case, rep, cap in sorted(keys):
        block = [r for r in rows if r["case"] == case and r["repeat"] == rep and r["cap"] == cap]
        td = next(r for r in block if r["arm"] == "TD-SynHGS")
        item = dict(case=case, repeat=rep, cap=cap, td=td["cost"])
        for arm in ("Fan-Q", "Q-original"):
            rival = next(r for r in block if r["arm"] == arm)
            item[arm] = rival["cost"]
            item[f"{arm}_pct_above_td"] = 100.0 * (rival["cost"] / td["cost"] - 1.0)
        summary.append(item)
    medians = []
    if rows and len({r["repeat"] for r in rows}) >= 5:
        for case in {r["case"] for r in rows}:
            for cap in sorted({r["cap"] for r in rows if r["case"] == case}):
                entry = dict(case=case, cap=cap)
                for arm in ARMS:
                    costs = [r["cost"] for r in rows if r["case"] == case and r["cap"] == cap and r["arm"] == arm]
                    entry[arm] = median(costs)
                td = entry["TD-SynHGS"]
                for arm in ("Fan-Q", "Q-original"):
                    entry[f"{arm}_pct_above_td"] = 100.0 * (entry[arm] / td - 1.0)
                medians.append(entry)
    return summary, medians


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--starts", type=int, default=1)
    parser.add_argument("--workers", type=int, default=3)
    args = parser.parse_args()
    if not 1 <= args.starts <= 5:
        raise SystemExit("starts must be 1..5")
    out = ROOT / "outputs" / TAG
    out.mkdir(parents=True, exist_ok=True)
    starts = {}
    for case, day, _base in CASES:
        for rep in range(args.starts):
            folder = out / case / f"d{day}" / f"r{rep}"
            folder.mkdir(parents=True, exist_ok=True)
            digest_hex = save_start((folder, case, day, rep))
            starts[(case, day, rep)] = digest_hex
            previous = PREVIOUS.get((case, day, rep))
            print(f"start {case} d{day} r{rep} {digest_hex} previous_match={previous == digest_hex}", flush=True)
    spec = dict(
        tag=TAG, cases=CASES, arms=ARMS, starts=args.starts,
        start_sha256={f"{c}|{d}|{r}": h for (c, d, r), h in starts.items()},
        rule=("Same common start, two wall tiers, cold replay. "
              "Fan-Q keeps flights and scores insertions on turn-feasible road meters. "
              "Q-original uses the same search with flight retention off. "
              "TD-SynHGS is unchanged. One start is not a five-start median."),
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
                        execute, case, day, base, rep, arm, starts[(case, day, rep)], out))
        failed = []
        for future in as_completed(futures):
            try:
                got = future.result()
            except Exception as exc:
                failed.append(repr(exc))
                traceback.print_exc()
                print("ARM FAILED", exc, flush=True)
                continue
            rows.extend(got)
            print(got[0]["case"], got[0]["arm"], "r"+str(got[0]["repeat"]),
                  [round(r["cost"], 2) for r in got], "plateau", [r["plateau"] for r in got],
                  flush=True)
            atomic_write(out / "verified_partial.json", json_bytes(rows))
        if failed:
            raise SystemExit(f"{len(failed)} arm(s) failed: {failed}")
    rows.sort(key=lambda r: (r["case"], r["repeat"], r["arm"], r["cap"]))
    summary, medians = summarize(rows)
    atomic_write(out / "verified.json", json_bytes(rows))
    atomic_write(out / "summary.json", json_bytes(dict(rows=summary, medians=medians, cold_replayed=len(rows))))
    print("COLD", len(rows), flush=True)
    for item in summary:
        print(item["case"], "r"+str(item["repeat"]), item["cap"],
              "TD", round(item["td"], 2),
              "Fan", round(item["Fan-Q"], 2), f'{item["Fan-Q_pct_above_td"]:.2f}%',
              "Q0", round(item["Q-original"], 2), f'{item["Q-original_pct_above_td"]:.2f}%',
              flush=True)


if __name__ == "__main__":
    main()
