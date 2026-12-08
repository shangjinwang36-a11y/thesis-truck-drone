"""正式实验：10 个种子（2–11），同一实例/种子/班前方法只求一次班前计划。"""
from __future__ import annotations

import json
import pickle
import traceback
from datetime import datetime
from pathlib import Path

from td_synhgs.experiment import INSTANCES
from td_synhgs.hgs import td_synhgs
from td_synhgs.network import build_network
from td_synhgs.online import fast_alns, paper_policy, wait_only
from td_synhgs.params import load_params
from td_synhgs.plan import world_from_instance
from td_synhgs.qhgalns import q_hgalns
from td_synhgs.replay import replay
from td_synhgs.solomon import compute_mass_scale, load_instance
from td_synhgs.events import placement_and_events
from td_synhgs.routing import clear_route_cache
from td_synhgs.tables import save_inputs, save_realized_events

ROOT = Path(__file__).resolve().parent
OUTPUT = ROOT / "outputs" / "formal"
CACHE = OUTPUT / "offline_cache"
PLACEMENT_CACHE = OUTPUT / "event_placement_cache"
LOG = OUTPUT / "progress.jsonl"
POLICIES = {
    "本文在线方法": paper_policy,
    "快速ALNS": fast_alns,
    "仅原站等待": wait_only,
}


def matrix(params):
    rows = []
    for instance in INSTANCES:
        n = int(instance.split("-")[1])
        limit = params.time_limit_for(n)
        for seed in params.formal_seeds:
            for amplitude in params.event_sensitivity:
                for budget in params.budgets_s:
                    for offline in ("TD-SynHGS", "Q-HGALNS"):
                        for online in POLICIES:
                            rows.append(
                                {
                                    "instance": instance,
                                    "seed": seed,
                                    "offline": offline,
                                    "online": online,
                                    "amplitude": amplitude,
                                    "budget_s": budget,
                                    "time_limit_s": limit,
                                    "beam_k": params.beam_k,
                                }
                            )
    return rows


def result_path(row: dict) -> Path:
    return (
        OUTPUT
        / row["instance"]
        / f"seed{row['seed']}"
        / row["offline"]
        / row["online"]
        / f"a{row['amplitude']}_b{row['budget_s']}.json"
    )


def cache_path(instance: str, seed: int, offline: str) -> Path:
    return CACHE / instance / f"seed{seed}" / f"{offline}.pkl"


def log(event: str, **payload) -> None:
    OUTPUT.mkdir(parents=True, exist_ok=True)
    record = {"time": datetime.now().isoformat(timespec="seconds"), "event": event, **payload}
    with LOG.open("a", encoding="utf-8") as fh:
        fh.write(json.dumps(record, ensure_ascii=False) + "\n")
    print(json.dumps(record, ensure_ascii=False), flush=True)


def get_offline(row, params, scale):
    clear_route_cache()
    path = cache_path(row["instance"], row["seed"], row["offline"])
    if path.exists():
        return pickle.loads(path.read_bytes())
    instance = load_instance(row["instance"])
    network = build_network(instance, params, row["seed"])
    world = world_from_instance(instance, network, scale, params, row["seed"])
    limit = row["time_limit_s"]
    if row["offline"] == "TD-SynHGS":
        solved = td_synhgs(world, limit, row["seed"])
    else:
        solved = q_hgalns(world, limit, row["seed"])
    path.parent.mkdir(parents=True, exist_ok=True)
    packed = {"solved": solved, "world": world, "network": network, "instance": instance}
    path.write_bytes(pickle.dumps(packed))
    save_inputs(
        OUTPUT / row["instance"] / f"seed{row['seed']}",
        instance,
        network,
        (),
        scale,
        params,
        row["seed"],
        write_events=False,
    )
    return packed


def placement_path(instance: str, seed: int, offline: str) -> Path:
    return PLACEMENT_CACHE / instance / f"seed{seed}" / f"{offline}.pkl"


def get_events(row, packed, params):
    """同一班前计划的 5/15/25% 共用走廊、窗口和正负号，只改幅度；并把实际事件写入 csv。"""
    path = placement_path(row["instance"], row["seed"], row["offline"])
    placement = pickle.loads(path.read_bytes()) if path.exists() else None
    events, placement = placement_and_events(
        packed["solved"].plan,
        packed["world"],
        row["seed"],
        params,
        row["amplitude"],
        placement=placement,
        result=packed["solved"].result if hasattr(packed["solved"], "result") else None,
    )
    if placement is not None:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(pickle.dumps(placement))
    event_dir = OUTPUT / row["instance"] / f"seed{row['seed']}" / row["offline"] / f"a{row['amplitude']}"
    save_realized_events(event_dir, events)
    return events


def main() -> None:
    params = load_params()
    assert set(params.formal_seeds).isdisjoint(params.dev_seeds)
    assert set(params.dev_seeds).isdisjoint(params.formal_seeds)
    scale = compute_mass_scale(params)
    rows = matrix(params)
    OUTPUT.mkdir(parents=True, exist_ok=True)
    remaining = [row for row in rows if not result_path(row).exists()]
    log("start", total=len(rows), remaining=len(remaining), seeds=list(params.formal_seeds))
    done = len(rows) - len(remaining)
    for row in remaining:
        target = result_path(row)
        try:
            clear_route_cache()
            packed = get_offline(row, params, scale)
            events = get_events(row, packed, params)
            outcome = replay(
                packed["solved"].plan,
                packed["world"],
                events,
                POLICIES[row["online"]],
                row["budget_s"],
                seed=row["seed"],
            )
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(
                json.dumps(
                    {
                        "feasible": outcome.final.feasible,
                        "cost": outcome.final.cost,
                        "violations": outcome.final.violations,
                        "triggers": [item.__dict__ for item in outcome.log],
                    },
                    indent=2,
                    ensure_ascii=False,
                ),
                encoding="utf-8",
            )
            done += 1
            log(
                "row_ok",
                done=done,
                total=len(rows),
                instance=row["instance"],
                seed=row["seed"],
                offline=row["offline"],
                online=row["online"],
                amplitude=row["amplitude"],
                budget_s=row["budget_s"],
                feasible=outcome.final.feasible,
                cost=outcome.final.cost,
            )
        except Exception as exc:
            log("row_error", row=row, error=str(exc), trace=traceback.format_exc())
            raise
    log("finished", done=done, total=len(rows))


if __name__ == "__main__":
    main()
