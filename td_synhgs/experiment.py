"""正式实验入口。本文件可以跑通矩阵，但默认不启动 10 种子大套件。"""

from __future__ import annotations

import json
from pathlib import Path

from .hgs import td_synhgs
from .network import build_network
from .online import fast_alns, paper_policy, wait_only
from .params import ROOT, load_params
from .plan import world_from_instance
from .qhgalns import q_hgalns
from .replay import replay
from .solomon import GROUPS, compute_mass_scale, load_instance
from .events import placement_and_events
from .speeds import SpeedModel
from .tables import save_inputs, save_realized_events

INSTANCES = [f"{group}-{n}" for n in (50, 100) for group in GROUPS]


def formal_matrix(params=None) -> list[dict]:
    params = params or load_params()
    dev = set(params.dev_seeds)
    if dev & set(params.formal_seeds):
        raise RuntimeError("正式种子与开发种子重叠，不能开跑")
    if params.dev_instance != "R101-50":
        raise RuntimeError("开发集必须只是 R101-50")
    rows = []
    for instance in INSTANCES:
        n = int(instance.split("-")[1])
        limit = params.time_limit_for(n)
        for seed in params.formal_seeds:
            for amplitude in params.event_sensitivity:
                for budget in params.budgets_s:
                    for offline in ("TD-SynHGS", "Q-HGALNS"):
                        for online in ("本文在线方法", "快速ALNS", "仅原站等待"):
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


def write_matrix(path: Path, params=None) -> int:
    rows = formal_matrix(params)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(rows, indent=2, ensure_ascii=False), encoding="utf-8")
    return len(rows)


def run_formal(output: Path, params=None) -> None:
    """只有显式调用才跑。10 个种子 × 6 个实例 × 3 个幅度 × 3 个预算 × 2 个离线 × 3 个在线。"""
    params = params or load_params()
    rows = formal_matrix(params)
    output.mkdir(parents=True, exist_ok=True)
    scale = compute_mass_scale(params)
    for row in rows:
        _run_one(row, output, params, scale)


def _run_one(row: dict, output: Path, params, scale) -> None:
    instance = load_instance(row["instance"])
    network = build_network(instance, params, row["seed"])
    world = world_from_instance(instance, network, scale, params, row["seed"])
    folder = output / row["instance"] / f"seed{row['seed']}"
    save_inputs(folder, instance, network, (), scale, params, row["seed"], write_events=False)
    limit = row["time_limit_s"]
    if row["offline"] == "TD-SynHGS":
        solved = td_synhgs(world, limit, row["seed"])
    else:
        solved = q_hgalns(world, limit, row["seed"])
    events, _placement = placement_and_events(solved.plan, world, row["seed"], params, row["amplitude"])
    event_dir = folder / row["offline"]
    save_realized_events(event_dir, events)
    # 按幅度另存一份，避免 5/15/25% 互相覆盖。
    save_realized_events(event_dir / f"a{row['amplitude']}", events)
    policy = {
        "本文在线方法": paper_policy,
        "快速ALNS": fast_alns,
        "仅原站等待": wait_only,
    }[row["online"]]
    outcome = replay(solved.plan, world, events, policy, row["budget_s"], seed=row["seed"])
    target = folder / row["offline"] / row["online"] / f"a{row['amplitude']}_b{row['budget_s']}.json"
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


def assert_development_excluded(params=None) -> None:
    params = params or load_params()
    assert params.dev_instance == "R101-50"
    assert list(params.dev_seeds) == [0, 1]
    assert set(params.dev_seeds).isdisjoint(params.formal_seeds)
    assert set(params.dev_seeds).isdisjoint(params.preexperiment_seeds)
    for row in formal_matrix(params):
        assert not (row["instance"] == "R101-50" and row["seed"] in (0, 1))
