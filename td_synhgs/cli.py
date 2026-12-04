"""命令行：生成数据、核算 k、班前、在线、回放、正式实验入口、冒烟。"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

from .construct import build_tight_sortie_case
from .experiment import assert_development_excluded, formal_matrix, run_formal, write_matrix
from .hgs import td_synhgs
from .network import build_network, connected
from .online import fast_alns, layer1, paper_policy, wait_only
from .params import ROOT, load_params
from .plan import world_from_instance
from .qhgalns import q_hgalns
from .replay import replay
from .report import describe_plan
from .routing import clear_route_cache, shortest_path
from .simulate import simulate
from .solomon import compute_mass_scale, load_instance
from .events import build_events_for_plan
from .speeds import SpeedModel, build_events
from .tables import load_events, load_network, load_planning_speed, save_inputs, save_realized_events


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="路段分时车速下的多卡车多无人机两阶段调度")
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("k", help="按 Solomon 三组 50 客户原始需求计算 k")
    gen = sub.add_parser("generate", help="生成并保存合成路网、转向、接入、车速和需求表")
    gen.add_argument("--instance", default="R101-50")
    gen.add_argument("--seed", type=int, default=2)
    gen.add_argument("--out", type=Path, default=None)
    pre = sub.add_parser("preplan", help="班前 TD-SynHGS，只读规划表")
    pre.add_argument("--instance", default="R101-50")
    pre.add_argument("--seed", type=int, default=2)
    pre.add_argument("--time-limit", type=float, default=None)
    pre.add_argument("--out", type=Path, default=None)
    online = sub.add_parser("online", help="对已有计划做一次在线决策")
    online.add_argument("--instance", default="R101-50")
    online.add_argument("--seed", type=int, default=2)
    online.add_argument("--budget", type=float, default=3.0)
    online.add_argument("--method", choices=["paper", "fast-alns", "wait-only"], default="paper")
    online.add_argument("--time-limit", type=float, default=8.0)
    rep = sub.add_parser("replay", help="整班回放")
    rep.add_argument("--instance", default="R101-50")
    rep.add_argument("--seed", type=int, default=2)
    rep.add_argument("--budget", type=float, default=1.0)
    rep.add_argument("--method", choices=["paper", "fast-alns", "wait-only"], default="paper")
    rep.add_argument("--offline", choices=["TD-SynHGS", "Q-HGALNS"], default="TD-SynHGS")
    rep.add_argument("--time-limit", type=float, default=8.0)
    exp = sub.add_parser("experiment", help="正式实验矩阵。不加 --execute 只写出矩阵，不跑大套件")
    exp.add_argument("--execute", action="store_true")
    exp.add_argument("--out", type=Path, default=ROOT / "outputs" / "formal")
    smoke = sub.add_parser("smoke", help="R101-50 非开发种子的短时限冒烟")
    smoke.add_argument("--seed", type=int, default=2)
    smoke.add_argument("--time-limit", type=float, default=12.0)
    args = parser.parse_args(argv)
    if args.cmd == "k":
        _print_k()
    elif args.cmd == "generate":
        _generate(args.instance, args.seed, args.out)
    elif args.cmd == "preplan":
        _preplan(args.instance, args.seed, args.time_limit, args.out)
    elif args.cmd == "online":
        _online(args.instance, args.seed, args.budget, args.method, args.time_limit)
    elif args.cmd == "replay":
        _replay(args.instance, args.seed, args.budget, args.method, args.offline, args.time_limit)
    elif args.cmd == "experiment":
        if args.execute:
            print("开始正式大套件。这一步耗时长，只在明确要求时运行。")
            run_formal(args.out)
        else:
            count = write_matrix(args.out / "matrix.json")
            print(f"已写出正式矩阵 {count} 行到 {args.out / 'matrix.json'}，没有启动实验。")
    elif args.cmd == "smoke":
        smoke_run(args.seed, args.time_limit)
    else:
        parser.error(args.cmd)


def _print_k() -> None:
    scale = compute_mass_scale()
    print(f"Qbar_50 = {scale.q_bar_50:.10f}")
    print(f"k = 40.4 / Qbar_50 = {scale.k:.12f}")
    print("50 客户需求总量", scale.demand_50)
    print("50 客户总质量 kg", {g: round(v, 4) for g, v in scale.mass_50_kg.items()})
    print("100 客户需求总量", scale.demand_100)
    print("100 客户总质量 kg", {g: round(v, 4) for g, v in scale.mass_100_kg.items()})
    print(f"100 客户三组平均总质量 {scale.mean_mass_100_kg:.4f} kg，参考值 80.8 kg")


def _folder(instance: str, seed: int, out: Path | None) -> Path:
    return out or (ROOT / "outputs" / instance / f"seed{seed}")


def _world(instance: str, seed: int, out: Path | None):
    params = load_params()
    inst = load_instance(instance)
    scale = compute_mass_scale(params)
    network = build_network(inst, params, seed)
    folder = _folder(instance, seed, out)
    save_inputs(folder, inst, network, (), scale, params, seed, write_events=False)
    loaded = load_network(folder)
    clear_route_cache()
    world = world_from_instance(inst, loaded, scale, params, seed)
    load_planning_speed(folder, params)
    # 真正的实现事件要等班前计划出来后再按碾压走廊写入。
    saved_events = load_events(folder) if (folder / "realized_events.csv").exists() else ()
    return world, saved_events, folder


def _attach_plan_events(world, plan, folder, seed: int, result=None):
    events = build_events_for_plan(plan, world, seed, world.params, result=result)
    save_realized_events(folder, events)
    return events


def _generate(instance: str, seed: int, out: Path | None) -> None:
    world, events, folder = _world(instance, seed, out)
    root = world.depot_node
    targets = {c.node for c in world.customers.values()} | {root}
    ok = connected(world.network.outgoing, world.network.incoming, world.network.arcs, world.network.turn_allowed, root, targets)
    print(f"已保存合成路网到 {folder}，弧 {len(world.network.arcs)}，连通 {ok}。实现事件待班前计划确定后再写入。")


def _preplan(instance: str, seed: int, time_limit: float | None, out: Path | None) -> None:
    world, _events, folder = _world(instance, seed, out)
    limit = time_limit if time_limit is not None else world.params.time_limit_for(len(world.customers))
    clear_route_cache()
    best = td_synhgs(world, limit, seed)
    _attach_plan_events(world, best.plan, folder, seed, best.result)
    speed = SpeedModel(world.params)
    report = describe_plan(best.plan, world, speed, best.result)
    path = folder / "preplan_td_synhgs.json"
    path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"TD-SynHGS feasible={best.result.feasible} cost={best.result.cost:.3f} -> {path}")
    if not best.result.feasible:
        sys.exit(1)


def _policy(name: str):
    return {"paper": paper_policy, "fast-alns": fast_alns, "wait-only": wait_only}[name]


def _online(instance: str, seed: int, budget: float, method: str, time_limit: float) -> None:
    world, events, folder = _world(instance, seed, None)
    best = td_synhgs(world, time_limit, seed)
    events = _attach_plan_events(world, best.plan, folder, seed, best.result)
    started = time.perf_counter()
    policy = _policy(method)
    if method == "fast-alns":
        instr = policy(best.plan, world, events, 0.0, budget, seed=seed)
    else:
        instr = policy(best.plan, world, events, 0.0, budget)
    print(
        f"{instr.method} {instr.kind} feasible={bool(instr.result and instr.result.feasible)} "
        f"elapsed={time.perf_counter() - started:.3f}s"
    )


def _replay(instance, seed, budget, method, offline, time_limit) -> None:
    world, events, _folder = _world(instance, seed, None)
    if offline == "TD-SynHGS":
        solved = td_synhgs(world, time_limit, seed)
    else:
        solved = q_hgalns(world, time_limit, seed)
    events = _attach_plan_events(world, solved.plan, _folder(instance, seed, None), seed, solved.result)
    outcome = replay(solved.plan, world, events, _policy(method), budget, seed=seed)
    print(
        f"回放 {offline} × {method} feasible={outcome.final.feasible} "
        f"cost={outcome.final.cost:.3f} triggers={len(outcome.log)}"
    )


def smoke_run(seed: int = 2, time_limit: float = 12.0) -> None:
    if seed in (0, 1):
        raise SystemExit("冒烟不得使用开发种子 0 和 1")
    params = load_params()
    assert_development_excluded(params)
    scale = compute_mass_scale(params)
    print(
        f"k={scale.k:.8f}  Qbar_50={scale.q_bar_50:.4f}  "
        f"R101-50 总质量={scale.mass_50_kg['R101']:.4f} kg  "
        f"100客户平均总质量={scale.mean_mass_100_kg:.4f} kg（参考 80.8）"
    )
    world, events, folder = _world("R101-50", seed, None)
    root = world.depot_node
    targets = {c.node for c in world.customers.values()} | {root}
    if not connected(world.network.outgoing, world.network.incoming, world.network.arcs, world.network.turn_allowed, root, targets):
        raise SystemExit("重载后的路网不连通")
    customer = next(iter(world.customers.values()))
    planning = load_planning_speed(folder, params)
    path = shortest_path(world.network, root, customer.node, 0.0, planning)
    if not path.ok or path.travel_s <= 0:
        raise SystemExit("规划表上的分时最短路失败")
    print(f"IGP 样例：仓库到客户 {customer.ident} 行驶 {path.travel_s:.2f} s，{path.distance_m:.1f} m，{len(path.arcs)} 条有向弧")
    clear_route_cache()
    started = time.perf_counter()
    best = td_synhgs(world, time_limit, seed)
    events = _attach_plan_events(world, best.plan, folder, seed, best.result)
    elapsed = time.perf_counter() - started
    if best.plan.method != "TD-SynHGS":
        raise SystemExit("班前方法名不是 TD-SynHGS")
    if not best.result.feasible:
        raise SystemExit(f"班前计划不可行：{best.result.violations}")
    report = describe_plan(best.plan, world, SpeedModel(params), best.result)
    (folder / "smoke_preplan.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(
        f"TD-SynHGS {elapsed:.2f}s 内完成，cost={best.result.cost:.3f}，"
        f"卡车 {report['truck_km']:.2f} km，无人机 {report['drone_km']:.2f} km，"
        f"航次 {sum(len(t['sorties']) for t in report['trucks'])}"
    )
    import random

    case = build_tight_sortie_case(world, random.Random(seed))
    if case is None:
        raise SystemExit("没有构造出贴着电量储备的航次，无法检验第一层修复")
    sortie_plan, forced = case
    sortie_result = simulate(sortie_plan, world, SpeedModel(params))
    if not sortie_result.feasible:
        raise SystemExit(f"含航次的规划解码不可行：{sortie_result.violations}")
    windows = [w for tr in sortie_result.traces for w in tr.window]
    if not windows:
        raise SystemExit("解码没有产生接机窗口")
    for window in windows:
        if not (window["L"] <= window["r"] <= window["U"] + 1e-6):
            raise SystemExit(f"接机窗口被违反：{window}")
    print(
        f"规划表解码：接机窗口 {len(windows)} 个，能耗 {sortie_result.energy_kwh:.4f} kWh，"
        f"余电高出储备 {min(tr.energy_margin_kwh for tr in sortie_result.traces if tr.energy_margin_kwh is not None):.4f} kWh"
    )
    t_sep = sortie_result.launches[0]["t_sep"]
    shocked = simulate(sortie_plan, world, SpeedModel(params, forced, t_sep))
    if shocked.feasible:
        raise SystemExit("事件没有破坏电量储备，冒烟无法证明修复")
    t0 = time.perf_counter()
    instr = layer1(sortie_plan, world, forced, t_sep, 0.25)
    layer_s = time.perf_counter() - t0
    if instr.kind == "maintain" or instr.result is None or not instr.result.feasible:
        raise SystemExit(f"第一层修复失败：{instr.kind} {instr.note}")
    if layer_s > 0.25:
        raise SystemExit(f"第一层用了 {layer_s:.3f}s，超过局部修复的时间尺度")
    print(f"第一层 {instr.kind}，{layer_s * 1000:.1f} ms，修复后可行，cost={instr.result.cost:.3f}")
    outcome = replay(sortie_plan, world, forced, paper_policy, 1.0)
    print(f"回放 feasible={outcome.final.feasible} triggers={len(outcome.log)} cost={outcome.final.cost:.3f}")
    if not outcome.final.feasible:
        raise SystemExit(f"回放结果违反约束：{outcome.final.violations}")
    matrix = formal_matrix(params)
    print(f"正式实验入口已就绪，矩阵 {len(matrix)} 行，未执行。开发种子没有进入矩阵。")
    print("冒烟通过")


