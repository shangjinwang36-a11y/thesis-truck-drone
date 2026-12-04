"""第一层修复必须在局部时限内消除确定稿里的硬约束违反。"""

import random

from td_synhgs.construct import build_tight_sortie_case
from td_synhgs.network import build_network
from td_synhgs.online import layer1
from td_synhgs.params import load_params
from td_synhgs.plan import world_from_instance
from td_synhgs.simulate import simulate
from td_synhgs.solomon import compute_mass_scale, load_instance
from td_synhgs.speeds import SpeedModel


def test_layer1_repairs_energy_without_a_full_search():
    params = load_params()
    instance = load_instance("R101-50")
    network = build_network(instance, params, seed=2)
    world = world_from_instance(instance, network, compute_mass_scale(params), params, 2)
    case = build_tight_sortie_case(world, random.Random(2))
    assert case is not None
    plan, events = case
    nominal = simulate(plan, world, SpeedModel(params))
    assert nominal.feasible
    assert nominal.launches
    t_sep = nominal.launches[0]["t_sep"]
    shocked = simulate(plan, world, SpeedModel(params, events, t_sep))
    assert "energy_reserve" in shocked.violations
    instr = layer1(plan, world, events, t_sep, 0.25)
    # 2026-12-04 用户选定规则与接受规则：修复方案里先让窗口、电量都够，再费用优先。
    # 这个例子里改约接机点（把接机提前一站）比重新放飞更便宜，所以不再限定必须是 relaunch。
    from td_synhgs.margins import assess_safety

    assert instr.kind in {"wait", "relaunch", "reroute", "move_recovery", "reorder"}
    assert instr.result is not None and instr.result.feasible
    assert not assess_safety(instr.result).needs_repair
    assert instr.elapsed_s < 0.25 + 0.01
