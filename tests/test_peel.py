"""拿掉地送停靠之后，已有航次的接机下标必须仍指向这辆车的客户点。"""

import random

from td_synhgs.construct import _peel_sorties, build_plan
from td_synhgs.network import build_network
from td_synhgs.plan import Sortie, retarget_sorties_after_stop_removal
from td_synhgs.plan import world_from_instance
from td_synhgs.params import load_params
from td_synhgs.routing import shortest_path
from td_synhgs.simulate import simulate
from td_synhgs.solomon import compute_mass_scale, load_instance
from td_synhgs.speeds import SpeedModel


def test_retarget_refuses_depot_and_shifts_later_recovery():
    sortie = Sortie(0, [9], 4, 1, 10.0, 4, False)
    shifted = retarget_sorties_after_stop_removal([sortie], removed=1, new_stop_count=4)
    assert shifted is not None
    assert shifted[0].recovery_index == 3
    assert 0 <= shifted[0].launch_leg <= shifted[0].recovery_index < 4
    # 被删的就是最后一个接机客户，后面没有客户点，不能改到车场。
    assert retarget_sorties_after_stop_removal([sortie], removed=4, new_stop_count=4) is None


def test_c101_50_seed2_peel_does_not_read_past_the_stop_list():
    params = load_params()
    instance = load_instance("C101-50")
    network = build_network(instance, params, seed=2)
    world = world_from_instance(instance, network, compute_mass_scale(params), params, 2)
    plan = build_plan(world, "TD-SynHGS", random.Random(2), peel=False)
    truck = plan.trucks[0]
    assert len(truck.stops) >= 3
    removed = 0
    recovery = len(truck.stops) - 1
    drone_customer = truck.stops[removed].customer_id
    kept = [stop for i, stop in enumerate(truck.stops) if i != removed]
    origin = world.depot_node
    dest = world.customers[kept[recovery - 1].customer_id].node
    path = shortest_path(network, origin, dest, 0.0, SpeedModel(params))
    assert path.ok and path.arcs
    # 先有一架航次接在最后一名客户。再拿掉前面的地送停靠，旧下标会越界。
    existing = Sortie(0, [drone_customer], recovery, path.arcs[0], 0.0, recovery, False)
    shifted = retarget_sorties_after_stop_removal([existing], removed, len(kept))
    assert shifted is not None
    assert 0 <= shifted[0].recovery_index < len(kept)
    truck.stops = kept
    truck.sorties = shifted
    result = simulate(plan, world, SpeedModel(params))
    assert "recovery_stop" not in result.violation_set()
    for route in plan.trucks:
        for sortie in route.sorties:
            assert 0 <= sortie.recovery_index < len(route.stops)
            assert route.stops[sortie.recovery_index].customer_id in world.customers

    peeled = _peel_sorties(plan, world, random.Random(2), attempts=12)
    for route in peeled.trucks:
        for sortie in route.sorties:
            assert 0 <= sortie.recovery_index < len(route.stops)
            assert 0 <= sortie.launch_leg <= sortie.recovery_index

def test_out_of_range_recovery_is_infeasible_not_accepted():
    """越界接机只记 recovery_stop，计划不可行，不能当成接到车场或路段中途。"""
    params = load_params()
    instance = load_instance("C101-50")
    network = build_network(instance, params, seed=2)
    world = world_from_instance(instance, network, compute_mass_scale(params), params, 2)
    plan = build_plan(world, "TD-SynHGS", random.Random(2), peel=False)
    truck = next(t for t in plan.trucks if t.stops)
    stop = truck.stops[0]
    truck.sorties = [Sortie(0, [stop.customer_id], 0, 1, 0.0, len(truck.stops), False)]
    result = simulate(plan, world, SpeedModel(params))
    assert result.feasible is False
    assert "recovery_stop" in result.violation_set()

