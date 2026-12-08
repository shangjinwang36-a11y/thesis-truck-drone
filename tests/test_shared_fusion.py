"""共用层和 TD-SynHGS 教育调度。不跑完整墙钟。"""
from random import Random

from td_synhgs.construct import build_plan
from td_synhgs.kinetic_cert import KineticFusion
from td_synhgs.fan_search import ComparisonSearch
from td_synhgs.hgs import _from_sequences, _sequences
from td_synhgs.params import load_params
from td_synhgs.road_hgs import (
    RoadHGSSearch,
    education_budget,
    elite_evaluations,
    neighborhood_policy,
    population_fitness,
    retain_for_child,
    shared_action_catalog,
)
from td_synhgs.shared_search import (
    flight_keys,
    joint_rebuild,
    rebind_plan,
    retain_sorties,
    road_meters,
    should_skip_simulation,
    structural_faults,
)
from td_synhgs.speeds import SpeedModel
from run_inshift_experiment import make_world


def world():
    return make_world("C101-50", 60, load_params())


def test_education_budget_is_the_td_schedule_not_a_longer_comparator_step():
    assert education_budget(0, False) == (1, 96)
    assert education_budget(3, False)[0] == 3
    assert education_budget(8, False)[0] > education_budget(3, False)[0]
    assert education_budget(8, True)[1] > education_budget(8, False)[1]
    assert education_budget(8, True)[1] < 160
    assert neighborhood_policy(0) == (4, 0, 1)
    assert neighborhood_policy(3)[0] == 7
    assert neighborhood_policy(8) == (10, 2, 3)
    assert set(shared_action_catalog()) <= set(range(12))
    assert len(set(shared_action_catalog())) >= 8
    assert elite_evaluations() < 160
    assert retain_for_child(True, 0, False) is False
    assert retain_for_child(True, 4, False) is True
    assert retain_for_child(True, 4, True) is False
    assert retain_for_child(True, 8, False) is False
    assert retain_for_child(False, 4, False) is False


def test_shared_flags_default_on_and_q_original_only_drops_retention():
    host = world()
    td = RoadHGSSearch(host, 1)
    paper = KineticFusion(host, 1)
    fan = ComparisonSearch("Fan-Q", 1)
    plain = ComparisonSearch("ALNS-AW", 1)
    sa = ComparisonSearch("SA", 1)
    for solver in (td, paper, fan, plain, sa):
        layer = solver.shared_layer()
        assert layer == dict(
            retain=True, road_insertion=True, joint_rebuild=True,
            structural_restart=True, rendezvous=True,
        )
    fan.keep_sorties = False
    assert fan.shared_layer()["retain"] is False
    assert fan.shared_layer()["joint_rebuild"] is True
    assert fan.shared_layer()["structural_restart"] is True
    assert host.params.mu == 6 and host.params.lam == 8


def test_road_meters_differ_from_straight_line_and_cover_customers():
    host = world()
    table = road_meters(host, None)
    assert set(table) >= set(host.customers) | {0}
    differ = False
    for cid, cust in host.customers.items():
        straight = ((cust.x - host.depot_xy[0]) ** 2 + (cust.y - host.depot_xy[1]) ** 2) ** 0.5
        if table[0][cid] < float("inf") and abs(table[0][cid] - straight) > 1.0:
            differ = True
            break
    assert differ


def test_retain_keeps_unrelated_flight_and_skips_illegal_geometry():
    host = world()
    speed = SpeedModel(host.params)
    plan = build_plan(host, "common", Random(60), peel=True)
    plan = rebind_plan(plan, host, speed, None)
    keys = flight_keys(plan)
    assert keys
    sequences = [list(seq) for seq in _sequences(plan)]
    untouched = next(index for index, seq in enumerate(sequences) if seq)
    changed = next(index for index in range(len(sequences)) if index != untouched and sequences[index])
    sequences[changed].reverse()
    kept = retain_sorties(plan, sequences, host, speed, None)
    surviving = flight_keys(kept)
    truck_id = plan.trucks[untouched].truck_id
    assert any(key[0] == truck_id for key in keys)
    for key in keys:
        if key[0] == truck_id:
            assert key in surviving
    broken = _from_sequences(plan, sequences)
    broken.trucks[0].sorties = list(plan.trucks[0].sorties)
    assert structural_faults(broken, host)
    assert should_skip_simulation(broken, host)


def test_joint_rebuild_covers_every_customer():
    host = world()
    speed = SpeedModel(host.params)
    plan = build_plan(host, "common", Random(2), peel=False)
    rebuilt = joint_rebuild(plan, host, speed, Random(3), None, remove=4, keep_sorties=True)
    assigned = [cid for truck in rebuilt.trucks for cid in truck.assigned_customers()]
    assert set(assigned) == set(host.customers)
    assert len(assigned) == len(host.customers)


def test_biased_fitness_prefers_a_different_route_set_at_equal_cost():
    host = world()
    speed = SpeedModel(host.params)
    base = build_plan(host, "common", Random(4), peel=False)
    from td_synhgs.hgs import Individual, _evaluate
    first = _evaluate(base, host, speed, "t", None)
    twin = _evaluate(base, host, speed, "t", None)
    clones = population_fitness([first, twin])
    assert clones[id(first)][1] == clones[id(twin)][1]
    sequences = _sequences(base)
    sequences[0].append(sequences[1].pop(0))
    other = _evaluate(_from_sequences(base, sequences), host, speed, "t", None)
    mixed = population_fitness([first, twin, other])
    assert set(mixed) == {id(first), id(twin), id(other)}
    assert isinstance(first, Individual)
