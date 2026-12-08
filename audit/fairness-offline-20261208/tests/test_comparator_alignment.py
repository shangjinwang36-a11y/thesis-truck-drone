"""对照解码器的航次保留、路网距离，以及旧 Q 表奖励尺度。"""
from types import SimpleNamespace
from random import Random

from td_synhgs.construct import build_plan
from td_synhgs.fan_search import ComparisonSearch
from td_synhgs.hgs import _evaluate, _sequences
from td_synhgs.permutation import Decoder, _flight_keys, _road_meters, retain_sorties
from td_synhgs.qhgalns import OPERATORS, _edit_sequences, q_reward
from td_synhgs.speeds import SpeedModel
from run_inshift_experiment import make_world
from td_synhgs.params import load_params


def test_q_reward_ignores_penalty_scale():
    assert q_reward(100.0, 90.0, True) == 1.0
    assert q_reward(100.0, 100.0, True) == 0.0
    assert q_reward(100.0, 110.0, True) == -1.0
    assert q_reward(100.0, 100.0 + 1_000_000.0, False) == -1.0


def test_legacy_operators_keep_every_customer():
    customers = {i: SimpleNamespace(x=float(i), y=0.0) for i in range(1, 17)}
    world = SimpleNamespace(customers=customers, depot_xy=(0.0, 0.0))
    sequences = [list(range(1, 9)), list(range(9, 17))]
    for op in OPERATORS:
        edited = _edit_sequences(sequences, op, Random(7), world)
        flat = [cid for seq in edited for cid in seq]
        assert sorted(flat) == list(range(1, 17))
        assert len(flat) == len(set(flat))


def _flight_set(plan):
    return {(tuple(flight.customers), route.stops[flight.recovery_index].customer_id)
            for route in plan.trucks for flight in route.sorties
            if 0 <= flight.recovery_index < len(route.stops)}


def test_retention_follows_the_customers_and_road_distance_is_not_euclidean():
    world = make_world("C101-50", 60, load_params())
    speed = SpeedModel(world.params)
    plan = None
    rng = Random(60)
    for _ in range(30):
        trial = build_plan(world, "common", rng, peel=True)
        if any(route.sorties for route in trial.trucks):
            plan = trial
            break
    assert plan is not None
    original = _flight_set(plan)
    assert original
    sequences = _sequences(plan)
    kept = retain_sorties(plan, sequences, world, speed, None)
    assert original <= _flight_set(kept)
    assert sorted(kept.all_customers()) == sorted(plan.all_customers())

    flight = next(item for route in plan.trucks for item in route.sorties)
    host = plan.trucks[0]
    for route in plan.trucks:
        if flight in route.sorties:
            host = route
            break
    host_id = host.stops[flight.recovery_index].customer_id
    moved = [list(seq) for seq in sequences]
    donor = next(i for i, seq in enumerate(moved) if set(flight.customers) <= set(seq))
    receiver = next(i for i in range(len(moved)) if i != donor)
    for cid in flight.customers:
        moved[donor].remove(cid)
        moved[receiver].append(cid)
    stripped = retain_sorties(plan, moved, world, speed, None)
    assert (tuple(flight.customers), host_id) not in _flight_set(stripped)
    edited = [list(seq) for seq in sequences]
    order = sorted(range(len(edited)), key=lambda i: len(edited[i]))
    src, dst = order[-1], order[0]
    moved_customer = edited[src].pop()
    edited[dst].append(moved_customer)
    local = retain_sorties(plan, edited, world, speed, None)
    untouched = [key for key in _flight_keys(plan)
                 if moved_customer not in key[1] and key[2] != moved_customer and key[2] not in key[1]]
    assert untouched
    assert set(untouched) <= _flight_keys(local)

    individual = _evaluate(plan, world, speed, "test", None)
    plain = Decoder(world, individual, speed)
    assert plain.keep_sorties is False and plain.distance == "euclidean"
    assert plain.cache_key(plain.initial) == plain.initial
    aligned = Decoder(world, individual, speed, keep_sorties=True, distance="road")
    aligned._ensure_distance(None)
    assert aligned._road_ready
    road = _road_meters(world, None)
    differed = False
    for a, row in road.items():
        for b, meters in row.items():
            if a != b and meters < float("inf") and abs(meters - plain.d[a][b]) > 1.0:
                differed = True
                break
        if differed:
            break
    assert differed
    fan = ComparisonSearch("Fan-Q", 1)
    assert fan.keep_sorties and fan.distance == "road"
    assert _flight_keys(kept)
