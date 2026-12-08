"""会合契约：慢时段让同一段路更值钱，也让无人机赶得上接机。"""
from td_synhgs.fan_search import ComparisonSearch
from td_synhgs.hgs import td_synhgs
from td_synhgs.params import load_params
from td_synhgs.rendezvous import open_contract_value
from td_synhgs.road_hgs import RoadHGSSearch
from td_synhgs.speeds import SpeedModel
from run_inshift_experiment import make_world


def test_slow_departure_accepts_a_contract_that_free_flow_rejects():
    params = load_params()
    speed = SpeedModel(params)
    # 卡车间隙 4 km，无人机要飞 11 km。8 点出发卡车约 5.6 m/s，10 点以后约 8 m/s。
    early = open_contract_value(2000.0, 4000.0, 11000.0, 0.0, speed, params, 1.0)
    late = open_contract_value(2000.0, 4000.0, 11000.0, 8000.0, speed, params, 1.0)
    assert early is not None and early > 0.0
    assert late is None


def test_the_same_feasible_contract_saves_more_labor_while_the_truck_is_slow():
    params = load_params()
    speed = SpeedModel(params)
    early = open_contract_value(2000.0, 8000.0, 4000.0, 0.0, speed, params, 1.0)
    late = open_contract_value(2000.0, 8000.0, 4000.0, 8000.0, speed, params, 1.0)
    assert early is not None and late is not None
    assert early > late


def test_exact_cover_prefers_the_joint_row_and_two_drones_reject_a_triple_overlap():
    from td_synhgs.alns_exact import (
        ExactCoverAlns, accept_annealing, algorithm_x, fits_drone_slots,
    )

    cover = algorithm_x([
        ("a", frozenset([1]), 5.0),
        ("b", frozenset([2]), 5.0),
        ("ab", frozenset([1, 2]), 3.0),
    ])
    assert cover is not None
    assert cover[0] == ["ab"] and cover[1] == 3.0
    assert algorithm_x([]) is None
    assert fits_drone_slots([(0.0, 5.0), (1.0, 6.0), (2.0, 7.0)], 2) is False
    assert fits_drone_slots([(0.0, 5.0), (1.0, 6.0)], 2) is True
    assert accept_annealing(-1.0, 1.0, 0.99) is True
    assert accept_annealing(50.0, 1e-9, 0.5) is False
    host = make_world("C101-50", 60, load_params())
    assert host.params.offline_name == "XALNS"
    paper = ExactCoverAlns(host, 1, method_name=host.params.offline_name)
    assert paper.method == "XALNS"
    assert paper.weights == [1.0, 1.0, 1.0]
    assert td_synhgs is not None
