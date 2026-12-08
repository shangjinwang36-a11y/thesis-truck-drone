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


def test_auction_raises_the_price_of_the_feasible_slot_only():
    from td_synhgs.clock_auction import ClockAuction, bid_once

    def value_of(person, obj):
        if obj == "late":
            return None
        return 10.0 if person == 1 else 4.0

    prices, assignment, placed = bid_once(1, ["early", "late"], value_of, {}, {})
    assert placed is True
    assert assignment[1] == "early"
    assert prices["early"] > 0.0
    prices, assignment, _placed = bid_once(2, ["early", "late"], value_of, prices, assignment)
    assert assignment[2] == "early"
    assert 1 not in assignment or assignment.get(1) != "early"
    host = make_world("C101-50", 60, load_params())
    assert host.params.offline_name == "CAF"
    paper = ClockAuction(host, 1, method_name=host.params.offline_name)
    assert paper.method == "CAF"
    assert td_synhgs is not None
