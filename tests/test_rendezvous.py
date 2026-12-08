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


def test_paper_method_fuses_three_calendars_and_keeps_the_opener_shared():
    host = make_world("C101-50", 60, load_params())
    from td_synhgs.trical import TriCal, choose_fused

    assert host.params.offline_name == "TRICAL"
    paper = TriCal(host, 1, method_name=host.params.offline_name)
    plain = ComparisonSearch("ALNS-AW", 1)
    hgs = RoadHGSSearch(host, 1)
    assert paper.method == "TRICAL"
    assert plain.shared_layer()["rendezvous"] is True
    assert hgs.shared_layer()["rendezvous"] is True
    assert paper.shared_layer()["rendezvous"] is True
    incumbent = (False, 10.0, 0, 10.0)
    assert choose_fused(incumbent, [("bind", (False, 12.0, 0, 12.0)), ("release", (False, 9.0, 0, 9.0))]) == "release"
    assert choose_fused(incumbent, [("bind", (False, 11.0, 0, 11.0))]) is None
    assert td_synhgs is not None
