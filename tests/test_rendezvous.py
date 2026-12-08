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


def test_paper_method_is_alns_plus_igp_synchronization():
    host = make_world("C101-50", 60, load_params())
    from td_synhgs.igp_salns import IgpSalns

    assert host.params.offline_name == "IGP-SALNS"
    paper = IgpSalns(host, 1, method_name=host.params.offline_name)
    plain = ComparisonSearch("ALNS-AW", 1)
    fan = ComparisonSearch("Fan-Q", 1)
    assert paper.method == "IGP-SALNS"
    assert paper.weight_adaptive is True
    assert fan.weight_adaptive is False
    assert plain.weight_adaptive is True
    same = object()
    assert plain.synchronize(same, (1,), host, None, None) == (same, (1,))
    assert paper.shared_layer()["retain"] is True
    assert not isinstance(paper, RoadHGSSearch)
    assert td_synhgs is not None
