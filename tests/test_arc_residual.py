"""分时弧段残差：慢时段放大卡车绕路，自由流紧窗才折回航次。"""
from td_synhgs.arc_residual import (
    ArcResidualSearch,
    choose_customer,
    host_score,
    sortie_sync_residual,
    touch_memory,
    truck_congestion_residual,
)
from td_synhgs.fan_search import ComparisonSearch
from td_synhgs.hgs import td_synhgs
from td_synhgs.params import load_params
from td_synhgs.road_hgs import RoadHGSSearch
from run_inshift_experiment import make_world


def test_slow_period_amplifies_truck_detour_and_free_flow_does_not():
    assert truck_congestion_residual(1000.0, 1.0) == 0.0
    slow = truck_congestion_residual(1000.0, 0.7)
    assert slow > 400.0
    assert truck_congestion_residual(-5.0, 0.7) == 0.0


def test_tight_sortie_is_a_liability_only_in_free_flow():
    tight = sortie_sync_residual(800.0, 5.0, 30.0, 1.0, 1.0)
    assert tight < 0.0
    assert sortie_sync_residual(800.0, 5.0, 30.0, 0.7, 1.0) == 0.0
    assert sortie_sync_residual(800.0, 30.0, 30.0, 1.0, 1.0) == 0.0


def test_lift_prefers_a_slow_host_and_fold_prefers_a_fast_truck():
    assert host_score(100.0, 0.7, True) < host_score(100.0, 1.0, True)
    assert host_score(100.0, 1.0, False) < host_score(100.0, 0.7, False)


def test_memory_is_per_customer_and_does_not_pick_a_flat_plan():
    remembered = touch_memory({}, 4, True, 3.0)
    assert remembered[4] == 3.0
    faded = touch_memory(remembered, 4, False, 0.0)
    assert faded[4] < 3.0
    assert choose_customer({1: 0.0, 2: 0.0}, {}) is None
    assert choose_customer({1: 10.0, 2: 1.0}, {}) == 1
    assert choose_customer({1: 0.0, 2: -4.0}, {}) == 2


def test_paper_method_is_arc_residual_fusion():
    host = make_world("C101-50", 60, load_params())
    assert host.params.offline_name == "TD-ARF"
    paper = ArcResidualSearch(host, 1, method_name=host.params.offline_name)
    assert paper.method == "TD-ARF"
    assert paper.shared_layer()["joint_rebuild"] is True
    assert not isinstance(paper, RoadHGSSearch)
    assert not isinstance(paper, ComparisonSearch)
    assert td_synhgs is not None
