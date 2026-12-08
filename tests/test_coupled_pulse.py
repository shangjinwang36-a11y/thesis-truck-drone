"""TD-CPS 的脉冲记账、代理门，以及它不是混合遗传。"""
from td_synhgs.coupled_pulse import (
    AIR,
    COUPLE,
    GROUND,
    CoupledPulseSearch,
    accept_proxy,
    sample_pulse,
    touch_ledger,
)
from td_synhgs.hgs import td_synhgs
from td_synhgs.params import load_params
from td_synhgs.permutation import SHARED_ACTIONS, Decoder
from td_synhgs.road_hgs import RoadHGSSearch
from run_inshift_experiment import make_world


def test_proxy_gate_blocks_a_clearly_worse_tour_and_still_explores():
    assert accept_proxy(100.0, 100.0, 0.5)
    assert accept_proxy(120.0, 100.0, 0.5)
    assert accept_proxy(130.0, 100.0, 0.5) is False
    assert accept_proxy(130.0, 100.0, 0.05) is True
    assert accept_proxy(999.0, None, 0.9) is True


def test_ledger_rewards_the_pulse_that_improved_and_can_force_couple():
    ledger = touch_ledger([1.0, 1.0, 1.0], GROUND, True)
    assert ledger[GROUND] == 2.0
    cooled = touch_ledger(ledger, AIR, False)
    assert cooled[AIR] < 1.0
    assert sample_pulse([1.0, 1.0, 1.0], 0, 0.0, 0.0) == AIR
    assert sample_pulse([1.0, 1.0, 1.0], 20, 0.99, 0.9) == COUPLE
    assert set(SHARED_ACTIONS) <= set(range(12))


def test_paper_method_is_coupled_pulse_and_hgs_stays_a_comparator():
    host = make_world("C101-50", 60, load_params())
    paper = CoupledPulseSearch(host, 3, method_name=host.params.offline_name)
    assert host.params.offline_name == "TD-CPS"
    assert paper.method == "TD-CPS"
    assert not isinstance(paper, RoadHGSSearch)
    assert paper.shared_layer()["joint_rebuild"] is True
    hgs = RoadHGSSearch(host, 3, method_name="TD-SynHGS")
    assert hgs.method == "TD-SynHGS"
    assert td_synhgs is not None


def test_split_cost_is_finite_without_a_simulation():
    host = make_world("C101-50", 60, load_params())
    from td_synhgs.construct import build_plan
    from td_synhgs.hgs import _evaluate
    from td_synhgs.speeds import SpeedModel
    from random import Random

    plan = build_plan(host, "probe", Random(1), peel=False)
    ind = _evaluate(plan, host, SpeedModel(host.params), "probe", None)
    decoder = Decoder(host, ind, SpeedModel(host.params), False, "road")
    cost = decoder.split_cost(decoder.initial, None)
    assert cost == cost and cost < float("inf") and cost > 0.0
