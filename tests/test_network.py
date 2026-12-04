"""合成路网可保存、可重载，并且不在弧上预插 5 米候选点。"""

import pytest

from td_synhgs.network import build_network, connected
from td_synhgs.params import ROOT, load_params
from td_synhgs.routing import shortest_path
from td_synhgs.solomon import load_instance
from td_synhgs.speeds import SpeedModel, build_events
from td_synhgs.tables import load_events, load_network, save_inputs
from td_synhgs.solomon import compute_mass_scale


def test_saved_tables_reproduce_travel_time(tmp_path):
    params = load_params()
    instance = load_instance("R101-50")
    net = build_network(instance, params, seed=2)
    assert net.synthetic
    root = net.access["depot"].node
    targets = {item.node for item in net.access.values()}
    assert connected(net.outgoing, net.incoming, net.arcs, net.turn_allowed, root, targets)
    assert not any(allowed and net.turn_kind[key] == "uturn" for key, allowed in net.turn_allowed.items())
    # 网格弧是 1 km 或接入切开后的余段，不是每隔 5 m 一个点。
    assert min(arc.length_m for arc in net.arcs.values()) > 5
    events = build_events(net.corridors, 2, params, 0.15)
    assert events and abs(events[0].multiplier - 1) == pytest.approx(0.15)
    assert events[0].t_end_s - events[0].t_start_s == 1200
    save_inputs(tmp_path, instance, net, events, compute_mass_scale(params), params, 2)
    loaded = load_network(tmp_path)
    loaded_events = load_events(tmp_path)
    speed = SpeedModel(params)
    cust = net.access["c1"].node
    original = shortest_path(net, root, cust, 0.0, speed)
    again = shortest_path(loaded, loaded.access["depot"].node, loaded.access["c1"].node, 0.0, speed)
    from td_synhgs.plan import world_from_instance
    world = world_from_instance(instance, net, compute_mass_scale(params), params, 2)
    for cust in world.customers.values():
        assert (cust.x, cust.y) == net.nodes[cust.node]
    assert original.travel_s == again.travel_s
    assert original.distance_m == again.distance_m
    assert loaded_events[0].multiplier == events[0].multiplier
    assert (tmp_path / "arcs.csv").exists()
    assert (tmp_path / "turns.csv").exists()
    assert (tmp_path / "access.csv").exists()
    speeds = (tmp_path / "planning_speeds.csv").read_text(encoding="utf-8")
    assert "30.240000" in speeds
    assert "20.160000" in speeds
    assert "36.720000" in speeds
    assert "43.200000" in speeds
    assert "24.480000" in speeds
    assert "28.800000" in speeds
    assert (ROOT / "data" / "solomon" / "R101.txt").exists()
