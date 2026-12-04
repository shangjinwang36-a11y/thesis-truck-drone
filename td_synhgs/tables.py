"""把路网、转向、接入、车速和需求写成可复现的表，并再读回来。"""

from __future__ import annotations

import csv
import json
from pathlib import Path

from .network import Access, Arc, Network
from .params import Params
from .solomon import MassScale, SolomonInstance, customer_masses
from .speeds import SpeedEvent, SpeedModel


def save_inputs(
    directory: Path,
    instance: SolomonInstance,
    network: Network,
    events: tuple[SpeedEvent, ...],
    scale: MassScale,
    params: Params,
    seed: int,
    write_events: bool = True,
) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    with (directory / "arcs.csv").open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(["arc_id", "tail", "head", "length_m", "class", "x1", "y1", "x2", "y2", "road_id"])
        for arc in sorted(network.arcs.values(), key=lambda a: a.ident):
            writer.writerow([arc.ident, arc.tail, arc.head, f"{arc.length_m:.6f}", arc.road_class, f"{arc.x1:.6f}", f"{arc.y1:.6f}", f"{arc.x2:.6f}", f"{arc.y2:.6f}", arc.road_id])
    with (directory / "turns.csv").open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(["from_arc", "to_arc", "kind", "allowed"])
        for key in sorted(network.turn_kind):
            writer.writerow([key[0], key[1], network.turn_kind[key], int(network.turn_allowed.get(key, False))])
    with (directory / "access.csv").open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(["kind", "entity_id", "arc_id", "mileage_m", "node", "x", "y", "node_x", "node_y"])
        for key in sorted(network.access):
            acc = network.access[key]
            nx, ny = network.nodes[acc.node]
            writer.writerow([acc.kind, acc.entity_id, acc.arc_id, f"{acc.mileage_m:.6f}", acc.node, f"{acc.x:.6f}", f"{acc.y:.6f}", f"{nx:.6f}", f"{ny:.6f}"])
    with (directory / "planning_speeds.csv").open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(["period_index", "t_start_s", "t_end_s", "factor", "arterial_mps", "branch_mps", "arterial_kmh", "branch_kmh"])
        t = 0.0
        index = 0
        while t < params.horizon_s - 1e-9:
            end = min(params.horizon_s, t + params.period_s)
            factor = params.period_factor(t)
            a = params.arterial_mps * factor
            b = params.branch_mps * factor
            writer.writerow([index, f"{t:.1f}", f"{end:.1f}", f"{factor:.2f}", f"{a:.6f}", f"{b:.6f}", f"{a*3.6:.6f}", f"{b*3.6:.6f}"])
            t = end
            index += 1
    if write_events:
        save_realized_events(directory, events)
    with (directory / "demands.csv").open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(["customer_id", "q", "k", "mass_kg"])
        for ident, demand, mass in customer_masses(instance, scale):
            writer.writerow([ident, demand, f"{scale.k:.12f}", f"{mass:.8f}"])
    meta = {
        "synthetic_network": True,
        "network_note": "合成有向网格，不是地图描图",
        "instance": instance.name,
        "seed": seed,
        "k": scale.k,
        "q_bar_50": scale.q_bar_50,
        "mass_50_kg": scale.mass_50_kg,
        "mass_100_kg": scale.mass_100_kg,
        "mean_mass_100_kg": scale.mean_mass_100_kg,
        "reference_mean_mass_100_kg": params.reference_mean_mass_100_kg,
        "grid_spacing_m": params.grid_spacing_m,
        "solomon_unit_m": params.solomon_unit_m,
        "n_arcs": len(network.arcs),
        "n_nodes": len(network.nodes),
    }
    (directory / "meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")
    (directory / "seed.txt").write_text(str(seed) + "\n", encoding="utf-8")


def save_realized_events(directory: Path, events: tuple[SpeedEvent, ...]) -> Path:
    """把回放实际使用的走廊事件写入 realized_events.csv。不允许用空列表把已有事件覆盖成空表。"""
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / "realized_events.csv"
    with path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(["arc_id", "t_start_s", "t_end_s", "multiplier"])
        for event in events:
            for arc_id in event.arc_ids:
                writer.writerow([arc_id, f"{event.t_start_s:.6f}", f"{event.t_end_s:.6f}", f"{event.multiplier:.6f}"])
    return path


def load_network(directory: Path) -> Network:
    nodes: dict[int, tuple[float, float]] = {}
    arcs: dict[int, Arc] = {}
    with (directory / "arcs.csv").open(encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            arc = Arc(
                int(row["arc_id"]),
                int(row["tail"]),
                int(row["head"]),
                float(row["length_m"]),
                row["class"],
                float(row["x1"]),
                float(row["y1"]),
                float(row["x2"]),
                float(row["y2"]),
                row["road_id"],
            )
            arcs[arc.ident] = arc
            nodes[arc.tail] = (arc.x1, arc.y1)
            nodes[arc.head] = (arc.x2, arc.y2)
    outgoing: dict[int, list[int]] = {}
    incoming: dict[int, list[int]] = {}
    for arc in arcs.values():
        outgoing.setdefault(arc.tail, []).append(arc.ident)
        incoming.setdefault(arc.head, []).append(arc.ident)
    turns = {}
    kinds = {}
    with (directory / "turns.csv").open(encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            key = (int(row["from_arc"]), int(row["to_arc"]))
            kinds[key] = row["kind"]
            turns[key] = bool(int(row["allowed"]))
    access = {}
    with (directory / "access.csv").open(encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            key = "depot" if row["kind"] == "depot" else f"c{int(row['entity_id'])}"
            node = int(row["node"])
            nodes[node] = (float(row["node_x"]), float(row["node_y"]))
            access[key] = Access(
                row["kind"],
                int(row["entity_id"]),
                node,
                int(row["arc_id"]),
                float(row["mileage_m"]),
                float(row["x"]),
                float(row["y"]),
            )
    return Network(True, nodes, arcs, outgoing, incoming, turns, kinds, access, [], 1000.0)


def load_events(directory: Path) -> tuple[SpeedEvent, ...]:
    grouped: dict[tuple[float, float, float], list[int]] = {}
    path = directory / "realized_events.csv"
    if not path.exists():
        return ()
    with path.open(encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            key = (float(row["t_start_s"]), float(row["t_end_s"]), float(row["multiplier"]))
            grouped.setdefault(key, []).append(int(row["arc_id"]))
    return tuple(
        SpeedEvent(tuple(sorted(ids)), key[0], key[1], key[2])
        for key, ids in sorted(grouped.items())
    )


def load_planning_speed(directory: Path, params: Params) -> SpeedModel:
    """规划解码只读规划表。这里核对表头与自由流系数，模型仍按确定稿公式计算。"""
    path = directory / "planning_speeds.csv"
    with path.open(encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        raise ValueError("规划分时车速表是空的")
    first = rows[0]
    if abs(float(first["arterial_mps"]) - params.arterial_mps * 0.70) > 1e-6:
        raise ValueError("规划表 8:00 主干车速与确定稿不一致")
    return SpeedModel(params, ())
