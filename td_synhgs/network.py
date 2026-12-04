"""合成有向路网。

Solomon 客户点按工程补充的比例尺放到平面上，再接入 1 公里间距的有向网格。
网格是合成的，不是从地图描出来的。弧上不预插放飞候选点。
"""

from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass, field

from .params import Params
from .solomon import SolomonInstance


@dataclass
class Arc:
    ident: int
    tail: int
    head: int
    length_m: float
    road_class: str
    x1: float
    y1: float
    x2: float
    y2: float
    road_id: str


@dataclass
class Access:
    kind: str
    entity_id: int
    node: int
    arc_id: int
    mileage_m: float
    x: float
    y: float


@dataclass
class Network:
    synthetic: bool
    nodes: dict[int, tuple[float, float]]
    arcs: dict[int, Arc]
    outgoing: dict[int, list[int]]
    incoming: dict[int, list[int]]
    turn_allowed: dict[tuple[int, int], bool]
    turn_kind: dict[tuple[int, int], str]
    access: dict[str, Access]
    corridors: list[tuple[int, ...]] = field(default_factory=list)
    grid_spacing_m: float = 1000.0

    def point_on_arc(self, arc_id: int, mileage_m: float) -> tuple[float, float]:
        arc = self.arcs[arc_id]
        if arc.length_m <= 1e-9:
            return (arc.x1, arc.y1)
        ratio = min(1.0, max(0.0, mileage_m / arc.length_m))
        return (
            arc.x1 + ratio * (arc.x2 - arc.x1),
            arc.y1 + ratio * (arc.y2 - arc.y1),
        )


def launch_legal(mileage_m: float, length_m: float) -> bool:
    """连续里程，闭区间 [0, 路段全长]。不要求对齐任何离散步长。"""
    return -1e-9 <= mileage_m <= length_m + 1e-6


def recovery_same_truck(launch_truck: int, recovery_truck: int) -> bool:
    return launch_truck == recovery_truck


def _turn_kind(ax: float, ay: float, bx: float, by: float) -> str:
    cross = ax * by - ay * bx
    dot = ax * bx + ay * by
    if abs(cross) <= 1e-6 and dot < 0:
        return "uturn"
    if abs(cross) <= 1e-6:
        return "straight"
    return "left" if cross > 0 else "right"


def rebuild_incidence(arcs: dict[int, Arc]) -> tuple[dict[int, list[int]], dict[int, list[int]]]:
    outgoing: dict[int, list[int]] = {}
    incoming: dict[int, list[int]] = {}
    for arc in arcs.values():
        outgoing.setdefault(arc.tail, []).append(arc.ident)
        incoming.setdefault(arc.head, []).append(arc.ident)
    for values in outgoing.values():
        values.sort()
    for values in incoming.values():
        values.sort()
    return outgoing, incoming


def build_turns(arcs: dict[int, Arc], outgoing: dict[int, list[int]]) -> tuple[dict[tuple[int, int], bool], dict[tuple[int, int], str]]:
    allowed: dict[tuple[int, int], bool] = {}
    kind: dict[tuple[int, int], str] = {}
    for arc in arcs.values():
        ax, ay = arc.x2 - arc.x1, arc.y2 - arc.y1
        for nxt_id in outgoing.get(arc.head, []):
            nxt = arcs[nxt_id]
            label = _turn_kind(ax, ay, nxt.x2 - nxt.x1, nxt.y2 - nxt.y1)
            kind[(arc.ident, nxt_id)] = label
            allowed[(arc.ident, nxt_id)] = label != "uturn"
    return allowed, kind


def _reachable(outgoing, arcs, turns, start: int) -> set[int]:
    reached = {start}
    seen: set[int] = set()
    stack = list(outgoing.get(start, []))
    while stack:
        arc_id = stack.pop()
        if arc_id in seen:
            continue
        seen.add(arc_id)
        head = arcs[arc_id].head
        reached.add(head)
        for nxt in outgoing.get(head, []):
            if turns.get((arc_id, nxt), False):
                stack.append(nxt)
    return reached


def _reverse_reachable(incoming, arcs, turns, start: int) -> set[int]:
    reached = {start}
    seen: set[int] = set()
    stack = list(incoming.get(start, []))
    while stack:
        arc_id = stack.pop()
        if arc_id in seen:
            continue
        seen.add(arc_id)
        tail = arcs[arc_id].tail
        reached.add(tail)
        for prev in incoming.get(tail, []):
            if turns.get((prev, arc_id), False):
                stack.append(prev)
    return reached


def connected(outgoing, incoming, arcs, turns, root: int, targets: set[int]) -> bool:
    if not targets:
        return True
    forward = _reachable(outgoing, arcs, turns, root)
    backward = _reverse_reachable(incoming, arcs, turns, root)
    return targets <= forward and targets <= backward


def _project(arc: Arc, x: float, y: float) -> tuple[float, float]:
    dx, dy = arc.x2 - arc.x1, arc.y2 - arc.y1
    length2 = dx * dx + dy * dy
    if length2 <= 1e-12:
        return 0.0, math.hypot(x - arc.x1, y - arc.y1)
    ratio = ((x - arc.x1) * dx + (y - arc.y1) * dy) / length2
    ratio = min(1.0, max(0.0, ratio))
    px = arc.x1 + ratio * dx
    py = arc.y1 + ratio * dy
    return ratio * arc.length_m, math.hypot(x - px, y - py)


def _at(arc: Arc, mileage: float) -> tuple[float, float]:
    if arc.length_m <= 1e-9:
        return arc.x1, arc.y1
    ratio = mileage / arc.length_m
    return arc.x1 + ratio * (arc.x2 - arc.x1), arc.y1 + ratio * (arc.y2 - arc.y1)


def _same_dir(a: Arc, b: Arc) -> bool:
    return (a.x2 - a.x1) * (b.x2 - b.x1) + (a.y2 - a.y1) * (b.y2 - b.y1) > 0


def build_network(instance: SolomonInstance, p: Params, seed: int) -> Network:
    spacing = p.grid_spacing_m
    scale = p.solomon_unit_m
    depot_xy = (instance.depot.x * scale, instance.depot.y * scale)
    cust_xy = [(c.ident, c.x * scale, c.y * scale) for c in instance.customers]
    xs = [depot_xy[0], *[x for _, x, _ in cust_xy]]
    ys = [depot_xy[1], *[y for _, _, y in cust_xy]]
    min_x = math.floor(min(xs) / spacing) * spacing - spacing
    max_x = math.ceil(max(xs) / spacing) * spacing + spacing
    min_y = math.floor(min(ys) / spacing) * spacing - spacing
    max_y = math.ceil(max(ys) / spacing) * spacing + spacing
    x_lines = _ticks(min_x, max_x, spacing)
    y_lines = _ticks(min_y, max_y, spacing)
    n_x, n_y = len(x_lines), len(y_lines)
    nodes: dict[int, tuple[float, float]] = {}
    index: dict[tuple[int, int], int] = {}
    nid = 0
    for i, x in enumerate(x_lines):
        for j, y in enumerate(y_lines):
            nodes[nid] = (x, y)
            index[(i, j)] = nid
            nid += 1

    def line_class(idx: int, n_lines: int) -> str:
        if idx == 0 or idx == n_lines - 1 or idx % 2 == 0:
            return "arterial"
        return "branch"

    arcs: dict[int, Arc] = {}
    aid = 0

    def add(tail: int, head: int, road_class: str, road_id: str) -> Arc:
        nonlocal aid
        x1, y1 = nodes[tail]
        x2, y2 = nodes[head]
        arc = Arc(aid, tail, head, math.hypot(x2 - x1, y2 - y1), road_class, x1, y1, x2, y2, road_id)
        arcs[aid] = arc
        aid += 1
        return arc

    # 种子只决定内部支路的单行方向。主干（边界与偶数线）双向。
    h_sign = 1 if seed % 2 == 0 else -1
    v_sign = 1 if (seed // 2) % 2 == 0 else -1
    for j in range(n_y):
        road_class = line_class(j, n_y)
        for i in range(n_x - 1):
            a, b = index[(i, j)], index[(i + 1, j)]
            east, west = add(a, b, road_class, f"H{j}"), add(b, a, road_class, f"H{j}")
            if road_class == "branch":
                arcs.pop(west.ident if h_sign > 0 else east.ident)
    for i in range(n_x):
        road_class = line_class(i, n_x)
        for j in range(n_y - 1):
            a, b = index[(i, j)], index[(i, j + 1)]
            north, south = add(a, b, road_class, f"V{i}"), add(b, a, road_class, f"V{i}")
            if road_class == "branch":
                arcs.pop(south.ident if v_sign > 0 else north.ident)

    outgoing, incoming = rebuild_incidence(arcs)
    turns, kinds = build_turns(arcs, outgoing)
    root = index[(n_x // 2, n_y // 2)]
    if not connected(outgoing, incoming, arcs, turns, root, set(nodes)):
        raise RuntimeError("合成路网在接入客户之前不连通，种子朝向需要补弧")

    points = [("depot", 0, depot_xy[0], depot_xy[1])]
    points.extend((f"c{cid}", cid, x, y) for cid, x, y in cust_xy)
    arcs, nodes, access = _attach(arcs, nodes, points, p.access_merge_m)
    outgoing, incoming = rebuild_incidence(arcs)
    turns, kinds = build_turns(arcs, outgoing)
    depot_node = access["depot"].node
    targets = {item.node for item in access.values()}
    _ban_lefts(outgoing, incoming, arcs, turns, kinds, depot_node, targets, seed)
    if not connected(outgoing, incoming, arcs, turns, depot_node, targets):
        for key, label in kinds.items():
            if label == "left":
                turns[key] = True
    return Network(
        synthetic=True,
        nodes=nodes,
        arcs=arcs,
        outgoing=outgoing,
        incoming=incoming,
        turn_allowed=turns,
        turn_kind=kinds,
        access=access,
        corridors=_corridors(arcs),
        grid_spacing_m=spacing,
    )


def _ticks(start: float, end: float, spacing: float) -> list[float]:
    values = []
    v = start
    while v <= end + 1e-6:
        values.append(round(v, 6))
        v += spacing
    return values


def _attach(arcs, nodes, points, merge_m: float):
    next_node = max(nodes) + 1
    next_arc = max(arcs) + 1
    projections = []
    for key, entity, x, y in points:
        best_d = float("inf")
        best_arc = None
        best_m = 0.0
        for arc in arcs.values():
            mileage, dist = _project(arc, x, y)
            if dist < best_d - 1e-9 or (abs(dist - best_d) <= 1e-9 and (best_arc is None or arc.ident < best_arc.ident)):
                best_d = dist
                best_arc = arc
                best_m = mileage
        assert best_arc is not None
        projections.append((key, entity, x, y, best_arc.ident, best_m))

    grouped: dict[int, list] = {}
    for item in projections:
        grouped.setdefault(item[4], []).append(item)

    access: dict[str, Access] = {}
    for arc_id, group in grouped.items():
        arc = arcs[arc_id]
        interiors = []
        endpoints = []
        for key, entity, x, y, _, mileage in group:
            if mileage <= merge_m:
                endpoints.append((key, entity, x, y, "tail"))
            elif mileage >= arc.length_m - merge_m:
                endpoints.append((key, entity, x, y, "head"))
            else:
                interiors.append((mileage, key, entity, x, y))
        interiors.sort(key=lambda item: item[0])
        if interiors:
            del arcs[arc_id]
            cut_nodes = []
            for mileage, key, entity, x, y in interiors:
                node = next_node
                next_node += 1
                nodes[node] = _at(arc, mileage)
                cut_nodes.append((mileage, node, key, entity, x, y))
            chain = [(0.0, arc.tail), *[(m, n) for m, n, *_rest in cut_nodes], (arc.length_m, arc.head)]
            sub_ids = []
            for (m0, n0), (m1, n1) in zip(chain, chain[1:]):
                x1, y1 = nodes[n0]
                x2, y2 = nodes[n1]
                arcs[next_arc] = Arc(
                    next_arc, n0, n1, math.hypot(x2 - x1, y2 - y1), arc.road_class, x1, y1, x2, y2, arc.road_id
                )
                sub_ids.append(next_arc)
                next_arc += 1
            for i, (_m, node, key, entity, x, y) in enumerate(cut_nodes):
                sub = arcs[sub_ids[i]]
                access[key] = Access(_kind(key), entity, node, sub.ident, sub.length_m, x, y)
        for key, entity, x, y, which in endpoints:
            if which == "tail":
                found = _arc_from(arcs, arc.tail, arc)
                access[key] = Access(_kind(key), entity, arc.tail, found.ident, 0.0, x, y)
            else:
                found = _arc_into(arcs, arc.head, arc)
                access[key] = Access(_kind(key), entity, arc.head, found.ident, found.length_m, x, y)
        if not interiors and not endpoints:
            continue
    return arcs, nodes, access


def _kind(key: str) -> str:
    return "depot" if key == "depot" else "customer"


def _arc_from(arcs: dict[int, Arc], node: int, like: Arc) -> Arc:
    matches = [a for a in arcs.values() if a.tail == node and a.road_id == like.road_id and _same_dir(like, a)]
    if not matches:
        matches = [a for a in arcs.values() if a.tail == node]
    return min(matches, key=lambda a: a.ident)


def _arc_into(arcs: dict[int, Arc], node: int, like: Arc) -> Arc:
    matches = [a for a in arcs.values() if a.head == node and a.road_id == like.road_id and _same_dir(like, a)]
    if not matches:
        matches = [a for a in arcs.values() if a.head == node]
    return min(matches, key=lambda a: a.ident)


def _ban_lefts(outgoing, incoming, arcs, turns, kinds, root, targets, seed: int) -> None:
    for key in sorted(k for k, label in kinds.items() if label == "left"):
        digest = hashlib.sha256(f"{seed}:{key[0]}:{key[1]}".encode()).digest()
        if digest[0] % 5 != 0:
            continue
        turns[key] = False
        if not connected(outgoing, incoming, arcs, turns, root, targets):
            turns[key] = True


def _corridors(arcs: dict[int, Arc]) -> list[tuple[int, ...]]:
    by_road: dict[str, list[Arc]] = {}
    for arc in arcs.values():
        by_road.setdefault(arc.road_id, []).append(arc)
    corridors = []
    for road_id in sorted(by_road):
        group = sorted(by_road[road_id], key=lambda a: (a.x1, a.y1, a.y2, a.x2, a.ident))
        chain: list[Arc] = []
        for arc in group:
            if chain and _same_dir(chain[-1], arc) and math.hypot(chain[-1].x2 - arc.x1, chain[-1].y2 - arc.y1) < 1.0:
                chain.append(arc)
            else:
                if len(chain) >= 2:
                    corridors.append(tuple(a.ident for a in chain))
                chain = [arc]
        if len(chain) >= 2:
            corridors.append(tuple(a.ident for a in chain))
    return corridors
