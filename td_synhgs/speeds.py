"""规划分时车速表与当天实现表。

规划车速 = 路等级自由流 × 时段系数。
实现表先复制规划表，再按种子把某一组相邻路段相对规划值上下浮动，持续 20 分钟。
事件开始之前，预测仍使用规划表。
"""

from __future__ import annotations

import random
from dataclasses import dataclass, field

from .params import Params
from .physics import SpeedChange


@dataclass(frozen=True)
class SpeedEvent:
    arc_ids: tuple[int, ...]
    t_start_s: float
    t_end_s: float
    multiplier: float


@dataclass
class SpeedModel:
    """knowledge_time 为 None 时使用全部事件（当天真实轨迹）。

    设为当前时刻时，只有已经开始的事件进入预测；尚未发生的未来时段仍按规划表。
    """

    params: Params
    events: tuple[SpeedEvent, ...] = ()
    knowledge_time: float | None = None
    freeflow_only: bool = False
    _visible: tuple[SpeedEvent, ...] = field(init=False, repr=False)

    def __post_init__(self) -> None:
        self._refresh()

    def _refresh(self) -> None:
        if self.knowledge_time is None:
            self._visible = self.events
        else:
            now = self.knowledge_time
            self._visible = tuple(e for e in self.events if e.t_start_s <= now + 1e-9)

    def with_knowledge(self, t_s: float | None) -> "SpeedModel":
        return SpeedModel(self.params, self.events, t_s, self.freeflow_only)

    def planning_mps(self, road_class: str, t_s: float) -> float:
        free = self.params.arterial_mps if road_class == "arterial" else self.params.branch_mps
        if self.freeflow_only:
            return free
        return free * self.params.period_factor(t_s)

    def speed_mps(self, road_class: str, t_s: float, arc_id: int | None = None) -> float:
        v = self.planning_mps(road_class, t_s)
        if arc_id is None:
            return v
        for event in self._visible:
            if event.t_start_s <= t_s < event.t_end_s and arc_id in event.arc_ids:
                v *= event.multiplier
        return v

    def change_at(self, road_class: str, t_s: float, arc_id: int | None = None) -> SpeedChange:
        v = self.speed_mps(road_class, t_s, arc_id)
        nxt = self.params.next_period_boundary(t_s)
        if arc_id is not None:
            for event in self._visible:
                if arc_id not in event.arc_ids:
                    continue
                if t_s < event.t_start_s:
                    nxt = min(nxt, event.t_start_s)
                elif t_s < event.t_end_s:
                    nxt = min(nxt, event.t_end_s)
        if nxt <= t_s:
            nxt = t_s + 1e-3
        return SpeedChange(v, nxt)


def build_events(
    corridors: list[tuple[int, ...]],
    seed: int,
    p: Params,
    amplitude: float | None = None,
) -> tuple[SpeedEvent, ...]:
    """从已保存的相邻路段组里按种子抽一组，浮动幅度默认 15%。"""
    if not corridors:
        return ()
    rng = random.Random(seed)
    amp = p.event_amplitude if amplitude is None else amplitude
    events: list[SpeedEvent] = []
    pool = list(corridors)
    rng.shuffle(pool)
    n = min(p.event_groups, len(pool))
    latest_start = max(0.0, p.horizon_s - p.event_duration_s)
    for group in pool[:n]:
        sign = rng.choice((-1.0, 1.0))
        t0 = rng.uniform(0.0, latest_start) if latest_start > 0 else 0.0
        events.append(
            SpeedEvent(
                arc_ids=tuple(group),
                t_start_s=t0,
                t_end_s=t0 + p.event_duration_s,
                multiplier=1.0 + sign * amp,
            )
        )
    return tuple(events)
