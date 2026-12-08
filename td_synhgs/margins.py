"""在线判据：接机窗口余量与电量余量是否“不够”。

按用户选定的规则，只有下面任一情况才改计划：
- 接机窗口不够：某次尚未完成的接机，窗口余量 U − r < 0。U、r 与 simulate 记录在
  StopTrace.window 里的定义一致（U 为接机窗口上界，r 为接机开始时刻），
  simulate 判 "window" 违规的条件正是 start − upper > 0，即 U − r < 0。
- 电量不够：某次尚未完成接机的电量余量 < 0，即接机结束时余电低于 0.05 kWh 预留。
  这与 StopTrace.energy_margin_kwh 的零界一致。0.02 kWh 只是确定稿里的预警数，
  余量仍为正时不算“不够”。
- 计划不可行：simulate 判定整班不可行。

“偏紧但余量为正”（例如窗口余量 5 秒、电量余量 0.01 kWh）不算不够，不提前修复。
"""

from __future__ import annotations

from dataclasses import dataclass, field

from .simulate import SimResult

EPS = 1e-6


@dataclass
class SafetyStatus:
    feasible: bool
    window_bad: int = 0
    energy_bad: int = 0
    min_window_margin_s: float = float("inf")
    min_energy_margin_kwh: float = float("inf")
    window_stops: list[tuple] = field(default_factory=list)
    energy_stops: list[tuple] = field(default_factory=list)

    @property
    def window_insufficient(self) -> bool:
        return self.window_bad > 0

    @property
    def energy_insufficient(self) -> bool:
        return self.energy_bad > 0

    @property
    def needs_repair(self) -> bool:
        return (not self.feasible) or self.window_insufficient or self.energy_insufficient

    def summary(self) -> str:
        parts = []
        if not self.feasible:
            parts.append("整班不可行")
        if self.window_insufficient:
            parts.append(f"接机窗口不够 {self.window_bad} 次")
        if self.energy_insufficient:
            parts.append(f"电量不够 {self.energy_bad} 次")
        return "；".join(parts) if parts else "可行且窗口、电量都够"


def _recovery_finished(window: dict, t_now: float) -> bool:
    sigma = float(window.get("sigma", 30.0))
    return float(window.get("r", 0.0)) + sigma <= t_now + EPS


def assess_safety(result: SimResult, t_now: float = 0.0) -> SafetyStatus:
    """统计尚未完成接机的窗口余量 U−r 和电量余量，判断是否需要修复。"""
    status = SafetyStatus(feasible=bool(result.feasible))
    for tr in result.traces:
        if tr.kind in {"depot_out", "depot_in"}:
            continue
        key = (tr.truck_id, tr.stop_index, tr.customer_id)
        unfinished_here = False
        for w in tr.window:
            if _recovery_finished(w, t_now):
                continue
            unfinished_here = True
            margin = float(w["U"]) - float(w["r"])
            status.min_window_margin_s = min(status.min_window_margin_s, margin)
            if margin < -EPS:
                status.window_bad += 1
                if key not in status.window_stops:
                    status.window_stops.append(key)
        if unfinished_here and tr.energy_margin_kwh is not None:
            status.min_energy_margin_kwh = min(status.min_energy_margin_kwh, float(tr.energy_margin_kwh))
            if tr.energy_margin_kwh < -1e-9:
                status.energy_bad += 1
                if key not in status.energy_stops:
                    status.energy_stops.append(key)
    return status
