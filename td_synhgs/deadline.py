"""统一的时限墙。班前 180/600 秒和在线 1/3/5 秒都走这里，初始化和解码也计入。"""

from __future__ import annotations

import time


class DeadlineExceeded(Exception):
    """当前这次尝试已经到达时限，应停止并退回已找到的最好可行解。"""


# 本文在线方法在一次调用期间武装墙钟。未武装时（快速 ALNS、仅原站等待、班前）
# 下面两个值保持 None，check_deadline 与原先一样只看显式传入的时限。
_wall: float | None = None
_cap: float | None = None


def arm_wall(deadline: float | None) -> float | None:
    """把本次调用的硬墙钟记下来。返回先前的墙，供 finally 恢复。"""
    global _wall
    previous = _wall
    _wall = deadline
    return previous


def disarm_wall(previous: float | None) -> None:
    global _wall
    _wall = previous


def push_cap(deadline: float | None) -> float | None:
    """在已武装的墙钟之内再压一条更早的阶段上限。未传入或更晚的上限不覆盖。"""
    global _cap
    previous = _cap
    if deadline is not None and (_cap is None or deadline < _cap):
        _cap = deadline
    return previous


def pop_cap(previous: float | None) -> None:
    global _cap
    _cap = previous


def active_limit() -> float | None:
    """当前最紧的时限。墙钟和阶段上限都没武装时为 None。"""
    if _cap is None:
        return _wall
    if _wall is None:
        return _cap
    return _cap if _cap < _wall else _wall


def check_deadline(deadline: float | None) -> None:
    limit = deadline
    extra = active_limit()
    if extra is not None and (limit is None or extra < limit):
        limit = extra
    if limit is not None and time.perf_counter() >= limit:
        raise DeadlineExceeded()


def remaining(deadline: float | None) -> float:
    if deadline is None:
        return float("inf")
    return deadline - time.perf_counter()
