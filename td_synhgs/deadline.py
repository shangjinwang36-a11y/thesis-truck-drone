"""统一的时限墙。班前 180/600 秒和在线 1/3/5 秒都走这里，初始化和解码也计入。"""

from __future__ import annotations

import time


class DeadlineExceeded(Exception):
    """当前这次尝试已经到达时限，应停止并退回已找到的最好可行解。"""


def check_deadline(deadline: float | None) -> None:
    if deadline is not None and time.perf_counter() >= deadline:
        raise DeadlineExceeded()


def remaining(deadline: float | None) -> float:
    if deadline is None:
        return float("inf")
    return deadline - time.perf_counter()
