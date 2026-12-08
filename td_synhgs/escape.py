"""平台后的结构重启。各臂的 8% 逃逸预算都调用同一个函数。"""
from __future__ import annotations

from random import Random
from zlib import crc32

from .shared_search import flight_keys, structural_restart


def compound_search(plan, result, world, speed, deadline, moves, truck_index, keep_sorties=True):
    digest = crc32(repr(sorted(flight_keys(plan))).encode())
    rng = Random((int(digest) ^ int(truck_index)) & 0xFFFFFFFF)
    _rebuilt, _scored, meta = structural_restart(
        plan, world, speed, deadline, rng, keep_sorties=keep_sorties,
    )
    moves.append(meta)
