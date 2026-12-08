"""冷复算需要的读取和独立账本。稳定性研究本身不在这次重跑。"""
import json
from math import isclose

from td_synhgs.physics import total_cost
from td_synhgs.routing import clear_route_cache
from td_synhgs.simulate import simulate
from td_synhgs.speeds import SpeedModel


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def ledger(world, plan, result):
    assigned = [cid for truck in plan.trucks for cid in truck.assigned_customers()]
    recomputed = total_cost(result.truck_km, result.congestion_km, result.duty_s, result.energy_kwh, world.params)
    cost_ok = isclose(recomputed, result.raw_cost, abs_tol=1e-6)
    cover_ok = len(assigned) == len(set(assigned)) == len(world.customers) and set(assigned) == set(world.customers)
    return dict(
        feasible=bool(result.feasible) and cost_ok and cover_ok,
        deliveries=len(set(assigned)),
        cost=result.raw_cost,
        recomputed_cost=recomputed,
        violations=list(result.violations),
    )


def verify(plan, original, world):
    clear_route_cache()
    cold = simulate(plan, world, SpeedModel(world.params))
    if cold != original or not cold.feasible:
        raise ValueError("Cold replay differs from archived simulation or is infeasible")
    audit = ledger(world, plan, cold)
    if not audit["feasible"] or abs(audit["cost"] - cold.raw_cost) > 1e-6:
        raise ValueError(f"Independent ledger disagrees: {audit}")
    return audit
