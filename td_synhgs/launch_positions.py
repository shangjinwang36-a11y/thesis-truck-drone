"""在已有航次上挪动放飞段并重绑。各臂的收尾抛光共用。"""
from __future__ import annotations

from dataclasses import replace

from .construct import _rebind_sorties
from .deadline import DeadlineExceeded, check_deadline
from .plan import Plan
from .simulate import simulate


def refine_launches(plan: Plan, result, world, speed, deadline):
    trials = 0
    best_plan, best = plan, result
    for route_index, route in enumerate(list(best_plan.trucks)):
        for flight_index, flight in enumerate(list(route.sorties)):
            check_deadline(deadline)
            launches = {
                max(0, flight.launch_leg - 1),
                flight.launch_leg,
                min(flight.recovery_index, flight.launch_leg + 1),
            }
            for launch in sorted(launches):
                if launch > flight.recovery_index:
                    continue
                flights = list(route.sorties)
                flights[flight_index] = replace(flight, launch_leg=launch)
                rebound = _rebind_sorties(world, route.stops, flights, speed, deadline)
                if rebound is None:
                    continue
                trucks = list(best_plan.trucks)
                trucks[route_index] = replace(route, sorties=rebound)
                trial = replace(best_plan, trucks=trucks)
                trials += 1
                try:
                    scored = simulate(trial, world, speed, deadline=deadline)
                except DeadlineExceeded:
                    return best_plan, best, trials
                if scored.feasible and (not best.feasible or scored.raw_cost + 1e-9 < best.raw_cost):
                    best_plan, best = trial, scored
                    route = best_plan.trucks[route_index]
    return best_plan, best, trials
