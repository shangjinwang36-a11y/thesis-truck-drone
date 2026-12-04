"""把班前计划写成确定稿要求的字段。"""

from __future__ import annotations

from .plan import Plan, World
from .routing import shortest_path
from .simulate import SimResult
from .speeds import SpeedModel


def describe_plan(plan: Plan, world: World, speed: SpeedModel, result: SimResult) -> dict:
    by_truck: dict[int, list] = {}
    for trace in result.traces:
        by_truck.setdefault(trace.truck_id, []).append(trace)
    trucks = []
    for route in plan.trucks:
        traces = by_truck.get(route.truck_id, [])
        node = world.depot_node
        depart = traces[0].departure_s if traces else 0.0
        legs = []
        customer_traces = [tr for tr in traces if tr.kind == "customer"]
        for trace in customer_traces:
            dest = world.customers[trace.customer_id].node
            path = shortest_path(world.network, node, dest, depart, speed)
            legs.append(
                {
                    "customer_id": trace.customer_id,
                    "ground": next(stop.ground for stop in route.stops if stop.customer_id == trace.customer_id),
                    "directed_arcs": list(path.arcs),
                    "arrival_s": trace.arrival_s,
                    "departure_s": trace.departure_s,
                    "latest_departure_s": trace.latest_departure_s,
                    "latest_command_s": trace.latest_command_s,
                    "window": trace.window,
                    "energy_margin_kwh": trace.energy_margin_kwh,
                }
            )
            node = dest
            depart = trace.departure_s
        back = shortest_path(world.network, node, world.depot_node, depart, speed)
        legs.append({"customer_id": None, "directed_arcs": list(back.arcs), "kind": "depot_return"})
        trucks.append(
            {
                "truck_id": route.truck_id,
                "drone_ids": [route.truck_id * 2, route.truck_id * 2 + 1],
                "customers": route.assigned_customers(),
                "legs": legs,
                "sorties": [
                    {
                        "drone_slot": sortie.drone_slot,
                        "customers": sortie.customers,
                        "launch_arc": sortie.launch_arc,
                        "launch_mileage_m": sortie.launch_mileage,
                        "recovery_index": sortie.recovery_index,
                        "recovery_customer": route.stops[sortie.recovery_index].customer_id,
                        "swap_before": sortie.swap_before,
                    }
                    for sortie in route.sorties
                ],
            }
        )
    return {
        "method": plan.method,
        "instance": plan.instance,
        "seed": plan.seed,
        "feasible": result.feasible,
        "violations": result.violations,
        "cost": result.cost,
        "truck_km": result.truck_km,
        "congestion_km": result.congestion_km,
        "drone_km": result.drone_km,
        "duty_s": result.duty_s,
        "energy_kwh": result.energy_kwh,
        "trucks": trucks,
    }
