"""班前世界。在线返修不在这次离线融合里重跑。"""
from td_synhgs.network import build_network
from td_synhgs.plan import world_from_instance
from td_synhgs.solomon import compute_mass_scale, load_instance


def make_world(name, seed, params):
    instance = load_instance(name)
    network = build_network(instance, params, seed)
    return world_from_instance(instance, network, compute_mass_scale(params), params, seed)
