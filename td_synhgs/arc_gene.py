"""ARG-GA：同车弧上遗传算法。本文的离线方法。

自适应模因加大邻域不是新算法。Nalepa 与 Blocho（Soft Computing, 2016）
已经做了车辆路径的自适应模因算法。Voigt 等人（Computers & Operations Research, 2022）
的 HALNS 是大邻域产生种群再做交叉。2025–2026 的卡车–无人机文献里，
模因加大邻域、带时间依赖的 ALNS、把卡车路径和放飞/接机一起编码的遗传算法都出现了。
那些工作要么在节点放飞，要么允许无人机换一辆卡车接回来。

这里锁定的规则相反：放飞点是本车某条行驶弧上的连续里程，接机只能是这辆车后面的客户点，
不跨车，一趟不超过 4 kg，卡车上的时间用 IGP。染色体因此不是客户排列。
一个基因是一份契约：哪些客户、弧从哪个客户之后开始、里程落在弧的 5% 到 95%、
在哪个本车客户点接机、用哪一个机位。交叉和变异只写出仍然满足 IGP 会合的基因。
不满足的基因不会先生成再交给外面的修复模块。

种群规模与对照 TD-SynHGS 相同，μ=6、λ=8。适应度是全程仿真的整班费用。
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from random import Random
from time import perf_counter

from .aerial_insert import improve_air_insertions
from .construct import _bind_sortie_path, build_plan
from .deadline import DeadlineExceeded, check_deadline
from .hgs import _deadline_stub, _empty_plan, _evaluate, _rank_key
from .permutation import Decoder, ox
from .search_budget import SearchRecord, Stage, spend_search_budget
from .plan import Plan, Sortie, Stop, TruckRoute
from .rendezvous import igp_rendezvous_holds, truck_seconds
from .shared_search import rebind_plan, road_meters
from .speeds import SpeedModel


@dataclass(frozen=True)
class ArcGene:
    customers: tuple[int, ...]
    launch_after: int
    recovery: int
    mileage_ratio: float
    slot: int


def _road(table, left: int, right: int) -> float:
    return table.get(left, {}).get(right, float("inf"))


def _straight(world, left: int, right: int) -> float:
    if left == 0:
        ax, ay = world.depot_xy
    else:
        node = world.customers[left]
        ax, ay = node.x, node.y
    if right == 0:
        bx, by = world.depot_xy
    else:
        node = world.customers[right]
        bx, by = node.x, node.y
    return ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5


def departures_along(route, world, speed, meters) -> dict:
    """沿地面停靠用 IGP 累加出发时刻。仓库为 0。"""
    clock = 0.0
    prev = 0
    found = {0: 0.0}
    for cid in route:
        dist = _road(meters, prev, cid)
        if dist < float("inf"):
            clock += truck_seconds(dist, clock, speed)
        clock += world.params.ground_s
        found[cid] = clock
        prev = cid
    return found


def gene_legal(gene: ArcGene, route: tuple, world, speed, meters) -> bool:
    """基因只能落在同一辆车的地面序列上，并且 IGP 会合成立。"""
    if gene.recovery not in route or gene.recovery in gene.customers:
        return False
    if not gene.customers or any(cid not in route or cid == gene.recovery for cid in gene.customers):
        return False
    if abs(gene.mileage_ratio - 0.5) > 0.45:
        return False
    mass = sum(world.mass(cid) for cid in gene.customers)
    if mass > world.params.drone_kg + 1e-9:
        return False
    rec_at = route.index(gene.recovery)
    if gene.launch_after == 0:
        launch_at = -1
    elif gene.launch_after in route:
        launch_at = route.index(gene.launch_after)
    else:
        return False
    if launch_at >= rec_at:
        return False
    if any(route.index(cid) > rec_at or route.index(cid) <= launch_at for cid in gene.customers):
        return False
    flown = set(gene.customers)
    ground = tuple(cid for cid in route if cid not in flown)
    if gene.recovery not in ground:
        return False
    if gene.launch_after != 0 and gene.launch_after not in ground:
        return False
    depart = departures_along(ground, world, speed, meters)
    when = depart.get(gene.launch_after, 0.0)
    gap = _road(meters, gene.launch_after, gene.recovery)
    cursor = gene.launch_after
    drone = 0.0
    for cid in gene.customers:
        drone += _straight(world, cursor, cid)
        cursor = cid
    drone += _straight(world, cursor, gene.recovery)
    return igp_rendezvous_holds(gap, drone, when, speed, world.params, len(gene.customers))


def keep_legal(genes, routes, world, speed, meters) -> tuple:
    """按基因顺序收下仍合法、且客户不重复的契约。"""
    used = set()
    slots = {}
    kept = []
    for gene in genes:
        if any(cid in used for cid in gene.customers):
            continue
        host = next((index for index, route in enumerate(routes) if gene.recovery in route), None)
        if host is None or not gene_legal(gene, routes[host], world, speed, meters):
            continue
        busy = slots.setdefault(host, set())
        if gene.slot in busy and len(busy) >= world.params.drones_per_truck:
            continue
        kept.append(gene)
        used.update(gene.customers)
        busy.add(gene.slot)
    return tuple(kept)


def cross_orders(first, second, rng: Random):
    return tuple(ox(tuple(first), tuple(second), rng))


def phenotype(order, genes, decoder, world, speed, meters, deadline, method: str) -> Plan | None:
    """只把合法基因装进切分后的各车。非法基因在装入前已经被丢掉。"""
    splits = decoder.split(tuple(order), deadline)
    if not splits:
        return None
    routes = tuple(tuple(route) for route in splits[0] if route)
    while len(routes) < world.n_trucks:
        routes = routes + ((),)
    routes = routes[: world.n_trucks]
    legal = keep_legal(genes, routes, world, speed, meters)
    trucks = []
    for index, route in enumerate(routes):
        mine = [gene for gene in legal if gene.recovery in route]
        flying = {cid for gene in mine for cid in gene.customers}
        ground = [cid for cid in route if cid not in flying]
        stops = [Stop(cid, True) for cid in ground]
        sorties = []
        for gene in mine:
            rec_i = ground.index(gene.recovery)
            launch_leg = 0 if gene.launch_after == 0 else ground.index(gene.launch_after) + 1
            if launch_leg > rec_i or launch_leg >= len(stops):
                continue
            bound = _bind_sortie_path(
                world, stops, launch_leg, speed, deadline, mileage_ratio=gene.mileage_ratio,
            )
            if bound is None:
                continue
            arc_id, mileage = bound
            sorties.append(Sortie(
                gene.slot, list(gene.customers), launch_leg, arc_id, mileage, rec_i, False,
            ))
        trucks.append(TruckRoute(index, stops, sorties))
    covered = [cid for truck in trucks for cid in truck.assigned_customers()]
    if len(covered) != len(set(covered)) or set(covered) != set(order):
        return None
    return Plan(method, world.instance_name, world.seed, trucks)


class ArcGeneGA:
    def __init__(self, world, seed, mu=None, lam=None, start=None, method_name=None):
        self.world = world
        self.start = start
        self.method = method_name or "ARG-GA"
        self.mu = world.params.mu if mu is None else mu
        self.lam = world.params.lam if lam is None else lam
        self.rng = Random(seed)
        self.record = SearchRecord()
        self.population: list = []
        self.orders: list = []
        self.genes: list = []
        self.births = 0
        self.kept_genes = 0
        self.use_rendezvous = True
        self.keep_sorties = True
        self.distance = "road"
        self.use_joint = True
        self.use_restart = True
        self.refine_departures = True
        self.decoder = None

    def shared_layer(self) -> dict:
        return dict(
            retain=bool(self.keep_sorties),
            road_insertion=self.distance == "road",
            joint_rebuild=bool(self.use_joint),
            structural_restart=bool(self.use_restart),
            rendezvous=bool(self.use_rendezvous),
        )

    def advance(self, world, seconds):
        self.world = world
        return spend_search_budget(self, world, seconds)

    def _advance_stage(self, world, stop, main_only):
        seconds = max(0.0, stop - perf_counter())
        speed = SpeedModel(world.params)
        stage = Stage(
            self.record, world, speed, seconds, True, stop=stop, main_only=main_only,
            keep_sorties=False, refine=self.refine_departures is not None,
        )
        interrupted = False
        with stage.observing():
            try:
                self._ensure(world, speed, stage.main_end)
                while perf_counter() < stage.main_end:
                    check_deadline(stage.main_end)
                    stage.keep_sorties = False
                    stage.try_escape()
                    self._generation(world, speed, stage.main_end)
            except DeadlineExceeded:
                interrupted = perf_counter() < stage.main_end
            if not main_only:
                stage.polish(
                    lambda plan, result, host, spd, until: improve_air_insertions(
                        plan, result, host, spd, until, keep=False,
                    ),
                    self.record.best,
                )
        if self.record.best is not None:
            self.record.best.plan.method = self.method
            return self.record.best, interrupted
        if self.population:
            return min(self.population, key=_rank_key), interrupted
        return _deadline_stub(_empty_plan(world, self.method), self.method), interrupted

    def _ensure(self, world, speed, deadline):
        if self.population:
            return
        meters = road_meters(world, deadline)
        if self.start is not None:
            prepared = rebind_plan(self.start, world, speed, deadline)
        else:
            prepared = build_plan(world, self.method, self.rng, peel=False, deadline=deadline)
        first = _evaluate(prepared, world, speed, self.method, deadline)
        self.decoder = Decoder(world, first, speed, False, "road")
        self._store(first, tuple(cid for seq in _sequences_of(first.plan) for cid in seq), ())
        for order in list(self.decoder.seeds)[: self.mu]:
            check_deadline(deadline)
            order = tuple(order)
            if set(order) != set(world.customers):
                continue
            plan = phenotype(order, (), self.decoder, world, speed, meters, deadline, self.method)
            if plan is None:
                continue
            self._store(_evaluate(plan, world, speed, self.method, deadline), order, ())
            if len(self.population) >= self.mu:
                break

    def _store(self, ind, order, genes):
        if any(old.signature == ind.signature for old in self.population):
            return
        self.population.append(ind)
        self.orders.append(tuple(order))
        self.genes.append(tuple(genes))
        if len(self.population) > self.mu:
            worst = max(range(len(self.population)), key=lambda index: _rank_key(self.population[index]))
            del self.population[worst]
            del self.orders[worst]
            del self.genes[worst]

    def _generation(self, world, speed, deadline):
        if len(self.population) < 2:
            return
        meters = road_meters(world, deadline)
        for _child in range(self.lam):
            check_deadline(deadline)
            left = self._tournament()
            right = self._tournament()
            order = cross_orders(self.orders[left], self.orders[right], self.rng)
            if set(order) != set(world.customers):
                continue
            inherited = self.genes[left] + self.genes[right]
            plan = phenotype(order, inherited, self.decoder, world, speed, meters, deadline, self.method)
            if plan is None:
                continue
            ind = _evaluate(plan, world, speed, self.method, deadline)
            self.births += 1
            legal = keep_legal(inherited, _routes_of(plan), world, speed, meters)
            self.kept_genes += len(legal)
            mutated = self._mutate(order, legal, world, speed, meters)
            if mutated != legal:
                revised = phenotype(order, mutated, self.decoder, world, speed, meters, deadline, self.method)
                if revised is not None:
                    alt = _evaluate(revised, world, speed, self.method, deadline)
                    if _rank_key(alt) < _rank_key(ind):
                        ind, legal = alt, mutated
            self._store(ind, order, legal)

    def _mutate(self, order, genes, world, speed, meters):
        genes = list(genes)
        if genes and self.rng.random() < 0.5:
            index = self.rng.randrange(len(genes))
            gene = genes[index]
            slid = replace(
                gene,
                mileage_ratio=min(0.95, max(0.05, gene.mileage_ratio + self.rng.choice((-0.1, 0.1)))),
            )
            trial = genes[:index] + [slid] + genes[index + 1:]
            return tuple(trial)
        if self.rng.random() < 0.5 and genes:
            genes.pop(self.rng.randrange(len(genes)))
            return tuple(genes)
        return tuple(genes)

    def _tournament(self) -> int:
        group = [self.rng.randrange(len(self.population)) for _ in range(min(2, len(self.population)))]
        return min(group, key=lambda index: _rank_key(self.population[index]))


def _sequences_of(plan: Plan):
    rows = []
    for truck in plan.trucks:
        seq = [stop.customer_id for stop in truck.stops if stop.ground]
        for sortie in truck.sorties:
            for cid in sortie.customers:
                if cid not in seq:
                    seq.append(cid)
        rows.append(seq)
    return rows


def _routes_of(plan: Plan):
    return tuple(tuple(cid for cid in truck.assigned_customers()) for truck in plan.trucks)
