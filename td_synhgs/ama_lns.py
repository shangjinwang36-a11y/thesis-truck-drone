"""AMA-LNS：自适应模因大邻域算法。本文的离线方法。

模因算法是遗传算法加上局部搜索，Moscato 的定义就是这两层绑在一次繁殖里，
不是解码之后另挂一个函数。这里的遗传层用巨路径、顺序交叉和偏置适应度，
和 Vidal 等人的混合遗传同一套种群规则，种群规模仍是场景里的 μ=6、λ=8。
局部搜索那一记用自适应大邻域的一步：按权重抽一个共用破坏/修复，作用在当前精英的巨路径上。

每一代的 λ 个子代，各自按当前模因比例决定来自交叉还是来自大邻域。
这一代结束后，哪一种子代更多次改写了全局最优，下一代就提高它的比例，
步长 0.1，比例限制在 0.2 到 0.8，避免一种繁殖方式消失。
大邻域的权重仍按 Ropke、Pisinger 的凸组合更新。

分时会合开约是共用算子，TD-SynHGS、ALNS-AW、Fan-Q 解码后也会调用。
它不构成本文方法。本文方法和对照的差别是：子代从哪一层产生，以及这个比例怎么改。
"""
from __future__ import annotations

from .deadline import check_deadline
from .hgs import _rank_key
from .permutation import ox
from .road_hgs import (
    RoadHGSSearch,
    education_budget,
    elite_evaluations,
    neighborhood_policy,
    population_fitness,
    retain_for_child,
)


class AmaLns(RoadHGSSearch):
    def __init__(self, world, seed, mu=None, lam=None, variant="paired", start=None, method_name=None):
        super().__init__(world, seed, mu=mu, lam=lam, variant=variant, start=start, method_name=method_name or "AMA-LNS")
        self.meme_rate = 0.5
        self.alns_weights = [1.0] * 12
        self.meme_wins = 0
        self.gene_wins = 0

    def _pick_action(self) -> int:
        total = sum(self.alns_weights)
        mark = self.rng.random() * total
        acc = 0.0
        for index, weight in enumerate(self.alns_weights):
            acc += weight
            if mark <= acc:
                return index
        return len(self.alns_weights) - 1

    def _reward_action(self, action: int, improved: bool) -> None:
        reward = 1.0 if improved else 0.0
        self.alns_weights[action] = 0.82 * self.alns_weights[action] + 0.18 * max(0.05, reward)

    def _generation(self, world, stage):
        if len(self.population) < 2 or self.decoder is None:
            return
        self.decoder.world = world
        self.decoder.speed = stage.speed
        _focus, phase, repeats = neighborhood_policy(self.stagnant)
        _remove, evals = education_budget(self.stagnant, False)
        weight = 0.15 if self.stagnant < 3 else 0.45
        fitness = population_fitness(self.population, weight)
        deadline = stage.main_end
        before = self.record.best.result.raw_cost if self.record.best is not None else None
        children = []
        child_orders = []
        elite = min(range(len(self.population)), key=lambda index: _rank_key(self.population[index]))
        meme_wins = 0
        gene_wins = 0
        for _child_index in range(self.lam):
            check_deadline(deadline)
            meme = self.rng.random() < self.meme_rate
            first = self._pick_index(fitness)
            second = self._pick_index(fitness)
            action = None
            if meme:
                order = self.orders[elite]
                anchor = elite
                action = self._pick_action()
                self.decoder.keep_sorties = False
                self.decoder.refresh_urgency(self.population[elite])
                for _move in range(repeats):
                    order = self.decoder.move(order, action, phase, self.rng, deadline)
                self.joint_calls += 1
            else:
                if self.rng.random() < 0.5:
                    order = ox(self.orders[first], self.orders[second], self.rng)
                else:
                    order = self.orders[first if _rank_key(self.population[first]) <= _rank_key(self.population[second]) else second]
                anchor = first
                use_retain = retain_for_child(self.keep_sorties, self.stagnant, False)
                self.decoder.keep_sorties = use_retain
                if use_retain:
                    self.decoder.use_flights(self.population[anchor].plan)
            order = tuple(order)
            cost_before = before if self.record.best is None else self.record.best.result.raw_cost
            ind = self.decoder.decode(order, deadline, max_evals=elite_evaluations() if meme else evals)
            ind = self._with_rendezvous(ind, world, stage.speed, deadline)
            improved = (
                self.record.best is not None
                and cost_before is not None
                and self.record.best.result.raw_cost < cost_before - 1e-9
            )
            if meme:
                self._reward_action(action, improved)
                meme_wins += int(improved)
            else:
                gene_wins += int(improved)
            children.append(ind)
            child_orders.append(order)
            self.crossovers += 1
        self.meme_wins += meme_wins
        self.gene_wins += gene_wins
        if meme_wins > gene_wins:
            self.meme_rate = min(0.8, self.meme_rate + 0.1)
        elif gene_wins > meme_wins:
            self.meme_rate = max(0.2, self.meme_rate - 0.1)
        paired = list(zip(self.orders, self.population)) + list(zip(child_orders, children))
        self.orders, self.population = self._survive(paired)
        after = self.record.best.result.raw_cost if self.record.best is not None else None
        if before is not None and after is not None and after < before - 1e-9:
            self.stagnant = 0
        elif before is None and after is not None:
            self.stagnant = 0
        else:
            self.stagnant += 1
