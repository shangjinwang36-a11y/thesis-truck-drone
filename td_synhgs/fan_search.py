"""Wall-clock adaptation of Fan et al. (Systems 14, 1289), sections 4.2–4.5."""
from collections import Counter, deque
from math import exp, log
from random import Random
from time import perf_counter

from .aerial_insert import improve_air_insertions
from .construct import build_plan
from .deadline import DeadlineExceeded, check_deadline
from .hgs import _deadline_stub, _empty_plan, _evaluate, _rank_key, _sequences
from .permutation import Decoder, mutate, ox, pressure
from .search_budget import SearchRecord, Stage, spend_search_budget
from .shared_search import rebind_plan, structural_restart
from .speeds import SpeedModel


def q_hgalns(world,time_limit_s,seed):
    return ComparisonSearch("Fan-Q",seed).advance(world,time_limit_s)


class ComparisonSearch:
    def __init__(self,method,seed,start=None):
        if method not in ("Fan-Q","ALNS-AW","SA"):
            raise ValueError(method)
        self.method,self.start=method,start
        # 经典 ALNS 用权重，Fan-Q 用 Q 表。显示名可以改，选择器在这里定死。
        self.weight_adaptive = method == "ALNS-AW"
        self.use_rendezvous = True
        # 共用层默认打开：航次保留、路网米、联合重建、结构重启。
        # Q-original 只在求解器造好之后把保留关掉，并写进协议。
        self.keep_sorties=True
        self.distance="road"
        self.use_joint=True
        self.use_restart=True
        self.refine_departures=True
        self.shared_restarts=0
        self.rng=Random(seed)
        self.record=SearchRecord()
        self.table={}
        self.weights=[1.]*12
        self.history=deque(maxlen=20)
        self.population=[]
        self.actions=Counter()
        self.restart_count=self.steps=self.refinements=self.hg_decodes=self.hg_children=0
        self.best_order=self.current_order=self.current=None
        self.stagnant=0
        self.decodes=0

    def state(self,progress,margin):
        recent=2 if any(new for _,new in self.history) else int(any(ok for ok,_ in self.history))
        return (int(progress>=.30)+int(progress>=.70),recent,int(margin>.005)+int(margin>.05))

    def synchronize(self, candidate, order, world, speed, deadline):
        """共用的分时会合开约。各对照臂默认都走。更好才替换候选。"""
        if not self.use_rendezvous or candidate is None or not candidate.result.feasible:
            return candidate, order
        from .rendezvous import apply_rendezvous
        found = apply_rendezvous(candidate.plan, candidate.result, world, speed, deadline, self.rng)
        if found is None:
            return candidate, order
        trial, _key = found
        repaired = _evaluate(trial, world, speed, self.method, deadline)
        if not repaired.result.feasible or not _rank_key(repaired) < _rank_key(candidate):
            return candidate, order
        new_order = tuple(cid for seq in _sequences(repaired.plan) for cid in seq)
        if len(new_order) != len(set(new_order)) or len(new_order) != len(order):
            return candidate, order
        return repaired, new_order

    def action(self,state,progress):
        if self.weight_adaptive:
            return self.rng.choices(range(12),self.weights)[0]
        q=self.table.setdefault(state,[.05]*12)
        if self.rng.random()<.30-.20*progress:
            return self.rng.randrange(12)
        best=max(q)
        return self.rng.choice([i for i,v in enumerate(q) if v==best])

    def update(self,state,action,next_state,reward):
        if self.weight_adaptive:
            self.weights[action]=.82*self.weights[action]+.18*max(.05,1+reward)
        else:
            values=self.table.setdefault(state,[.05]*12)
            target=reward+.65*max(self.table.setdefault(next_state,[.05]*12))
            values[action]+=.18*(target-values[action])

    def initialize(self,decoder,until):
        current=(self.current_order,self.current)
        population=[current]
        self.population=population
        begin=perf_counter()
        # Keep part of the charged initialization time for genetic reproduction.
        fill_end=begin+.45*(until-begin)
        try:
            for i in range(1,50):
                check_deadline(fill_end)
                if i<len(decoder.seeds):
                    order=decoder.seeds[i]
                else:
                    order=self.rng.choice(decoder.seeds[:6])
                    for _ in range(self.rng.randint(1,4)):
                        order=mutate(order,self.rng)
                population.append((order,decoder.decode(order,fill_end)))
        except DeadlineExceeded:
            pass
        key=lambda item:_rank_key(item[1])
        try:
            for _ in range(100):
                check_deadline(until)
                pool=sorted(population,key=key)[:2]
                while len(pool)<50:
                    check_deadline(until)
                    a,b=[min(self.rng.choices(population,k=3),key=key)[0] for _ in range(2)]
                    order=ox(a,b,self.rng) if self.rng.random()<.85 else a
                    if self.rng.random()<.15:
                        order=mutate(order,self.rng)
                    pool.append((order,decoder.decode(order,until)))
                    self.hg_children+=1
                population=pool
        except DeadlineExceeded:
            if 'pool' in locals():
                population=sorted(population+pool,key=key)[:50]
        self.population=population
        self.current_order,self.current=min(population,key=key)
        self.hg_decodes=decoder.count

    def refine(self,decoder,order,current,limit,until):
        for i in range(limit):
            check_deadline(until)
            decoder.use_flights(current.plan)
            trial=mutate(order,self.rng,i%3)
            ind=decoder.decode(trial,until)
            self.refinements+=1
            if _rank_key(ind)<_rank_key(current):
                order,current=trial,ind
        return order,current

    def shared_layer(self):
        return dict(
            retain=bool(self.keep_sorties),
            road_insertion=self.distance=="road",
            joint_rebuild=bool(self.use_joint),
            structural_restart=bool(self.use_restart),
            rendezvous=bool(self.use_rendezvous),
        )

    def restart(self,decoder,state,progress,until):
        if self.use_restart and self.current is not None:
            structural_restart(
                self.current.plan, decoder.world, decoder.speed, until, self.rng,
                keep_sorties=self.keep_sorties,
            )
            self.shared_restarts+=1
        order,origin=((self.best_order,self.best_ind) if self.rng.random()<.7
                      else self.rng.choice(self.population))
        decoder.refresh_urgency(origin)
        decoder.use_flights(origin.plan)
        for _ in range(4):
            action=self.action(state,progress)
            order=decoder.move(order,action,state[0],self.rng,until)
        candidate=decoder.decode(order,until)
        if candidate.result.feasible:
            self.current_order,self.current=order,candidate
        self.restart_count+=1
        self.stagnant=0

    def sync_archive(self, decoder=None, *, resume=False):
        best=self.record.best
        if best is None:
            return
        if not hasattr(self,"best_ind") or _rank_key(best)<_rank_key(self.best_ind):
            self.best_ind=best
            self.best_order=tuple(c for seq in _sequences(best.plan) for c in seq)
        if decoder is not None:
            cached=decoder.cache.get(self.best_order)
            if cached is None or _rank_key(self.best_ind)<_rank_key(cached):
                if cached is None and len(decoder.cache)>=128:
                    decoder.cache.pop(next(iter(decoder.cache)))
                decoder.cache[self.best_order]=self.best_ind
        if resume and (self.current is None or _rank_key(self.best_ind)<_rank_key(self.current)):
            self.current_order,self.current=self.best_order,self.best_ind

    def advance(self,world,seconds):
        return spend_search_budget(self,world,seconds)

    def _advance_stage(self,world,stop,main_only):
        seconds=max(0.,stop-perf_counter())
        stage=Stage(self.record,world,SpeedModel(world.params),seconds,True,stop=stop,main_only=main_only,
                    keep_sorties=self.keep_sorties,refine=self.refine_departures is not None)
        refine_seconds=seconds*.025 if self.method!="SA" and not main_only else 0.
        interrupted=False
        until=stage.main_end
        with stage.observing():
            try:
                self.sync_archive(resume=True)
                if self.current is not None:
                    plan=self.current.plan
                elif self.start is not None:
                    plan=rebind_plan(self.start,world,stage.speed,stage.main_end)
                else:
                    plan=build_plan(world,self.method,self.rng,deadline=stage.main_end)
                ind=_evaluate(plan,world,stage.speed,self.method,stage.main_end)
                if self.current is None:
                    self.current=ind
                    self.reference=ind
                decoder=Decoder(world,self.reference,stage.speed,self.keep_sorties,self.distance)
                decoder.cache[decoder.cache_key(decoder.initial)]=self.reference
                first=self.current_order is None
                if first:
                    self.current_order=decoder.initial
                    if self.method!="SA":
                        self.initialize(decoder,stage.start+seconds*.20)
                    self.best_order=self.current_order
                    self.best_ind=self.current
                if self.method!="SA" and first:
                    try:
                        self.current_order,self.current=self.refine(decoder,self.current_order,self.current,10,
                                                        min(stage.main_end,perf_counter()+seconds*.025))
                    except DeadlineExceeded:
                        pass
                if _rank_key(self.current)<_rank_key(self.best_ind):
                    self.best_order,self.best_ind=self.current_order,self.current
                t0=60. if self.method=="SA" else max(.001,.02*self.current.result.cost/log(2))
                main_start=perf_counter()
                until=stage.main_end-refine_seconds
                last_restart=None
                recent_restart=self.steps
                while perf_counter()<until:
                    self.sync_archive(decoder)
                    escaped=stage.try_escape()
                    until=stage.main_end-refine_seconds
                    if escaped and _rank_key(escaped)<_rank_key(self.current):
                        self.current=escaped
                        self.current_order=tuple(c for seq in _sequences(escaped.plan) for c in seq)
                        if _rank_key(escaped)<_rank_key(self.best_ind):
                            self.best_order,self.best_ind=self.current_order,escaped
                    progress=1. if main_only else max(0.,min(1.,(perf_counter()-main_start)/max(until-main_start,1e-9)))
                    margin=pressure(self.current,world)
                    state=self.state(progress,margin)
                    decoder.use_flights(self.current.plan)
                    if self.method=="SA":
                        order=mutate(self.current_order,self.rng,self.rng.randrange(5))
                    else:
                        action=self.action(state,progress)
                        self.actions[action]+=1
                        decoder.refresh_urgency(self.current)
                        order=decoder.move(self.current_order,action,state[0],self.rng,until)
                    candidate=decoder.decode(order,until)
                    candidate, order = self.synchronize(candidate, order, world, stage.speed, until)
                    delta=candidate.result.cost-self.current.result.cost
                    temp=(t0*(.02/t0)**progress if self.method=="SA" else t0*1e-4**progress)
                    if last_restart is not None:
                        temp=max(temp,.15*t0*1e-4**((progress-last_restart)/max(1-last_restart,.0001)))
                    accepted=candidate.result.feasible and (delta<=0 or self.rng.random()<exp(-delta/max(temp,1e-12)))
                    new=candidate.result.feasible and _rank_key(candidate)<_rank_key(self.best_ind)
                    self.stagnant=0 if new else self.stagnant+1
                    self.history.append((accepted,new))
                    if self.method!="SA":
                        pnew=pressure(candidate,world)
                        gain=max(-1.,min(1.,-delta/max(.002*self.current.result.cost,.000001)))
                        reward=(.1 if accepted else -.2)+float(new)+.7*gain+.2*(margin-pnew)
                        next_margin=pnew if accepted else margin
                        self.update(state,action,self.state(progress,next_margin),reward)
                    if accepted:
                        self.current_order,self.current=order,candidate
                    if new:
                        self.best_order,self.best_ind=order,candidate
                    self.steps+=1
                    if self.method!="SA" and self.steps%(70 if len(order)==50 else 90)==0:
                        self.current_order,self.current=self.refine(decoder,self.current_order,self.current,
                                                          10 if len(order)==50 else 14,until)
                        if _rank_key(self.current)<_rank_key(self.best_ind):
                            self.best_order,self.best_ind=self.current_order,self.current
                            self.stagnant=0
                    # In wall-clock mode, translate H/10 to the observed proposal rate.
                    projected=(self.steps-recent_restart)/max(progress,.01)
                    if self.stagnant>=max(400,projected/10):
                        self.sync_archive(decoder)
                        if self.method=="SA":
                            self.current_order,self.current=self.best_order,self.best_ind
                            self.stagnant=0
                        else:
                            self.restart(decoder,state,progress,until)
                        last_restart=progress
            except DeadlineExceeded:
                interrupted=perf_counter()<until
            if refine_seconds and self.best_order is not None and 'decoder' in locals():
                try:
                    self.refine(decoder,self.best_order,self.best_ind,400,stage.main_end)
                except DeadlineExceeded:
                    pass
            if 'decoder' in locals():
                self.decodes+=decoder.count
            if not main_only:
                stage.polish(lambda plan,result,host,spd,until: improve_air_insertions(
                    plan,result,host,spd,until,keep=self.keep_sorties),self.record.best)
            self.sync_archive()
        if self.record.best:
            self.record.best.plan.method=self.method
            return self.record.best, interrupted
        return self.current or _deadline_stub(_empty_plan(world,self.method),self.method), interrupted
