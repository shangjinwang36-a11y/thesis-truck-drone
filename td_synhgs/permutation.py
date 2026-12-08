"""Permutation neighborhoods for the pre-shift Fan adaptation and SA comparator."""
from math import atan2, dist, inf
from random import Random
from zlib import crc32

from .construct import intensify_sorties
from .deadline import check_deadline
from .hgs import _evaluate, _from_sequences, _sequences
from .shared_search import flight_keys as _flight_keys
from .shared_search import retain_sorties, road_meters as _road_meters


# 解码器的 12 个破坏/修复动作号。各臂都可以用；谁来选、什么时候选，是各臂自己的核。
SHARED_ACTIONS = (4, 1, 7, 10, 5, 2, 8, 11)


def mutate(order, rng, kind=None):
    p=list(order)
    if len(p)<2:
        return tuple(p)
    a,b=sorted(rng.sample(range(len(p)),2))
    op=rng.randrange(3) if kind is None else kind
    if op==0:
        p[a],p[b]=p[b],p[a]
    elif op==1:
        p.insert(b,p.pop(a))
    elif op==2:
        p[a:b+1]=reversed(p[a:b+1])
    elif op==3:
        p=p[b:]+p[:a]+p[a:b]
    else:
        block=p[a:b+1]
        rng.shuffle(block)
        p[a:b+1]=block
    return tuple(p)


def ox(first,second,rng):
    if len(first)<2:
        return first
    a,b=sorted(rng.sample(range(len(first)),2))
    block=first[a:b+1]
    owned=set(block)
    other=[c for c in second if c not in owned]
    return tuple(other[:a])+block+tuple(other[a:])


def pressure(ind,world):
    """Hard recovery-window pressure replaces Fan's unavailable soft lateness penalty."""
    windows=[w for t in ind.result.traces for w in t.window]
    if not windows:
        return 0.
    warning=world.params.slack_trigger_s
    return sum(max(0.,min(1.,1-(w['U']-w['r'])/warning)) for w in windows)/len(windows)


class Decoder:
    all_fleet_sizes = True
    def __init__(self,world,start,speed,keep_sorties=False,distance="euclidean"):
        if distance not in ("euclidean","road"):
            raise ValueError(distance)
        self.world,self.template,self.speed=world,start.plan,speed
        self.keep_sorties=bool(keep_sorties)
        self.distance=distance
        self._road_ready=False
        xy={c:(v.x,v.y) for c,v in world.customers.items()}
        xy[0]=world.depot_xy
        self.d={a:{b:dist(x,y) for b,y in xy.items()} for a,x in xy.items()}
        self.initial=tuple(c for route in _sequences(start.plan) for c in route)
        self.counts=[len(t.assigned_customers()) for t in start.plan.trucks]
        self.mass={c:v.mass_kg for c,v in world.customers.items()}
        self.scored_individual=None
        self.refresh_urgency(start)
        angle=lambda c:atan2(xy[c][1]-xy[0][1],xy[c][0]-xy[0][0])
        sweep=sorted(world.customers,key=angle)
        orders=[self.initial,sorted(world.customers), sorted(world.customers,key=self.due.get),
                sorted(world.customers,key=self.margin.get),sorted(world.customers,key=lambda c:-self.d[0][c]),
                sweep,sorted(world.customers,key=lambda c:(round(angle(c),1),self.due[c]))]
        for blocks in (4,6,10):
            n=len(sweep)
            orders.append([c for i in range(blocks) for c in sorted(sweep[i*n//blocks:(i+1)*n//blocks],
                                                                     key=self.due.get)])
        self.seeds=list(dict.fromkeys(map(tuple,orders)))
        self.cache={}
        self.count=0
        self._last_proxy=inf

    def cache_key(self,order,max_evals=160):
        if not self.keep_sorties:
            key = order
        else:
            key = (order, self.template.signature())
        if max_evals != 160:
            return (key, int(max_evals))
        return key

    def use_flights(self,plan):
        """Retain flights from the incumbent being edited, not only the original start."""
        if not self.keep_sorties or plan is None:
            return
        self.template = plan
        self.counts = [len(truck.assigned_customers()) for truck in plan.trucks]

    def _ensure_distance(self,deadline):
        if self.distance != "road" or self._road_ready:
            return
        self.d = _road_meters(self.world, deadline)
        self._road_ready = True

    def refresh_urgency(self,individual):
        """Rank customers against the recovery and departure margins of the current schedule."""
        if self.scored_individual is individual:
            return
        self.scored_individual=individual
        self.due=dict.fromkeys(self.world.customers,self.world.params.horizon_s)
        self.margin=dict(self.due)
        flights={(r.truck_id,f.recovery_index,f.drone_slot):f.customers
                 for r in individual.plan.trucks for f in r.sorties}
        for stop in individual.result.traces:
            if stop.kind!="customer":
                continue
            c=stop.customer_id
            self.due[c]=min(self.due[c],stop.latest_departure_s)
            departure_slack=stop.latest_departure_s-stop.departure_s
            self.margin[c]=min(self.margin[c],departure_slack)
            for window in stop.window:
                slack=min(departure_slack,window["U"]-window["r"])
                for c in flights.get((stop.truck_id,stop.stop_index,window["drone_slot"]),()):
                    self.due[c]=min(self.due[c],stop.latest_departure_s)
                    self.margin[c]=min(self.margin[c],slack)

    def split(self,p,deadline):
        """Compare capacity-feasible contiguous splits and the common start's allocation."""
        n=len(p)
        params=self.world.params
        previous=[inf]*(n+1)
        previous[0]=0.
        parents=[]
        options=[]
        for k in range(1,len(self.counts)+1):
            check_deadline(deadline)
            scores=[inf]*(n+1)
            back=[-1]*(n+1)
            for j in range(k,n+1):
                load=chain=0.
                end=p[j-1]
                for i in range(j-1,k-2,-1):
                    c=p[i]
                    load+=self.mass[c]
                    if load>params.truck_kg:
                        break
                    if i+1<j:
                        chain+=self.d[c][p[i+1]]
                    length=self.d[0][c]+chain+self.d[end][0]
                    duty=length/params.branch_mps+(j-i)*params.ground_s
                    proxy=length+max(0.,duty-params.horizon_s)*params.branch_mps
                    val=previous[i]+proxy
                    if val<scores[j]:
                        scores[j],back[j]=val,i
            parents.append(back)
            if scores[n]<inf:
                options.append((scores[n],k))
            previous=scores
        splits=[]
        if options:
            layers = [min(options), options[-1]]
            if self.all_fleet_sizes:
                layers.extend(v for v in options if v not in layers)
            for _,k in layers:
                parts=[]; j=n
                for layer in range(k-1,-1,-1):
                    i=parents[layer][j]
                    parts.append(p[i:j]); j=i
                parts=tuple(reversed(parts))+((),)*(len(self.counts)-k)
                if parts not in splits:
                    splits.append(parts)
        pos=0; reference=[]
        for size in self.counts:
            reference.append(p[pos:pos+size]); pos+=size
        if not splits or all(sum(self.mass[c] for c in route)<=params.truck_kg for route in reference):
            if tuple(reference) not in splits:
                splits.append(tuple(reference))
        self._last_proxy = min(options)[0] if options else inf
        return splits

    def split_cost(self, p, deadline):
        """巨路径切分的路网代理费用。不仿真。脉冲核用它挡掉明显更差的地面动作。"""
        self._ensure_distance(deadline)
        self.split(p, deadline)
        return self._last_proxy

    def decode(self,p,deadline,max_evals=160):
        check_deadline(deadline)
        self._ensure_distance(deadline)
        key=self.cache_key(p, max_evals)
        if key in self.cache:
            return self.cache[key]
        from .hgs import _rank_key
        best=None
        for parts in self.split(p,deadline):
            plan=_from_sequences(self.template,parts)
            if self.keep_sorties:
                plan=retain_sorties(self.template,parts,self.world,self.speed,deadline)
            ind=_evaluate(plan,self.world,self.speed,"permutation",deadline)
            if best is None or _rank_key(ind)<_rank_key(best):
                best=ind
        if best is None:
            raise ValueError("Current dataset must admit a capacity-feasible split")
        rng=Random(crc32(bytes(p)))
        kept=_flight_keys(best.plan) if self.keep_sorties else ()
        plan=intensify_sorties(best.plan,self.world,rng,deadline=deadline,max_evals=max_evals,keep_flights=kept)
        result=_evaluate(plan,self.world,self.speed,"permutation",deadline)
        best=min((best,result),key=_rank_key)
        # Bounded storage: re-decoding an evicted chromosome produces the same plan.
        if len(self.cache)>=128:
            self.cache.pop(next(iter(self.cache)))
        self.cache[key]=best
        self.count+=1
        return best

    def move(self,p,action,phase,rng,deadline):
        destroy,repair=divmod(action,3)
        n=len(p)
        low,high=((n//8,n//3),(n//12,n//5),(2,n//10))[phase]
        count=rng.randint(max(1,min(n-1,low)),max(1,min(n-1,max(low,high))))
        if destroy==0:
            removed=rng.sample(p,count)
        elif destroy==1:
            seq=(0,)+p+(0,)
            removed=sorted(range(1,n+1),key=lambda i:self.d[seq[i-1]][seq[i]]+
                           self.d[seq[i]][seq[i+1]]-self.d[seq[i-1]][seq[i+1]],reverse=True)[:count]
            removed=[seq[i] for i in removed]
        elif destroy==2:
            removed=sorted(rng.sample(p,n),key=lambda c:(self.margin[c],self.due[c]))[:count]
        else:
            anchor=rng.choice(p)
            removed=sorted(p,key=lambda c:self.d[anchor][c]+abs(self.due[c]-self.due[anchor])*
                           self.world.params.branch_mps+.1*abs(self.mass[c]-self.mass[anchor])*1000)[:count]
        pts=set(removed); seq=[c for c in p if c not in pts]
        while removed:
            check_deadline(deadline)
            chosen=None
            for c in (removed if repair!=2 else [min(removed,key=self.due.get)]):
                insert=[]
                for i,(a,b) in enumerate(zip([0]+seq,seq+[0])):
                    delta=self.d[a][c]+self.d[c][b]-self.d[a][b]
                    if repair==2:
                        # Neighbor due-order inversions approximate projected synchronization delay.
                        delta+=self.world.params.branch_mps*(max(0.,self.due.get(a,0)-self.due[c])+
                                     max(0.,self.due[c]-self.due.get(b,self.world.params.horizon_s)))
                    insert.append((delta,i))
                insert.sort()
                d,i=insert[0]
                rank=(d-insert[min(1,len(insert)-1)][0] if repair==1 else d,d,c,i)
                if chosen is None or rank<chosen:
                    chosen=rank
            _,_,c,i=chosen
            seq.insert(i,c); removed.remove(c)
        return tuple(seq)
