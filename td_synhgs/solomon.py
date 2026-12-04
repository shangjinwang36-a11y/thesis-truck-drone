"""读取公开 Solomon C101/R101/RC101，并按确定稿计算 k。

50 客户实例按 Solomon 的构造取 100 客户文件中的前 50 个客户（编号 1..50）。
六组共用同一个 k。k = 40.4 / Q̄_50，Q̄_50 是三组 50 客户原始需求总量的平均值。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from .params import ROOT, Params, load_params

SOLOMON_DIR = ROOT / "data" / "solomon"
GROUPS = ("C101", "R101", "RC101")


@dataclass(frozen=True)
class CustomerRow:
    ident: int
    x: float
    y: float
    demand: int


@dataclass(frozen=True)
class SolomonInstance:
    name: str
    n_customers: int
    depot: CustomerRow
    customers: tuple[CustomerRow, ...]

    @property
    def demand_sum(self) -> int:
        return sum(c.demand for c in self.customers)


def parse_solomon(path: Path, n_customers: int) -> SolomonInstance:
    rows: list[CustomerRow] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        parts = line.split()
        if len(parts) < 7 or not parts[0].lstrip("-").isdigit():
            continue
        rows.append(
            CustomerRow(
                ident=int(parts[0]),
                x=float(parts[1]),
                y=float(parts[2]),
                demand=int(float(parts[3])),
            )
        )
    if not rows or rows[0].ident != 0:
        raise ValueError(f"{path} 不是 Solomon 客户表")
    chosen = [r for r in rows if 1 <= r.ident <= n_customers]
    if len(chosen) != n_customers:
        raise ValueError(f"{path} 中编号 1..{n_customers} 的客户数是 {len(chosen)}")
    stem = path.stem.upper()
    return SolomonInstance(name=f"{stem}-{n_customers}", n_customers=n_customers, depot=rows[0], customers=tuple(chosen))


def load_instance(spec: str, solomon_dir: Path | None = None) -> SolomonInstance:
    """spec 形如 R101-50 或 R101-100。"""
    base, _, n_text = spec.upper().partition("-")
    if base not in GROUPS or n_text not in {"50", "100"}:
        raise ValueError(f"未知实例 {spec}，应为 C101/R101/RC101 的 50 或 100")
    directory = solomon_dir or SOLOMON_DIR
    return parse_solomon(directory / f"{base}.txt", int(n_text))


@dataclass(frozen=True)
class MassScale:
    """k 与六组总质量。"""

    q_bar_50: float
    k: float
    demand_50: dict[str, int]
    demand_100: dict[str, int]
    mass_50_kg: dict[str, float]
    mass_100_kg: dict[str, float]

    @property
    def mean_mass_100_kg(self) -> float:
        return sum(self.mass_100_kg.values()) / len(self.mass_100_kg)


def compute_mass_scale(p: Params | None = None, solomon_dir: Path | None = None) -> MassScale:
    params = p or load_params()
    directory = solomon_dir or SOLOMON_DIR
    demand_50: dict[str, int] = {}
    demand_100: dict[str, int] = {}
    for group in GROUPS:
        full = parse_solomon(directory / f"{group}.txt", 100)
        first50 = [c for c in full.customers if c.ident <= 50]
        demand_100[group] = full.demand_sum
        demand_50[group] = sum(c.demand for c in first50)
    q_bar = sum(demand_50.values()) / 3.0
    k = params.target_mean_mass_50_kg / q_bar
    return MassScale(
        q_bar_50=q_bar,
        k=k,
        demand_50=demand_50,
        demand_100=demand_100,
        mass_50_kg={g: k * q for g, q in demand_50.items()},
        mass_100_kg={g: k * q for g, q in demand_100.items()},
    )


def customer_masses(instance: SolomonInstance, scale: MassScale) -> list[tuple[int, int, float]]:
    """逐单 (客户编号, 原始需求 q, 质量 k*q)。"""
    return [(c.ident, c.demand, scale.k * c.demand) for c in instance.customers]
