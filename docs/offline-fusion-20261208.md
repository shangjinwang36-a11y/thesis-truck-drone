# 离线融合：耦合脉冲 TD-CPS（2026-12-08）

标签是 `offline-fusion-20261208`。本文离线方法是 **TD-CPS**（分时耦合脉冲搜索）。TD-SynHGS、Fan-Q、Q-original 都是对照，不是本文方法。车速用语用分时车速。

旧的混合遗传微调不再当作本文方法。TD-SynHGS 留在对照臂里，种群仍是 μ=6、λ=8。Fan-Q 仍是文献 Q 学习自适应大邻域的墙钟适配。Q-original 只关闭航次保留，用来把「保留」和「Q 表」分开。

桌面平台期源码不在 git 里。替换它的切分、12 个路网动作、航次保留、联合重建和结构重启都在共用层，对照臂调用同一批函数。`fairness-fixed-20261208` 的成本来自另一台仿真器，只能并排列出。

## 1. 文献机制，以及该放进哪一层

场景仍是锁定的：多客户航次不超过 4 kg、弧上连续放飞、只在本车停靠点回收、不跨车、事件触发班中、规划对实现、IGP/FIFO、每车 2 机、360 分钟。

1. Vidal、Crainic、Gendreau、Prins，*Computers & Operations Research*，DOI `10.1016/j.cor.2012.07.018`。偏置适应度和种群幸存是遗传核，进 **TD-SynHGS 对照**，不进 TD-CPS。教育用的插入、交换进 **共用层**。
2. Prins，*Computers & Operations Research*，2004，*A simple and effective evolutionary algorithm for the vehicle routing problem*。巨路径加 Split 进 **共用层**。TD-CPS 用切分的路网代理费用做门，不把 OX 和种群规模当作自己的核。
3. Sacramento、Pisinger、Røpke，*Transportation Research Part C*，102，2019，289–315，DOI `10.1016/j.trc.2019.02.018`。破坏再修复进 **共用层**。自适应权重属于 ALNS-AW 对照。他们的一车一机、一航次一客户不搬进本文。
4. Fan、Yao、Wang、Bian、Luo，*Systems*，14，1289，2026，DOI `10.3390/systems14101289`。Q 表在 12 个动作上的状态相关选择是 **Fan-Q 的核**。那 12 个动作进 **共用层**。仓库里的 Fan-Q 是这篇方法的墙钟适配（`fan_search.py` 头注第 4.2–4.5 节）。

## 2. 共用层

`td_synhgs/shared_search.py` 与 `td_synhgs/permutation.py` 的 `Decoder`。TD-CPS、TD-SynHGS、Fan-Q、ALNS-AW、SA 默认全开。Q-original 只把 `keep_sorties` 设为假，协议和臂名都写了这一点。

| 机制 | 作用 |
| --- | --- |
| 路网米 | 转弯可行最短路，单位米 |
| 巨路径切分 | 容量可行的连续切分；`split_cost` 只返回代理费用，不仿真 |
| 12 个破坏/修复 | 动作号在 `SHARED_ACTIONS`，各臂同一份 |
| 航次保留与重绑 | 整车未改则整车复制，否则重绑放飞弧 |
| 联合重建 | 抽出客户后按路网米遗憾插入 |
| 结构重启 | 打散约两成客户再做有限次航次强化 |
| 无效仿真短路 | 在 `intensify_sorties` 里跳过几何已经非法的试探，不改 `simulate()` |

## 3. TD-CPS 专属核

代码在 `td_synhgs/coupled_pulse.py`。没有 μ、λ，没有 OX，没有 Q 表。在位方案一份，档案最多四个。

三种脉冲：

1. **空中。** 路线不动，航次强化最多 32 次，不锁航次。
2. **地面。** 轮流调用共用的 12 个动作。切分代理费用高于当前上界 25% 的动作不仿真（12% 的抽查除外）。通过门的动作最多强化 140 次，低于对照解码的 160 次。
3. **耦合。** 同一步里先按路网遗憾抽出约一成客户并保留未改动车辆上的航次，再重做航次。这是地面和空中的内部耦合，不是把遗传教育和 Q 表串起来。

地面脉冲改的是一条工作巨路径，在位方案只在仿真成本下降时更换。工作路径可以走到比当前最优差不超过 12% 的可行解上，用来越过代理费用上的小坎；再差的仿真不改工作路径。空中脉冲和耦合脉冲始终打在当前最优上。地面脉冲一旦改进了在位方案，工作路径被拉回这条新方案，下一拍强制是空中脉冲。记账只在这三种脉冲之间学习，不给 12 个动作打 Q 值。停滞满 48 拍，并且距上次重启至少 40 拍，才做一次不锁航次的结构重启。8% 逃逸和收尾抛光也不锁航次。`keep_sorties` 旗标仍为真，因为耦合脉冲会调用保留。

TD-SynHGS 不读这个记账。Fan-Q 仍用自己的 Q 表，解码强化仍是 160 次。

## 4. 公平声明

- 同一份起点。C101-50 第 60 天重复 0：`780455ca9c46d382cc470ece711a82adc2e05b1f1fb695e461f01e2547860574`。RC101-100 第 61 天重复 0：`35cf040fe1e02b280b480604f1a6d9ee2fac3ba7e57328b9f626960116c7defd`。
- 墙钟与对照相同：50 客户 180 秒再加 180 秒；100 客户 600 秒再加 600 秒。线程库限制为 1。
- 没有把更长墙钟或更大种群只给 TD-CPS。它的档案是 4，小于对照 TD-SynHGS 的 μ=6，也小于 Fan-Q 初始化里的 50。
- 冷复算：清空路网缓存后重新 `simulate`，再对独立账本。

## 5. 成本与速度

正式表在本标签冷复算通过后写入。算例是 C101-50 与 RC101-100，上面两个起点，两档墙钟，四臂：TD-CPS、TD-SynHGS、Fan-Q、Q-original。五起点中位数这一轮不跑。

`best_at` 是找到当前最优的墙钟秒数。`plateau` 仍是万次评价窗口判据。`pulses` 是 TD-CPS 的脉冲数。`steps` 是 Fan-Q / Q-original 的动作步数。

`fairness-fixed-20261208` 长档 TD-SynHGS 是 C101-50 的 255.87 和 RC101-100 的 576.90。那是另一台仿真器上的数。本表若给出差额，只表示并排参考，不是同一引擎上的回归量。

## 6. 现在能不能写「又好又快」

要等第 5 节。可以写的前提是：同一起点、同一墙钟、本引擎冷复算下，TD-CPS 的长档成本低于 TD-SynHGS、Fan-Q 和 Q-original，并且 `best_at` 更早，或同样成本下主评价更少。不能把本表写成低于桌面公平性重跑的 255.87 / 576.90，除非两套仿真被证明是同一个网络。一个起点不能写成五起点中位数。

## 7. 下一步五起点

长档如果已经说明 TD-CPS 相对三条对照的方向，再用同一套共用层和同一套脉冲核，补 C101-50 与 RC101-100 的另外四个起点，报告成本中位数和 `best_at` 中位数。

## 8. 文件

- `td_synhgs/coupled_pulse.py`：TD-CPS。
- `td_synhgs/shared_search.py`、`td_synhgs/permutation.py`：共用层。
- `td_synhgs/road_hgs.py`：对照 TD-SynHGS。
- `td_synhgs/fan_search.py`：对照 Fan-Q / Q-original / ALNS-AW / SA。
- `run_fusion_offline.py`：本标签入口。
- `tests/test_coupled_pulse.py`、`tests/test_shared_fusion.py`。
