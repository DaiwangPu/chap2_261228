# 公交专用车道动态共享 · 独立实验项目

用于硕士论文第二项工作。研究在有下游信号的直行路段，怎样在保护公交的同时允许 CAV 借道，以及这种共享对社会车和公交实际运行产生什么影响。

**在 PyCharm 打开整个项目，编辑 [config.py](config.py)，再运行 [main.py](main.py)。** 默认运行 6200 至 6204 五个随机种子的 A、B、C 三组，共 15 次仿真。首次使用建议先把 `RUN_MODE` 设为 `"check"`，只检查环境。

仓库包含三段路网预览、控制器、仿真和分析程序。仿真结果保存在本地的 `results/`，不随仓库分发。完成仿真后，用浏览器打开 `results/批次名/analysis/index.html` 查看报告和逐车记录。

## 当前路网

**用 NetEdit 直接打开 [A 组全时专用](network/dedicated.net.xml) 或 [B、C 组共享](network/shared.net.xml)。** 两份路网只有公交道准行车型不同。单向三车道，所有连接均为同车道直行，全长 1100 m。

```text
J0 ─────────── E0 · 900 m ─────────── J1 ── E1 · 100 m ── J2 ── E2 · 100 m ── J3
0 m                                  900 m            1000 m             1100 m
入口                                换道区终点        信号停止线           驶出
```

| 路段 | 纵向范围 | 规则 |
|---|---|---|
| E0 | 0 至 900 m | 普通车道 1、2 可双向换道。B、C 中 CAV 可按规则申请进入最右侧 0 号公交道，也可主动并回 |
| E1 | 900 至 1000 m | 全部车辆保持车道。唯一的信号灯设在末端 J2，控制三条直行连接 |
| E2 | 1000 至 1100 m | 禁止换道，车辆沿原车道从 J3 离开，终点后无延伸段 |

B、C 中，已借道的 CAV 可在 J1 前并回，也可留在 0 号道通过 J2 后沿 E2 驶出。J1 前无强制并回要求。两份预览图和仿真批次使用同一个建网函数。调整长度或信号后，用 `RUN_MODE = "network"` 刷新预览。实际仿真会从当次配置生成独立路网，不会直接读取或覆盖以前的仿真记录。

只查看路网结构时，请用 NetEdit 打开上面的 `.net.xml`。用 SUMO-GUI 直接运行归档内的 `case.sumocfg` 可能改写日志和 XML 文件，且不会执行 Python 的借道审批与清空控制。

## 1. 在 PyCharm 里开始

1. 选择 **File → Open**，打开包含本 README、`config.py`、`main.py` 的整个文件夹。项目可以单独搬走，文件夹也可改名。请保留内部相对位置。
2. 在项目设置中选择 Python 解释器。项目使用 Python 3.13.5。在 PyCharm 打开 [requirements.txt](requirements.txt)，按提示安装 NumPy 2.1.3、Numba 0.61.0、pandas 2.2.3 和 Matplotlib 3.10.0。
3. 做仿真时安装 SUMO 1.24.0。程序优先读 `config.py` 的 `SUMO_HOME`，留空就查环境变量、PATH 和常见安装目录。找不到时，可填 `SUMO_HOME = r"D:\Program Files\Eclipse\Sumo"`。该目录下应有 `bin` 和 `tools`。TraCI 与 sumolib 随 SUMO 的 `tools` 加载。
4. 在 `config.py` 选运行方式。初次配置环境时可先设为 `"check"`。右键 `main.py`，选 **Run 'main'**。之后用同一个绿色运行按钮。无需脚本参数、终端命令、手动建网或先打开 SUMO。
5. 准备开始仿真时改回 `RUN_MODE = "simulate"` 再运行。结束后会打印文件路径，并默认打开本地报告。关闭自动打开可设 `OPEN_REPORT = False`。

| `RUN_MODE` | 点击运行的效果 | 写入位置 |
|---|---|---|
| `"network"` | 只用 netconvert 生成路网预览，不创建需求和仿真批次 | `network/dedicated.net.xml`、`network/shared.net.xml` |
| `"simulate"`（默认） | 建网、生成清单、运行三组、审查数据、出表、绘图、分析 | `results/前缀_日期_时间_微秒/` |
| `"c_only"` | 用 `ANALYSIS_BATCH` 指定的完整三组批次复用 A、B，只运行 C，自动生成新三组报告 | 独立新批次，依赖原批次的 A、B 原始数据 |
| `"analyze"` | 读取 `ANALYSIS_BATCH` 指定的完整旧批次，只重新做数据处理和分析，无需 SUMO | `results/批次名/reviews/review_时间戳/` |
| `"check"` | 检查参数、Python 依赖与 SUMO 文件路径。版本和 TraCI 实际读数在正式启动时另行核对 | 不创建批次 |

**注意运行量。** 默认 `SEEDS = tuple(range(6200, 6205))`。全量轨迹会占用较多磁盘空间。想先运行一个种子，可以改为 `SEEDS = (6200,)`，末尾逗号要保留。单种子仍运行 A、B、C 三组，报告只提供点估计。

## 2. 我想改哪个参数

以下片段对应当前正式实验的默认设置。在 [config.py](config.py) 里修改原有行，然后保存，避免在文件末尾重复赋值。并行运行期间请保持配置和模型文件不变。

```python
RUN_MODE = "simulate"
BATCH_LABEL = "share"
SEEDS = tuple(range(6200, 6205))
JOBS = 6
SOCIAL_FLOW = 1800
CAV_SHARE = 0.50
BUS_HEADWAY = 80
SOCIAL_KMH = 50.0
BUS_KMH = 40.0
E0_LENGTH = 900.0
E1_LENGTH = 100.0
E2_LENGTH = 100.0
WARM_UP = 900
OBSERVE = 3600
POST_DEMAND = 2160
DRAIN = 3600
STOP_AFTER_COHORT = True
```

| 想改变的内容 | 字段及单位 | 提醒 |
|---|---|---|
| 社会车流量与 CAV 渗透率 | `SOCIAL_FLOW` 辆/h，`CAV_SHARE` 在 0 至 1 之间 | 两条普通车道合计，指数到达间隔。实际计划数随种子波动 |
| 公交频率 | `BUS_HEADWAY` 秒 | 班次率为 3600 除以间隔。80 s 对应 45 班/h |
| 结束条件 | `STOP_AFTER_COHORT` | 默认 `True` 跟踪预热和主窗内的计划车辆到 J3。设为 `False` 可恢复整份清单全部出段再结束的方式 |
| 重复数与运行速度 | `SEEDS`、`JOBS` | 一个进程处理一份种子的三组。内存紧张可降到 1 或 2 个进程 |
| 限速及异质性 | `SOCIAL_KMH`、`BUS_KMH`、`HDV_SIGMA`、`HDV_DEV` | 两类社会车都受硬上限约束。HDV 速度因子按车抽一次，超过 1 的部分封顶，三组复用 |
| 信号与路段 | `CYCLE`、`GREEN`、`YELLOW` 秒，`E0_LENGTH`、`E1_LENGTH`、`E2_LENGTH` 米 | 信号默认 90 / 36 / 3 s，红灯 51 s。`CUTOFF`、`LINE`、`EXIT` 为三段长度累加得到的 J1、J2、J3 坐标 |
| 步长与连续换道 | `HZ` 步/秒，`MOVE` 秒 | 默认步长 0.2 s，SUMO 连续换道参数 2.4 s。低速时实际横移耗时可能不同，按轨迹确认 |
| 改进 MOBIL | `P`、`THETA`、`B_SAFE` | 礼让系数、激励门槛、目标后车制动阈值。观察窗 `N`、`H` 自动推导 |
| B 组 | `FIXED_D` 米 | 默认 150 m，用后方公交车头到 CAV 车尾的净距离 |
| C 组公交保护 | `LAG_MAX` 米，`DELAY_MAX`、`RESERVE`、`BUFFER` 秒 | 分别管理预测轨迹滞后、允许过线延误、放行时间裕度和清空余量 |
| C 组位置约束 | `DYNAMIC_LAG`、`LAG_MARGIN_S` | 默认启用动态上限，补充准入预留 0.05 秒。设 `DYNAMIC_LAG = False` 可使用固定 `LAG_MAX` |
| C 组放行与复核 | `CANDIDATES`、`REVIEW_S`、`THAW_CHECKS` | 默认 `None` 不设详审数量上限，正整数可指定上限。后两项分别为复核间隔和解除冻结所需的安全复核次数 |
| 预测长度 | `FORECAST_CYCLES` | 默认最多 10 个信号周期。需求上调后检查 `cutoff_total` 和公交检查是否完整 |
| 分析与输出 | `BLOCK_S`、`BUS_THRESHOLDS`、`BOOT_N`、`BOOT_SEED`、`CONFIDENCE`、`FIGURE_DPI`、`CHECK_FRAMES` | 只重做分析时可以调整。关闭逐帧核对会跳过公交道占用和部分轨迹核验 |

### 复现 2550 辆社会车/h、90 班公交/h 的高需求场景

仓库默认设置为社会车 1800 辆/h、公交 45 班/h。复现高需求场景时，在 [config.py](config.py) 中将下列四个参数改为对应值，保留其余默认设置，运行 [main.py](main.py)。

```python
SOCIAL_FLOW = 2550
BUS_HEADWAY = 40
POST_DEMAND = 4500
DRAIN = 10800
```

每个种子（6200 至 6204）运行 A、B、C 三组。CAV 比例为 50%，公交每 40 秒发一班。C 组不限制每步详审数量，每步最多批准 1 辆。预热 900 秒，主统计窗为 [900, 4500) 秒。发车计划排到 9000 秒前，仿真上限为 19800 秒。默认在所有计划时刻早于 4500 秒的车辆驶出 J3 后结束。若需观察背景车全部驶出，另设 `STOP_AFTER_COHORT = False`。

### 1900+72 的动态位置约束实验

在 PyCharm 修改 `config.py` 后运行 `main.py`。已有 1900+72 的完整三组原始批次时，可指定其目录名。

```python
RUN_MODE = "c_only"
ANALYSIS_BATCH = "原始三组批次的目录名"
SOCIAL_FLOW = 1900
BUS_HEADWAY = 50
SEEDS = tuple(range(6200, 6205))
DYNAMIC_LAG = True
LAG_MARGIN_S = 0.05
```

`c_only` 对照原始批次的种子、时钟和 SUMO 版本，设计参数只允许上述两项动态位置设置有差异。仿真前核对每个种子的清单、路径文件、两个路网及 C 组 SUMO 配置。新批次只运行 C，A、B 由原始批次读取，旧 C 仍留在原目录。请保留两份批次的目录名与相对路径。控制程序另有调整时，请确认 A、B 的控制和物理模型仍然一致。

没有旧批次时，先设 `RUN_MODE = "simulate"` 运行三组。需要比较固定与动态位置限制时，首次先设 `DYNAMIC_LAG = False`，之后再按上例指向首次输出的批次。原项目默认需求仍为 1800+45。

### 重新分析已有批次

要重新分析本地已有批次，先确认 `results/批次名/raw/` 中的原始数据完整。然后按下方示例修改 `config.py`，将 `ANALYSIS_BATCH` 替换为本机实际的批次文件夹名称。运行后会生成新的分析目录，原始数据和原报告都保留。

```python
RUN_MODE = "analyze"
ANALYSIS_BATCH = "你的批次文件夹名"
CHECK_FRAMES = True
```

重分析会从批次的 `raw/design.json` 读取流量、种子、步长、限速、路段和统计时钟。若要改变交通需求、控制规则、预热或统计窗，请用 `simulate` 生成新批次。

- 三段路网必须保留 `frames.bin.gz`。即使 `CHECK_FRAMES = False`，仍会读取起步、J1 和 J2 附近的轨迹，以便分段及校核断面时间。此时跳过完整的逐帧核查和公交道占用统计。
- 如果所选批次是单独重跑 C 的归档（`stage = C_only`），程序会按 `reference` 在同一 `results/` 目录下找到 A、B 原批次。两批须保留各自的原始文件、完成标记与原引用名称。程序核对设计、源码指纹、同种子发车清单、路网和配置，仅读取新 C。各组来源可查 `audit.csv`。

## 3. 三组怎样运行

每个种子只生成一份计划清单。三组共享车辆 ID、发车时刻、车辆种类、初始车道、速度因子和信号方案。控制器只使用当前可观测状态与预测，正式评价使用实际轨迹。

| 组别 | 公交道使用规则 |
|---|---|
| A 全时专用 | 公交车道只允许公交。两条普通车道的 CAV 仍由相同的改进 MOBIL 产生换道意愿 |
| B 固定距离 | CAV 有借道意愿且安全时，后方最近公交净距大于 `FIXED_D` 才可申请通过。达到或小于阈值则请求安全清空 |
| C 动态共享 | 按短时位移增益排序，对受影响的公交逐班核查保持、试放和慢响应预测。风险出现时冻结相关准入，有安全且有效的并回机会时清空 |

- 公交、CAV、HDV 分别采用 IDM、ACC、Krauss。HDV 只在普通车道由 SUMO 自主换道。CAV 和 HDV 的 `lcKeepRight = 0`、`lcSpeedGainRight = 1`。
- CAV 使用 TraCI 换道模式 512。Python 先计算换道意愿，再做安全校核和借道审批。改进 MOBIL 在连续横移期间比较本车、新旧后车的预测位移变化。原始 MOBIL 分数作为诊断记录保留。
- 每步都计算原有三个得分和方向选择。需要延长安全预测时，同一时步内有目标后车的候选共用一份保持原状的长轨迹。每个换道方案仍单独预测。普通车道上改进得分 `JL ≤ 0` 的方向不会被自主选中，在不记录明细的时步可省去这段延长预测。主窗每秒的诊断采样和公交道上可能触发清空的车辆保留完整检查，跳过的方向不能被当作已通过安全检查。
- CAV 自愿从公交道并回时只检查安全、边界和同一时刻的冲突。清空指令未完成，车辆继续行驶并在后续状态下重新判断。按发令和按实际完成分开计数。
- J1 是连续换道的完成边界。E0 内没有额外的固定禁换道区。CAV 在预测中检查剩余距离、横移和车身摆正。HDV 由 SUMO 自主选择换道，仿真接口仅在按当时速度、速度上限与车身余量无法保证在 J1 前完成新动作时，临时限制新发起的动作。减速后空间重新足够就恢复原模式，不指定 HDV 的目标车道。E1、E2 通过车道权限禁止左右换道。每步仍检查越界横移。
- 固定三车道结构、跟驰模型种类、接口常量及自动推导量在配置下半部列出。若以后更换跟驰模型或车道数，还需要同步调整建网、预测和 TraCI 核验逻辑。

### C 组的准入和清空

1. 仅审核改进 MOBIL 已产生的借道意愿。先过滤安全检查失败、间隙冲突或无法在 J1 前完成的候选。用本车和新旧社会后车的短时净位移增益排序，每轮定期复核给等待复查最久的申请一次优先机会。默认 `CANDIDATES = None`，按顺序逐辆详审，直至首辆通过或本步候选用尽。每步最多批准 1 辆借入，下一步用更新后的交通状态重新判断。改回 `2` 可复现每步最多详审两辆的旧规则。
2. 每班公交入网时冻结只含公交的参考轨迹。若候选后方暂无公交，按已观测到的首班时刻与固定班距预测下一班，提前核查安全插入和过线影响。首班出现前、应到未到时暂停新准入。控制器不读未来清单或 A 组结果。若以后改为随机班距，要同步替换该时钟。
3. 保持现状与试放都只在换道阶段保留多车道耦合，随后仅推演公交道到受保护班次的截止时刻。试放要通过常规和慢响应两种预测。每班预测过线预算上限为 `DELAY_MAX = 0.2` 秒，参考绿末前 `RESERVE = 1.0` 秒内不再给正延误。已产生的预测延误占用同一预算。还要检查插入、停车、位置滞后、信号和间隙。门槛用于预测，实际影响由配对数据检验。
4. 设公交参考过线时刻为 R，参考绿灯结束时刻为 G。每班可用延误为 δ = min(DELAY_MAX, max(0, G − R − RESERVE))。在固定参考轨迹起点至 R + δ 的首个覆盖步取最低速度 v，单位 m/s。若该班不停车且信号预测确定，动态上限为 max(LAG_MAX, v × max(0, δ − LAG_MARGIN_S)) 米。停车班次、参考不完整或信号不确定时保留固定门槛，信号、插入、停车及安全检查仍独立生效。
5. 两种预测都不超过常规门槛的班次沿用 R + δ 的过线截止时刻。只要其中一次需要额外位置余量，该班两次预测均须在 R + δ − LAG_MARGIN_S 之前或当时过线，且本次借道的社会车净位移收益须为正。不同申请共享该班最初的参考轨迹，重新审批不会重置预算。0.05 秒用于过线时刻插值判断，仿真步长仍是 0.2 秒。
6. 每步观察实车状态，定期或遇到公交道占用、信号变化时复核。发现风险即冻结相关准入。若安全并回能解除风险且不损害其他原本安全的班次，再下达清空指令。申请时不预支未来清空成功的收益。并回失败继续行驶，过 J1 后不再发起换道。

## 4. 怎么看结果和原始数据

每个新仿真批次都在自己的目录中。建议先看 `analysis/index.html`，再查 `runs.csv` 和逐车数据。文件名中的 `s6203` 是种子目录名。

```text
项目目录/
├── config.py                 参数和派生量
├── main.py                   唯一运行入口
├── requirements.txt          Python 依赖
├── README.md                 操作说明，随源码一并归档
├── network/                  当前三段路网的 NetEdit 预览文件
├── sharing/                  需求、SUMO、改进 MOBIL、动态共享和记录
├── analysis/                 读取、核查、指标、统计、图件和离线页面
└── results/
    └── 批次名/
        ├── raw/
        │   ├── design.json、source.zip、progress.jsonl、complete.json
        │   └── s6203/
        │       ├── manifest.csv、flow.rou.xml、dedicated/、shared/
        │       └── A/、B/、C/
        ├── analysis/          该批次首次分析
        └── reviews/           如有，历次离线重分析
```

**查一辆车。** 打开该批次的 `analysis/index.html`，选择种子并输入车辆编号。也可以在 `raw/s种子/` 下并排打开 A、B、C 三组的 `trips.csv`，搜索同一个车辆编号，比较实际入网、过线和出段时刻。

| 文件 | 含义 |
|---|---|
| `raw/design.json`、`raw/config.py`、`raw/source.zip` | 实际设置、运行时配置副本和源码快照 |
| `raw/s种子/manifest.csv` | 三组共用的计划清单，含预热和统计后发车 |
| `raw/s种子/组别/trips.csv` | 保留整份清单。未入网的背景车没有实际入网时刻，在途背景车没有出段时刻。主窗逐车统计读取 `analysis/vehicles.csv.gz` |
| `actions.csv`、`requests.csv.gz`、`clearance.csv.gz` | 实际指令、借道审批、清空复核。时间列 `tick` 与 `t_c` 等除以 `HZ` 得到秒 |
| `C/admissions.csv` | 每个获批申请按受影响公交逐行记录正常与慢响应的预测过线、位置滞后、停车及阈值。虚拟班次由 `entry_tick` 标识。按申请号统计，避免重复计数 |
| `C/actions.csv` 中的 `supplemented` | 1 表示至少一班公交在正常或慢响应预测中用了动态位置余量。借道原因仍为 `regular`。确认数量另查 `status` |
| `bus.csv.gz`、`traffic.csv.gz`、`frames.bin.gz` | 公交逐步轨迹、主窗排队记录和全量压缩轨迹。最后一个用 `sharing.archive.read_frames` 分块读 |
| `times_s.npy`、`analysis/audit.csv` | 前者为单次运行的三列逐步耗时，单位秒，依次为整步、改进 MOBIL、动作选择。后者记录各次总耗时及主窗分项统计，旧批次只有总耗时 |
| `run.json`、`runtime.json`、`sumo.log`、`issues.csv` | 运行状态、实际读取的车型和仿真设置、原始警告、异常 |
| `analysis/index.html`、`analysis/报告.md`、`analysis/figures/` | 可离线浏览的查询页、中文分析和插图。新报告导出 PNG 和 PDF |
| `analysis/runs.csv`、`summary.csv`、`comparisons.csv` | 逐种子逐组指标、组均值与区间、配对差与有效清单数 |
| `segments.csv` | 每种子和等权汇总的耗时、延误、自由流、相对 A 的净差与增长率。可按 `type`、`section`、`group` 筛选 |
| `bus_distribution.csv`、`bus_bins.csv` | 主窗公交到 J2 及各段的正新增延误分位数、区间频数、超限班次和延误秒数占比 |
| `vehicles.csv.gz`、`buses.csv`、`bus_thresholds.csv`、`people.csv` | 主窗逐车行程、同班公交、延误超限分布、社会车逐车节时 |
| `cycles.csv`、`blocks.csv`、`audit.csv`、`warnings.csv` | 按实际信号周期与分段的统计、逐次核验和原始警告 |
| `lag_audit.csv` | 动态 C 组按主窗计划班次列出参考最低速度、门槛、实际超出距离和超出截止时刻的秒数。位置偏差相对在线固定参考，`added_s` 相对 A 组同班实际过线。参考数据未覆盖截止时刻时，无法核验的距离留空 |
| `audit.csv` 中的 `extra_issued`、`extra_confirmed`、`extra_min_margin_s` | 主窗按发令时刻统计补充借道发令数、确认数和所有相关班次两种响应中最小预测余量 |

普通 CSV 可以直接用 Excel 打开。压缩 CSV 可以解压，也可用 pandas 的 `read_csv` 直接读取。不要直接运行 `case.sumocfg` 来复现受控仿真，审批、清空和状态跟踪由 Python 执行。

## 5. 统计口径和结论边界

- 默认仿真时钟从 0 开始，前 900 s 预热，主窗为 **[900, 4500) s**。结束条件按计划发车时刻判断，包含预热期车辆和主窗结束时仍在入口排队的车辆。即使路上暂时没有车，也须等到主窗结束且全部目标车实际驶出 J3。计划时刻恰好为 4500 s 的车属于窗后背景车。
- 主窗之后按同一发车方式和控制规则继续运行。默认计划排到 6660 s 前，随后最多排空 3600 s。任一必需车辆未在上限前完成都会报错。旧批次缺少 `STOP_AFTER_COHORT` 时仍按全清单校验。
- `analysis/audit.csv` 中 `plans` 是完整计划数，`required` 是按结束条件必须驶出的车辆数，`entered` 和 `exited` 分别是实际入网数与驶出数。核对 `main_plans = main_exited`。允许未完成的 `unfinished_background` 只含窗后计划。`skipped_long_checks` 是省去的延长检查次数，同一辆车可在多个时步出现。
- 结束时在途的背景车在 `tripinfo.xml` 中可能有 `arrival="-1.00"`，尚未完成的背景车换道在 `actions.csv` 中记作 `truncated`。分析会逐车核对到达及在途记录。全程轨迹行数、审核次数和日志数量随结束时刻变化，比较共享效果时使用相同主窗和配对清单。
- `flow_social` 统计主窗内实际越过停止线的社会车，按窗口时长折算为辆/h。它包含预热时段计划、主窗才过线的车。车辆守恒关系为主窗过线数等于计划数加窗初未过线存量减窗末未过线存量。
- **两类车辆均以 E0＋E1 为主。** 逐车表按计划发车时刻 `planned` 入窗，过线晚于窗末也保留。J1 和 J2 分别按车头首次经过 900、1000 m 的相邻两帧线性插值。J1 时刻记为 `j1_s`，J2 时刻记为 `cross`。速度、步长和长度均取自原批次。
- **分开看路内与入口。** `entry` 为实际入网时刻 `depart` 减 `planned`，`e0` 为 `j1_s − depart`，`e1` 为 `cross − j1_s`，含信号等待。`j2_road` 为 E0＋E1 纯路内时间，`j2` 为计划发车至 J2 的总时间，等于入口等待加路内时间。`e0_with_wait` 为计划发车至 J1。汇总示例为 `social_j2_road_time_s`、`social_j2_time_s`、`bus_j2_delay_s`。
- **行程延误**等于实际耗时减逐车自由流时间。按首帧车头位置和仿真时钟，E0 基准为 `DT + (CUTOFF − 车长 − 0.1) / desired_speed`，E1 基准为 `(LINE − CUTOFF) / desired_speed`。入口等待全部计入含等待的延误。计算 J1 和 J2 时不使用终点的整步取整。
- **增长率和延误分布。** 在 `segments.csv` 选 `seed=mean` 查看种子等权均值。时间与延误增长率分别为本组均值相对 A 对应均值的变化百分比，分母为零时留空。各段净差保留正负号，`signed_share_of_change_pct` 为分段净差占到 J2 总净差的比例。各段方向相反时会有负值或超过 100%，宜直接报告秒数。`delay_share_pct` 则是该段延误占本组总延误的比例。
- `bus_added_s` 为每班 `max(实际过线时刻 − 同种子同班 A 过线时刻, 0)` 的均值，零值也保留。分段正新增量不能直接相加。`bus_distribution.csv` 和 `bus_bins.csv` 选 `seed=pooled`、`section=j2` 查看合并班次分布。区间左开右闭，零值单列。`above_upper_pct` 为超过区间上界的班次占比，`above_delay_share_pct` 为这些班次贡献的全部正新增秒数占比。分布按班次合并，报告的组均值按种子等权。
- E2 仅用于出段核对与历史对照。兼容字段 `all_time_s`、`social_time_s`、`bus_time_s` 和逐车表 `elapsed`、`delay` 仍截止于 J3。新评价请使用含 `j2` 的字段。J3 是路网终点，车辆到达后由 SUMO 移除。新批次的 `exit` 取 [TraCI 到达事件](https://github.com/eclipse-sumo/sumo/blob/v1_24_0/docs/web/docs/TraCI/Simulation_Value_Retrieval.md)所在仿真步的步末时刻，即 `exit_tick / HZ`，默认分辨率 0.2 s。`last_x` 是末次可见位置。程序用 [TripInfo](https://github.com/eclipse-sumo/sumo/blob/v1_24_0/docs/web/docs/Simulation/Output/TripInfo.md) 的到达车道、位置和时间校核，其中 `arrival` 标记该步起点。J3 的自由流时间下界按整步和终点容差计算。
- 配对差以整份清单为单位。默认按相同种子配对重抽 5000 次，报告 95% 区间。基准值为零或重抽分母不稳定时相对变化留空。仅有 5 个种子时区间用于展示种子间波动，请同时查看各个种子的结果。观察到的流率不能直接当作道路饱和通行能力。
- `runtime_s` 是单次实际占用时间，含启动、预热、主窗、后续发车、排空和运行期日志。不同进程时间会重叠。`full_step_ms` 用整次耗时除以总步数。`step_mean_ms`、`mobil_mean_ms` 和 `manager_mean_ms` 只在主窗统计。首次编译、机器负载、交通拥堵和并行数都会影响实际速度。
- 比较三组的社会车 J2 过线率、路内耗时、含等待总耗时、公交行程延误与正新增过线延误，结合 E0、E1 分段和逐班分布解释差异。三组共同采用改进 MOBIL，无法借三组结果单独估计它相对经典 MOBIL 的独立增益。

## 6. 后续在新项目里继续

| 要改的部分 | 从哪里读代码 |
|---|---|
| 需求、信号与路网 | [sharing/scene.py](sharing/scene.py)、[sharing/batch.py](sharing/batch.py) |
| 车辆物理预测和改进 MOBIL | [sharing/physics.py](sharing/physics.py)、[sharing/mobil.py](sharing/mobil.py) |
| 公交保护和准入清空 | [sharing/controller.py](sharing/controller.py)、[sharing/policy.py](sharing/policy.py)、[sharing/local.py](sharing/local.py)、[sharing/priority.py](sharing/priority.py) |
| 逐步仿真及实际执行 | [sharing/simulation.py](sharing/simulation.py)、[sharing/completion.py](sharing/completion.py)、[sharing/sumo_io.py](sharing/sumo_io.py)、[sharing/monitor.py](sharing/monitor.py) |
| 结果统计和展示 | [analysis/data.py](analysis/data.py)、[analysis/corridor.py](analysis/corridor.py)、[analysis/metrics.py](analysis/metrics.py)、[analysis/study.py](analysis/study.py)、[analysis/report.py](analysis/report.py)、[analysis/figures.py](analysis/figures.py) |

- 新批次自动保存配置副本和源代码。要追溯某一次运行，优先读当批 `raw/design.json` 和 `raw/config.py`，不要用后来已修改的配置解释旧数据。
- 若某次中断，先看批次根目录的 `error.txt`，再按种子查 `raw/failed_seed.json`、组目录的 `failure.json`、`issues.csv` 和 `sumo.log`。原始数据已经齐全且有 `complete.json` 时，可单独用 `analyze` 重新处理。
- Numba 首次编译需要时间。配置或模型改变后缓存会按源码指纹分开。搬迁时可以忽略 `.jit`、`__pycache__` 和 `.idea`。图表缺少中文字体时会采用英文轴标签。
- Git 默认忽略 `results/`。迁移项目时，如需保留原始数据或重做分析，请单独复制所需的完整批次目录。
- 后续研究仍以道路共享效益和公交优先为主。除非明确提出运行要求，开发和检查时优先读取已有数据。
