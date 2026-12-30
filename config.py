"""公交专用道共享实验。通常只改第 1、2 节，保存后在 PyCharm 运行 main.py。"""
import math
from dataclasses import asdict, dataclass
from pathlib import Path


# 1. 运行方式 ──────────────────────────────────────────────────────
RUN_MODE = "simulate"            # simulate 仿真，c_only 仅重跑 C，network 建路网，analyze 分析，check 检查
BATCH_LABEL = "share"            # 新批次名前缀，自动追加时间，无需手动改名
ANALYSIS_BATCH = "cap50_main01"  # analyze 或 c_only 的原始批次文件夹名
RESULTS_DIR = "results"          # 相对于项目目录，也可以填绝对路径
SUMO_HOME = ""                   # 留空自动查找。手动示例 r"D:\Program Files\Eclipse\Sumo"
JOBS = 6                         # 最多同时处理多少份清单。内存紧张时改为 1 或 2
SEEDS = tuple(range(6200, 6205)) # 每个种子都跑 A、B、C。单个种子写 (6200,)
OPEN_REPORT = True               # 完成后在默认浏览器打开本地分析页

# 2. 交通需求、时钟和信号 ───────────────────────────────────────────
SOCIAL_FLOW = 1800               # 社会车总期望到达量，辆/h，两条普通车道合计
CAV_SHARE = 0.50                 # 社会车中 CAV 的概率，0 至 1
BUS_HEADWAY = 80                 # 固定发车间隔，s。80 s 对应 45 班/h
SOCIAL_KMH = 50.0                # 路段与两类社会车最高速度，km/h
BUS_KMH = 40.0                   # 公交期望速度与上限，km/h
WARM_UP = 900                    # 预热，s
OBSERVE = 3600                   # 主统计窗长度，s
POST_DEMAND = 2160               # 主窗后仍按同样需求发车，s
DRAIN = 3600                     # 停发后最长跟踪时间，s。到时仍未完成则明确报错
STOP_AFTER_COHORT = True         # 预热和主窗计划车辆全部驶出 J3 后结束。False 等整份清单排空
CYCLE = 90                       # 周期，s，t=0 从绿灯开始
GREEN = 36                       # 绿灯，s
YELLOW = 3                       # 黄灯，s，红灯为剩余时间
HZ = 5                           # 每秒仿真步数，步长 DT = 1 / HZ
MOVE = 2.4                       # SUMO lanechange.duration，s，实际完成时刻从轨迹识别

# 3. 改进 MOBIL 与公交道管理 ─────────────────────────────────────────
P = 0.30                         # 礼让系数
THETA = 0.10                     # 换道激励门槛，m/s²
B_SAFE = 4.0                     # 目标后车制动阈值，m/s²
FIXED_D = 150.0                  # B 组后方公交净距阈值，m
LAG_MAX = 1.0                    # C 组常规准入及恢复后的基础位置滞后上限，m
DYNAMIC_LAG = True               # 关闭时恢复固定上限，同时停用位置恢复
STOP_RECOVERY = True             # 参考需停车时检查绿灯前恢复，False 回到虚拟公交修正版
RECOVERY_GREEN_STEPS = 1         # 仅恢复补充准入，要求借道车在绿末前至少留几步，0 复现初版
LAG_MARGIN_S = 0.05              # 补充准入从原班次过线预算中预留的预测误差，s
DELAY_MAX = 0.2                  # C 组每班公交相对固定参考的累计过线时间容差，s
RESERVE = 1.0                    # 距参考绿末小于此值时不再给正延误裕度，s
BUFFER = 1.0                     # 主动清空时间余量，s
CANDIDATES = None                # C 组按序详审至首辆通过或队列用尽，每步最多批准 1 辆。填 2 可复现旧上限
TIME_RANKING = False            # 第一阶段按短时净位移排序。True 启用第二阶段的预计过线节时排序
RANK_BUS_WINDOW = True          # 竞争时先审预计不挤占在途公交放行时间的候选，仅排序使用
# 排序用的秒数。来自 1800+45、2550+90 的 A、B 组主窗排队放行中位数。
# 首辆按公交、CAV、HDV。其后各行分别为绿灯内第 2、3、4、5、6 及以后车辆。
# 各列依次为前车→后车 BB、BC、CB、CC、CH、HC、HH。少见的 BB 第 3 辆起合并统计。
RANK_START_S = (1.143, 0.901, 0.961)
RANK_HEADWAYS_S = (
    (5.604, 5.060, 3.957, 3.215, 2.951, 3.563, 3.126),
    (3.552, 3.821, 3.439, 2.362, 2.218, 2.646, 2.260),
    (3.552, 3.338, 3.462, 2.248, 1.964, 2.336, 2.003),
    (3.552, 3.087, 3.575, 2.119, 1.832, 2.166, 1.863),
    (3.552, 2.753, 3.123, 1.972, 1.795, 1.991, 1.845),
)
REVIEW_S = 1.0                   # 规则定期复核间隔，s，状态变化也会触发
THAW_CHECKS = 2                  # 连续多少次定期复核安全后解除冻结
FORECAST_CYCLES = 10             # 异常保护上限。C 组常规审批按受影响公交的最迟过线时刻截止
REFERENCE_AFTER_LINE = 60.0      # 预测中保留前序公交的过线后距离，m，最多到 E2 末端
SIGNAL_LOOKAHEAD = 70.0          # 预测器在绿末检查停车可能性的距离，m

# 4. 路段和车辆。所有三元组按 公交、CAV、HDV 排列 ──────────────────
E0_LENGTH = 900.0                # J0 → J1，允许换道，m
E1_LENGTH = 100.0                # J1 → J2，禁止换道，末端为信号停止线，m
E2_LENGTH = 100.0                # J2 → J3，禁止换道，末端驶离路网，m
W = 3.5                          # 车道宽度，m
LENGTH = (12.0, 5.0, 5.0)       # 车长，m
WIDTH = (2.5, 1.8, 1.8)         # 车宽，m
GAP = 2.5                        # minGap，m
TAU = (1.2, 1.0, 1.3)           # 跟驰时距，s
ACCEL = (1.3, 2.0, 2.0)         # 加速度，m/s²
DECEL = (3.0, 4.0, 4.0)         # 常规减速度，m/s²
EMERGENCY = (7.0, 9.0, 9.0)     # 紧急减速度，m/s²
STOP_OFFSET = 1.0                # 停止线间距，m
HDV_SIGMA = 0.5                  # Krauss 驾驶随机性
HDV_DEV = 0.1                    # HDV 原始速度因子的标准差，之后封顶至 1
HDV_DRAW_BOUNDS = (0.2, 2.0)     # 抽样分布截断区间
LC_KEEP_RIGHT = 0.0
LC_SPEED_GAIN_RIGHT = 1.0
IDM_DELTA = 4.0
ACC_CRUISE = -0.4                # ACC 巡航控制增益
ACC_CLOSING = (0.8, 0.04)        # 以下各对依次为相对速度增益、间距误差增益
ACC_GAP = (0.07, 0.23)
ACC_AVOID = (0.23, 0.8)
ACC_OVERRIDE = 2.0
COLLISION_FACTOR = (0.1, 0.1, 1.0)

# 5. 统计与输出。停车判据也用于仿真中的公交保护 ───────────────────
LOW = 0.1                        # 低于该速度持续 STOP_S 算一次停车，m/s
STOP_S = 1.0
RESTART = 1.0                    # 重新起步阈值，m/s
BLOCK_S = 720                    # 分段统计秒数，最后一段可不足整段
BUS_THRESHOLDS = (1.0, 5.0, 10.0)  # 公交正新增过线延误超限计数，另自动统计超过一步
BOOT_SEED = 8001
BOOT_N = 5000                    # 以整份种子配对重抽的次数
CONFIDENCE = 0.95
FIGURE_DPI = 180
CHECK_FRAMES = True              # 离线逐帧核查并计算公交道占用，关闭可加快重分析
PROGRESS_S = 300                 # 单进程仿真进度输出间隔，s

# 以下为模型接口约定及派生值，日常无需修改。更换跟驰模型需同步改物理预测器。
ROOT = Path(__file__).resolve().parent
VERSION = "1.24.0"
NETWORK_EDGES = ("E0", "E1", "E2")
NETWORK_NODES = ("J0", "J1", "J2", "J3")
TLS_ID = NETWORK_NODES[2]
CUTOFF = E0_LENGTH               # J1 的绝对坐标
LINE = CUTOFF + E1_LENGTH        # J2
EXIT = LINE + E2_LENGTH          # J3
EXIT_METHOD = "arrived_step_end" # TraCI 报告车辆到达的仿真步末
ARRIVAL_EPS = 0.1                # SUMO 1.24.0 POSITION_EPS，m
GROUPS = ("A", "B", "C")
BUS, CAV, HDV = 0, 1, 2
NAMES = ("bus", "cav", "hdv")
CLASSES = ("bus", "custom1", "passenger")
FOLLOW_MODEL = ("IDM", "ACC", "Krauss")
VEHICLE_PROFILE = f"acc-idm-krauss-cap{SOCIAL_KMH:g}-v2"
CAV_LC_MODE = 512
HDV_BOUNDARY_MODE = 512          # 仅当无法在 J1 前完成新的连续换道时临时使用
ACC_GAP_LOW, ACC_GAP_HIGH = 100.0, 120.0
STOP_EPS = 0.001
EPS, POS_EPS = 1e-7, 1e-5


def _need(ok, message):
    if not ok:
        raise ValueError("请检查 config.py 中的 " + message)


def _positive_integers(**values):
    for name, value in values.items():
        _need(type(value) is int and value > 0, name + "，应为正整数")


def _ticks(seconds, name):
    ticks = round(seconds * HZ)
    _need(ticks > 0 and abs(seconds * HZ - ticks) < EPS, name + "，应为仿真步长的正整数倍")
    return ticks


_positive_integers(HZ=HZ, CYCLE=CYCLE, GREEN=GREEN, YELLOW=YELLOW, FORECAST_CYCLES=FORECAST_CYCLES)
_need(1000 % HZ == 0, "HZ，所选步长要能用整数毫秒表示")
_need(GREEN + YELLOW < CYCLE, "GREEN、YELLOW、CYCLE，红灯时长须大于 0")
_need(0 < BUS_KMH <= SOCIAL_KMH, "BUS_KMH 和 SOCIAL_KMH，应满足 0 < 公交速度 ≤ 路段限速")
_need(len(HDV_DRAW_BOUNDS) == 2 and 0 < HDV_DRAW_BOUNDS[0] <= 1 <= HDV_DRAW_BOUNDS[1]
      and HDV_DRAW_BOUNDS[0] < HDV_DRAW_BOUNDS[1], "HDV_DRAW_BOUNDS，应包含 1 且下限大于 0")
for _key in ("LENGTH", "WIDTH", "TAU", "ACCEL", "DECEL", "EMERGENCY", "COLLISION_FACTOR"):
    _v = globals()[_key]
    _need(isinstance(_v, tuple) and len(_v) == 3 and all(x > 0 for x in _v), _key + "，应为三个正数的元组")
_need(W > max(WIDTH), "W 和 WIDTH，车道须宽于最宽车辆")

DT = 1 / HZ
IDM_STEP = DT
REQUEST = DT / 2                 # TraCI 指令有效期短于一步，区别于横向运动时间
PERIOD = CYCLE * HZ
V, BUS_V = SOCIAL_KMH / 3.6, BUS_KMH / 3.6
MAX_SPEED = (BUS_V, V, V)
HDV_FACTOR_BOUNDS = (HDV_DRAW_BOUNDS[0], 1.0)
BUS_X = LENGTH[BUS] + 0.1
MOVE_MAX = math.ceil(max(W, MOVE) * HZ)
BUDGET_N = 1 + MOVE_MAX
ALIGN = max(l * math.log(4 * l / (W - w)) for l, w in zip(LENGTH[1:], WIDTH[1:]))
N = math.ceil(BUDGET_N + max(TAU) * HZ)
H = N * DT
MAX_FORECAST = FORECAST_CYCLES * PERIOD
STOP_TICKS = _ticks(STOP_S, "STOP_S")
REVIEW_TICKS = _ticks(REVIEW_S, "REVIEW_S")
HEADWAY_TICKS = _ticks(BUS_HEADWAY, "BUS_HEADWAY")


@dataclass(frozen=True)
class Window:
    warm: int = WARM_UP
    observe: int = OBSERVE
    drain: int = POST_DEMAND + DRAIN

    @property
    def end(self):
        return self.warm + self.observe

    @property
    def demand_end(self):
        return self.end + POST_DEMAND

    @property
    def limit(self):
        return self.end + self.drain


def settings(window):
    # 仿真记录与本机安装路径、打开浏览器等操作偏好分离。
    local = {"ROOT", "SUMO_HOME", "RESULTS_DIR", "RUN_MODE", "OPEN_REPORT", "BATCH_LABEL",
             "ANALYSIS_BATCH", "SEEDS", "JOBS"}
    data = {k: v for k, v in globals().items() if k.isupper() and k not in local}
    return {"window": asdict(window), "design": data}


def validate():
    _need(RUN_MODE in ("simulate", "c_only", "network", "analyze", "check"), "RUN_MODE")
    _positive_integers(JOBS=JOBS, BLOCK_S=BLOCK_S, BOOT_N=BOOT_N, FIGURE_DPI=FIGURE_DPI)
    _need(0 < CONFIDENCE < 1 and type(BOOT_SEED) is int and BOOT_SEED >= 0, "CONFIDENCE、BOOT_SEED")
    _need(all(math.isfinite(x) and x >= 0 for x in BUS_THRESHOLDS), "BUS_THRESHOLDS")
    _need(all(type(x) is bool for x in (CHECK_FRAMES, OPEN_REPORT)), "CHECK_FRAMES、OPEN_REPORT")
    if RUN_MODE == "analyze":
        return
    _need(type(TIME_RANKING) is bool, "TIME_RANKING 应为 True 或 False")
    _need(type(RANK_BUS_WINDOW) is bool, "RANK_BUS_WINDOW 应为 True 或 False")
    _need(len(RANK_START_S) == 3 and len(RANK_HEADWAYS_S) == 5
          and all(len(row) == 7 for row in RANK_HEADWAYS_S)
          and all(type(v) in (int, float) and math.isfinite(v) and v > 0
                  for row in (RANK_START_S, *RANK_HEADWAYS_S) for v in row),
          "RANK_START_S 和 RANK_HEADWAYS_S 需要 3 个首车时间和 5 行 7 列正数时距")
    _need(type(DYNAMIC_LAG) is bool, "DYNAMIC_LAG 应为 True 或 False")
    _need(type(STOP_RECOVERY) is bool, "STOP_RECOVERY 应为 True 或 False")
    _need(type(RECOVERY_GREEN_STEPS) is int and 0 <= RECOVERY_GREEN_STEPS < GREEN * HZ,
          "RECOVERY_GREEN_STEPS 应为非负整数，且小于一个绿灯的步数")
    _need(type(LAG_MARGIN_S) in (int, float) and math.isfinite(LAG_MARGIN_S) and LAG_MARGIN_S >= 0,
          "LAG_MARGIN_S 应为有限的非负秒数")
    _need(type(STOP_AFTER_COHORT) is bool, "STOP_AFTER_COHORT 应为 True 或 False")
    _positive_integers(OBSERVE=OBSERVE, DRAIN=DRAIN, THAW_CHECKS=THAW_CHECKS, PROGRESS_S=PROGRESS_S)
    if CANDIDATES is not None:
        _positive_integers(CANDIDATES=CANDIDATES)
    _need(all(type(x) is int and x >= 0 for x in (WARM_UP, POST_DEMAND)), "WARM_UP、POST_DEMAND，要用非负整数秒")
    _need(isinstance(SEEDS, (list, tuple, range)) and len(SEEDS) > 0
          and all(type(x) is int and 0 <= x < 2**31 for x in SEEDS)
          and len(SEEDS) == len(set(SEEDS)), "SEEDS，请填不重复的非负整数，例如 (6200,)")
    _need(math.isfinite(SOCIAL_FLOW) and SOCIAL_FLOW > 0, "SOCIAL_FLOW，须大于 0")
    _need(0 <= CAV_SHARE <= 1, "CAV_SHARE，填写 0 至 1 之间的比例")
    _need(len(BATCH_LABEL) <= 72, "BATCH_LABEL，请使用不超过 72 个字符的简短前缀")
    _need(0 <= HDV_SIGMA <= 1 and 0 <= HDV_DEV < math.inf, "HDV_SIGMA、HDV_DEV")
    _need(0 < LOW < RESTART and min(TAU) >= DT, "LOW、RESTART 或 TAU，时距不得短于仿真步长")
    _need(E0_LENGTH > max(LENGTH) + 0.1 and E1_LENGTH > 0 and E2_LENGTH > V * DT + ARRIVAL_EPS,
          "E0_LENGTH、E1_LENGTH、E2_LENGTH，需能在入网和出段之间观测到各断面")
    _need(all(abs(x * 100 - round(x * 100)) < EPS for x in (W, CUTOFF, LINE, EXIT)),
          "路段尺寸，netconvert 使用厘米精度")
    _need(MOVE > DT and int(round(REQUEST * 1000)) >= 1, "MOVE 与 HZ，连续换道需要多个仿真步")
    _ticks(MOVE, "MOVE")
    _need(all(a >= b for a, b in zip(EMERGENCY, DECEL)), "EMERGENCY 须不小于对应的 DECEL")
    _need(all(isinstance(pair, tuple) and len(pair) == 2 for pair in (ACC_GAP, ACC_AVOID, ACC_CLOSING)),
          "ACC_GAP、ACC_AVOID、ACC_CLOSING，须为二元组")
    _need(min(FIXED_D, LAG_MAX, DELAY_MAX, BUFFER, RESERVE, P, THETA, STOP_OFFSET,
              LC_KEEP_RIGHT, LC_SPEED_GAIN_RIGHT, ACC_OVERRIDE, REFERENCE_AFTER_LINE) >= 0, "控制参数不能为负")
    _need(min(B_SAFE, SIGNAL_LOOKAHEAD, GAP, IDM_DELTA) > 0, "安全制动阈值、前视距离、最小间距与 IDM 指数")
    _need(MAX_FORECAST > (LINE - BUS_X) / BUS_V * HZ, "FORECAST_CYCLES，预测长度不足以覆盖公交自由行驶")
