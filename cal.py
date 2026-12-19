import math, re
from pathlib import Path
import numpy as np

# 从 main.c 读取固件配置
MAIN_C = Path(__file__).resolve().parent / "Core/Src/main.c"
src = MAIN_C.read_text(encoding="utf-8")


def match(pattern, name, flags=0):
    m = re.search(pattern, src, flags)
    if not m:
        raise ValueError(f"在 {MAIN_C} 中找不到 {name}")
    return m.group(1)


def cnum(s):
    s = re.sub(r"/\*.*?\*/|//.*", "", s).strip().strip("()").strip()
    return float(re.sub(r"[fFuUlL]+$", "", s))


design = match(r"static\s+const\s+pid_design_t\s+default_pid_design\s*=\s*\{(.*?)\n\};", "default_pid_design", re.S)
define = lambda n: cnum(match(rf"^\s*#define\s+{n}\s+(.+)$", f"#define {n}", re.M))
field = lambda n: match(rf"\.{n}\s*=\s*([^,\n]+)", f".{n}").strip()
TS_MS = define("CTRL_PERIOD_MS")
DX_MIN_CNT = define("MOTOR_DX_MIN_CNT")
U_MAX_DUTY = define("MOTOR_U_MAX_DUTY")
ZETA = cnum(field("zeta"))
DPHI_MAX_DEG = cnum(field("dphi_max_deg"))
DU_ALLOW_DUTY = cnum(field("du_allow_duty"))
ZERO_CANCEL = field("zero_cancel").lower() == "true"

# main.c 中没有对应项的离线计算假设
LAMBDA = 1.5
NS = 10
DPHI_DELAY_MAX_DEG = 20.0
DV_LIN_CNTS = 2000.0

# 粘贴 GDB `p cal.datas` 输出
raw = """
$1 = {{duty = 1, steady_speed = 9000, t50_ms = 50, t632_ms = 70, t90_ms = 160, tau_2pt_ms = 68.3468399, td_ms = 2.62557983}, {duty = 0.200000003, steady_speed = 1800, t50_ms = 70, t632_ms = 95, t90_ms = 200, tau_2pt_ms = 80.7735367, td_ms = 14.0120506}, {duty = 0.800000012, steady_speed = 7710, t50_ms = 50, t632_ms = 75, t90_ms = 180, tau_2pt_ms = 80.7735367, td_ms = -5.98794937}, {duty = 0.5, steady_speed = 4830, t50_ms = 70, t632_ms = 110, t90_ms = 245, tau_2pt_ms = 108.733612, td_ms = -5.36840057}, {duty = 1, steady_speed = 9010, t50_ms = 50, t632_ms = 70, t90_ms = 135, tau_2pt_ms = 52.8134689, td_ms = 13.3924942}}
"""


def F(name):
    return np.array([float(x) for x in re.findall(rf"\b{name}\s*=\s*([-0-9.eE]+)", raw)])


u, v, t50, t632, t90, t2, td = map(F, ("duty", "steady_speed", "t50_ms", "t632_ms", "t90_ms", "tau_2pt_ms", "td_ms"))
if not len(t632):
    t632 = F("tau")
C, d = np.polyfit(v, u, 1)
vt, v2 = t632[t632 > 0], t2[t2 > 0]
tau632 = vt.mean() / 1000.0 if len(vt) else float("nan")
tau2 = v2.mean() / 1000.0 if len(v2) else float("nan")
use2 = bool(len(v2))
tau = tau2 if use2 else tau632
M, tdm = C * tau, float(td.mean()) if len(td) else 0.0

if len(t50) and len(t90):
    print(" duty |  v_ss |  t50 |  t90 | t90/t50 | tau_2pt |    td\n"
          "------+-------+------+------+---------+---------+------")
    nan = float("nan")
    for i in range(len(u)):
        r = t90[i] / t50[i] if t50[i] > 0 else nan
        a = t2[i] if i < len(t2) else nan
        b = td[i] if i < len(td) else nan
        print(f" {u[i]:4.2f} | {v[i]:5.0f} | {t50[i]:4.0f} | {t90[i]:4.0f} |  {r:5.2f}  | {a:7.2f} | {b:5.1f}")
    print()

print(f"-> 采用{'两点法 tau_2pt' if use2 else '单点法 t632'}:")
print(f"    #define MOTOR_C_DUTY_PER_CNTS    {C:.6e}f")
print(f"    #define MOTOR_TAU_MS             {tau * 1000.0:.4f}f")
print(f"    #define MOTOR_D_DUTY             {d:.6f}f")
print(f"    #define MOTOR_TD_MS              {tdm:.2f}f\n")

# alpha_v_per_s 与 t_v_ms 范围（devdoc/02）
ts, tau_s, td_s = TS_MS / 1000.0, tau, tdm / 1000.0
akp = 1 / (2 * ZETA * tau_s) if ZETA > 0 and tau_s > 0 else math.inf
lb = max(LAMBDA / tau_s, akp) if tau_s > 0 else math.inf
ub_s = 1 / (NS * ts) if NS > 0 and ts > 0 else math.inf
ub_d = math.radians(DPHI_DELAY_MAX_DEG) / td_s if td_s > 0 else math.inf
um = U_MAX_DUTY - abs(d)
ub_sat = ((um / DV_LIN_CNTS + C) / (2 * ZETA * M) if um >= 0 else 0.0) if DV_LIN_CNTS > 0 and ZETA > 0 and M > 0 else math.inf


def noise_ub():
    if min(ZETA, M, DX_MIN_CNT, DU_ALLOW_DUTY, ts) <= 0:
        return 0.0
    tanp = math.tan(math.radians(min(max(DPHI_MAX_DEG, 5.0), 45.0)))

    def margin(a):
        kpv = max(2 * ZETA * M * a - C, 0.0)
        hi = DU_ALLOW_DUTY * ts / (kpv * DX_MIN_CNT) if kpv > 0 else math.inf
        return hi - (1 - math.exp(-a * ts / tanp))

    lo, hi = 0.0, 1e6
    for _ in range(80):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if margin(mid) > 0 else (lo, mid)
    return (lo + hi) / 2


ub = min(ub_s, ub_d, ub_sat, noise_ub())
tv = lambda a: ((2 * ZETA / a if ZERO_CANCEL else 1 / (tau_s * a * a)) + td_s) * 1000
lo, hi = sorted((tv(lb), tv(ub)))
print(f"-> alpha_v_per_s: [{lb:.4f}, {ub:.4f}] s^-1")
print(f"   t_v_ms:        [{lo:.4f}, {hi:.4f}] ms")
