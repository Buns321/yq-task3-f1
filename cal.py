import re
import numpy as np

# 直接粘贴 GDB `p cal.datas` 的输出（兼容新格式 t50/t632/t90/tau_2pt/td 与旧格式 tau）
raw = """
$1 = {{duty = 1, steady_speed = 9000, t50_ms = 50, t632_ms = 70, t90_ms = 160, tau_2pt_ms = 68.3468399, td_ms = 2.62557983}, {duty = 0.200000003, steady_speed = 1800, t50_ms = 70, t632_ms = 95, t90_ms = 200, tau_2pt_ms = 80.7735367, td_ms = 14.0120506}, {duty = 0.800000012, steady_speed = 7710, t50_ms = 50, t632_ms = 75, t90_ms = 180, tau_2pt_ms = 80.7735367, td_ms = -5.98794937}, {duty = 0.5, steady_speed = 4830, t50_ms = 70, t632_ms = 110, t90_ms = 245, tau_2pt_ms = 108.733612, td_ms = -5.36840057}, {duty = 1, steady_speed = 9010, t50_ms = 50, t632_ms = 70, t90_ms = 135, tau_2pt_ms = 52.8134689, td_ms = 13.3924942}}
"""


def parse_field(name: str) -> np.ndarray:
    return np.array([float(x) for x in re.findall(rf"\b{name}\s*=\s*([-0-9.eE]+)", raw)])


u = parse_field("duty")
v = parse_field("steady_speed")
t50_ms = parse_field("t50_ms")
t632_ms = parse_field("t632_ms")
t90_ms = parse_field("t90_ms")
tau_2pt_ms = parse_field("tau_2pt_ms")
td_ms = parse_field("td_ms")

# 兼容旧格式（仅有 tau 字段）
if len(t632_ms) == 0:
    t632_ms = parse_field("tau")

# 最小二乘拟合 u = C * v + d
C, d = np.polyfit(v, u, 1)

valid_t632 = t632_ms[t632_ms > 0]
valid_tau_2pt = tau_2pt_ms[tau_2pt_ms > 0]

tau_632_mean = valid_t632.mean() / 1000.0 if len(valid_t632) > 0 else float("nan")
tau_2pt_mean = valid_tau_2pt.mean() / 1000.0 if len(valid_tau_2pt) > 0 else float("nan")

# 优先使用两点法 tau_2pt（已剔除纯滞后 td），否则回退到单点法 t632
use_2pt = len(valid_tau_2pt) > 0
tau_mean = tau_2pt_mean if use_2pt else tau_632_mean
M = C * tau_mean

if len(t50_ms) > 0 and len(t90_ms) > 0:
    print("step | duty |  v_ss |  t50 | t632 |  t90 | t90/t50 | tau_2pt |    td")
    print("-----+-------+-------+------+------+------+---------+---------+------")
    for i in range(len(u)):
        ratio = (t90_ms[i] / t50_ms[i]) if t50_ms[i] > 0 else float("nan")
        tau2 = tau_2pt_ms[i] if i < len(tau_2pt_ms) else float("nan")
        td = td_ms[i] if i < len(td_ms) else float("nan")
        print(
            f"  {i:2d} | {u[i]:5.2f} | {v[i]:5.0f} | {t50_ms[i]:4.0f} | "
            f"{t632_ms[i]:4.0f} | {t90_ms[i]:4.0f} |  {ratio:5.2f}  | {tau2:7.2f} | {td:5.1f}"
        )
    valid_ratio = t90_ms[(t50_ms > 0) & (t90_ms > 0)] / t50_ms[(t50_ms > 0) & (t90_ms > 0)]
    print()
    print(f"    t90/t50 mean = {valid_ratio.mean():.2f}  (理想无滞后一阶系统 ≈ 3.32)")
    print(f"    tau_632 mean = {tau_632_mean * 1000:.2f} ms")
    print(f"    tau_2pt mean = {tau_2pt_mean * 1000:.2f} ms  (td mean = {td_ms.mean():.2f} ms)")
    print()

print(f"->  采用 {'两点法 tau_2pt' if use_2pt else '单点法 t632'}:")
print(f"    #define MOTOR_C_DUTY_PER_CNTS    {C:.6e}f")
print(f"    #define MOTOR_TAU_MS             {tau_mean * 1000.0:.4f}f")
print(f"    #define MOTOR_D_DUTY    {d:.6f}f")
print(f"    M   = {M:.6e}")
print()

# 算 PID 参数（改这里的 alpha_v_per_s 和 zeta 即可）
alpha_v_per_s = 20.0
zeta = 1.0
Kpv = 2 * zeta * M * alpha_v_per_s - C
Kiv = M * alpha_v_per_s**2
Kpx_min, Kpx_max = alpha_v_per_s / 8.0, alpha_v_per_s / 4.0

print(f"set alpha_v_per_s={alpha_v_per_s},")
print(f"    zeta={zeta}")
print()
print(f"->  Kpv =  {Kpv:.6f},")
print(f"    Kiv =  {Kiv:.6f},")
print(f"    Kpx in [{Kpx_min:.2f}, {Kpx_max:.2f}]")
