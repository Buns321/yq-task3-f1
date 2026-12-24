import argparse, math, re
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
pid_cfg_v_m = re.search(r"static\s+const\s+pid_cfg_t\s+default_pid_cfg_v\s*=\s*\{(.*?)\n\};", src, re.S)
pid_cfg_v = pid_cfg_v_m.group(1) if pid_cfg_v_m else ""
define = lambda n: cnum(match(rf"^\s*#define\s+{n}\s+(.+)$", f"#define {n}", re.M))


def field(n, block=design, block_name="default_pid_design", default=None):
    m = re.search(rf"\.{n}\s*=\s*([^,\n]+)", block)
    if not m:
        if default is not None:
            return default
        raise ValueError(f"在 {block_name} 中找不到 .{n}")
    return m.group(1).strip()


TS_MS = define("CTRL_PERIOD_MS")
DX_MIN_CNT = define("MOTOR_DX_MIN_CNT")
U_MAX_DUTY = define("MOTOR_U_MAX_DUTY")
ZETA = cnum(field("zeta"))
DPHI_MAX_DEG = cnum(field("dphi_max_deg", default="15.0"))
DU_ALLOW_DUTY = cnum(field("du_allow_duty", default="0.03"))
_ip_m = re.search(r"\.p_on_measurement\s*=\s*([^,\n]+)", pid_cfg_v)
IS_IP = (_ip_m.group(1).strip().lower() == "true") if _ip_m else False

# main.c 中没有对应项的离线计算假设（对照 devdoc/02）
DEFAULT_LAMBDA = 1.5  # 默认推荐提速倍数（软下界，硬下界为 Kpv > 0）
NS_MIN = 6            # 采样拍数硬下限（对应采样率硬上界，devdoc/02: Ns = 6~10）
NS_REC = 10           # 保守推荐采样拍数（软上界）
DPHI_DELAY_MAX_DEG = 20.0
DV_LIN_CNTS = 2000.0
D_ZERO_EPS = 1e-3  # 空载时若 |d| 小于该值，按静摩擦死区 d=0 处理


def parse_args():
    p = argparse.ArgumentParser(description="电机开环标定拟合与 PID 带宽可行域计算")
    p.add_argument(
        "-l", "--lambda", dest="lam", type=float, default=None,
        help=f"期望闭环提速倍数 λ = α_v * τ (正数，不传则交互输入，默认 {DEFAULT_LAMBDA:g})",
    )
    args = p.parse_args()
    if args.lam is not None and (not math.isfinite(args.lam) or args.lam <= 0):
        p.error("--lambda 必须为正数")
    return args


def read_test_result():
    print("输入测试结果：")
    lines = []
    depth = 0
    while True:
        try:
            line = input("> " if not lines else "... ")
        except EOFError:
            break
        if not lines and not line.strip():
            continue
        lines.append(line)
        depth += line.count("{") - line.count("}")
        if "{" in line and depth <= 0:
            break
        if line.strip() == "":
            break
    text = "\n".join(lines).strip()
    if not text:
        raise SystemExit("未输入测试结果")
    return text


def ask_loaded():
    while True:
        try:
            ans = input("是否带载? [y/N]: ").strip().lower()
        except EOFError:
            return False
        if ans in ("y", "yes", "1", "true", "是", "带载", "有载"):
            return True
        if ans in ("", "n", "no", "0", "false", "否", "不带载", "空载"):
            return False
        print("请输入 y 或 n")


def ask_lambda(lam_min, lam_max, default):
    while True:
        try:
            ans = input(
                f"输入期望提速倍数 λ (可行区间 [{lam_min:.2f}, {lam_max:.2f}], 默认 {default:.2f}): "
            ).strip()
        except EOFError:
            return default
        if not ans:
            return default
        try:
            val = float(ans)
        except ValueError:
            print("请输入数字")
            continue
        if math.isfinite(val) and lam_min <= val <= lam_max:
            return val
        print(f"λ 需在 [{lam_min:.2f}, {lam_max:.2f}] 内才能保证可行域非空")


args = parse_args()
raw = read_test_result()
is_loaded = ask_loaded()

NUM = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"


print()

def F(name):
    return np.array([float(x) for x in re.findall(rf"\b{name}\s*=\s*({NUM})", raw)])


u, v, t50, t632, t90, t2, td = map(F, ("duty", "steady_speed", "t50_ms", "t632_ms", "t90_ms", "tau_2pt_ms", "td_ms"))
if not len(t632):
    t632 = F("tau")
if len(u) == 0 or len(v) != len(u):
    raise SystemExit("raw 中 duty / steady_speed 数据为空或长度不一致")
for name, arr in (("t50_ms", t50), ("t632_ms", t632), ("t90_ms", t90), ("tau_2pt_ms", t2), ("td_ms", td)):
    if len(arr) and len(arr) != len(u):
        raise SystemExit(f"raw 中 {name} 与 duty 数据长度不一致")

v_fit = v
if np.dot(v, u) < 0:
    # 标定速度与占空比符号相反时，按物理模型取反求正阻尼系数
    print("! duty 与 steady_speed 符号相反，已按 -steady_speed 拟合；请确认电机/编码器极性一致")
    v_fit = -v

# 按物理模型 u = C * v + d * sgn(v) 联合最小二乘拟合（兼容单向与正反双向标定）
A = np.column_stack([v_fit, np.sign(v_fit)])
C, d = np.linalg.lstsq(A, u, rcond=None)[0]
if not np.isfinite(C) or C <= 0:
    raise SystemExit(f"拟合得到的阻尼系数 C 非法: {C}")
if not is_loaded and abs(d) < D_ZERO_EPS:
    print(f"! 空载且拟合 |d|={abs(d):.6f} < {D_ZERO_EPS:g}，取 d=0")
    d = 0.0

# 分别拟合正转 (u = C+ * v + d+) 与反转 (|u| = C- * |v| + d-)，检查正反物理不对称
def fit_dir(mask, sign):
    if np.count_nonzero(mask) < 2 or np.ptp(v_fit[mask]) < 1e-6:
        return None
    c_dir, d_dir = np.polyfit(sign * v_fit[mask], sign * u[mask], 1)
    return float(c_dir), float(d_dir)

pos_fit = fit_dir(v_fit > 0, 1.0)
neg_fit = fit_dir(v_fit < 0, -1.0)

valid2 = t2 > 0
vt, v2 = t632[t632 > 0], t2[valid2]
tau632 = vt.mean() / 1000.0 if len(vt) else float("nan")
tau2 = v2.mean() / 1000.0 if len(v2) else float("nan")
use2 = bool(len(v2))
tau = tau2 if use2 else tau632
if not np.isfinite(tau) or tau <= 0:
    raise SystemExit("没有有效的 tau_2pt / t632 数据")
M = C * tau
td_valid = td[valid2] if (len(td) and len(t2) == len(td) and np.any(valid2)) else td
tdm = float(td_valid.mean()) if len(td_valid) else 0.0
if tdm < 0:
    print(f"! 平均 td={tdm:.2f} ms 为负，按物理纯滞后下限 0 处理")
    tdm = 0.0

if len(t50) and len(t90):
    nan = float("nan")
    header = ("duty", "v_ss", "t50", "t90", "t90/t50", "tau_2pt", "td")
    rows = []
    for i in range(len(u)):
        r = t90[i] / t50[i] if t50[i] > 0 else nan
        a = t2[i] if i < len(t2) else nan
        b = td[i] if i < len(td) else nan
        rows.append((
            f"{u[i]:.2f}",
            f"{v[i]:.0f}",
            f"{t50[i]:.0f}",
            f"{t90[i]:.0f}",
            f"{r:.2f}",
            f"{a:.2f}",
            f"{b:.1f}",
        ))
    widths = [max(len(h), *(len(row[j]) for row in rows)) for j, h in enumerate(header)]

    def print_row(cells):
        print(" | ".join(c.rjust(w) for c, w in zip(cells, widths)))

    print_row(header)
    print("-+-".join("-" * w for w in widths))
    for row in rows:
        print_row(row)
    print()

d_mag = abs(d)
print("在开环一阶模型 M·dv/dt + C·v = u - d·sgn(v) 中：")
print()
print(f"->  C = {C:.6e}f")
print(f"    M = {M:.6e}f")
if d >= 0:
    print(f"    d = {d_mag:.6f}f")
else:
    print(f"    d = (-){d_mag:.6f}f")
print(f"    tau = {tau * 1000.0:.4f}f")
print(f"    T_d = {tdm:.2f}f")
if pos_fit is not None or neg_fit is not None:
    print()
    print("正反转分向拟合:")
    if pos_fit is not None:
        print(f"    正转 (v > 0): C+ = {pos_fit[0]:.6e}f, d+ = {pos_fit[1]:.6f}f")
    if neg_fit is not None:
        print(f"    反转 (v < 0): C- = {neg_fit[0]:.6e}f, d- = {neg_fit[1]:.6f}f")
    if pos_fit is not None and neg_fit is not None:
        c_diff_pct = abs(pos_fit[0] - neg_fit[0]) / C * 100.0
        d_diff = pos_fit[1] - neg_fit[1]
        print(f"    不对称度:     ΔC/C = {c_diff_pct:.2f}%, d+ - d- = {d_diff:+.6f}")
print()

# alpha_v_per_s 与 t_v_ms 范围（devdoc/02）
ts, tau_s, td_s = TS_MS / 1000.0, tau, tdm / 1000.0
akp = 1 / (2 * ZETA * tau_s) if ZETA > 0 and tau_s > 0 else math.inf
lb_hard = akp
ub_s_hard = 1 / (NS_MIN * ts) if NS_MIN > 0 and ts > 0 else math.inf
ub_s_rec = 1 / (NS_REC * ts) if NS_REC > 0 and ts > 0 else math.inf
ub_d = math.radians(DPHI_DELAY_MAX_DEG) / td_s if td_s > 0 else math.inf
um = U_MAX_DUTY - abs(d)
ub_sat = ((um / DV_LIN_CNTS + C) / (2 * ZETA * M) if um >= 0 else 0.0) if DV_LIN_CNTS > 0 and ZETA > 0 and M > 0 else math.inf


def noise_ub():
    if ZETA <= 0 or M <= 0 or DX_MIN_CNT <= 0 or ts <= 0:
        return math.inf
    if DU_ALLOW_DUTY <= 0:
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


ub_noise = noise_ub()
bounds = (
    (f"采样率(Ns={NS_MIN})", ub_s_hard),
    ("纯滞后", ub_d),
    ("噪声", ub_noise),
    ("饱和", ub_sat),
)
ub_name, ub_hard = min(bounds, key=lambda item: item[1])
ub_rec = min(ub_s_rec, ub_hard)


def tv_ms(a):
    if not math.isfinite(a):
        return td_s * 1000.0 if a > 0 and math.isfinite(td_s) else math.inf
    if a <= 0 or tau_s <= 0 or ZETA <= 0:
        return math.inf
    if IS_IP:
        return (2 * ZETA / a + td_s) * 1000.0
    return (1 / (tau_s * a * a) + td_s) * 1000.0


if lb_hard > ub_hard:
    print(f"->  alpha_v_per_s 硬可行域为空: [{lb_hard:.4f}, {ub_hard:.4f}] s^-1 (瓶颈: {ub_name})")
    print(f"    下界: Kpv>0={akp:.4f}")
    print(f"    上界: 采样(Ns={NS_MIN})={ub_s_hard:.4f}, 纯滞后={ub_d:.4f}, 噪声={ub_noise:.4f}, 饱和={ub_sat:.4f}")
else:
    lam_min = lb_hard * tau_s
    lam_max = ub_hard * tau_s
    lam_rec_max = ub_rec * tau_s
    print(f"->  保证可行域非空的 λ 区间: [{lam_min:.2f}, {lam_max:.2f}] (保守 Ns={NS_REC} 上限: {lam_rec_max:.2f}, 瓶颈: {ub_name})")
    print(f"    硬件边界: Kpv>0={akp:.4f} | 采样(Ns={NS_MIN})={ub_s_hard:.4f}, 采样(Ns={NS_REC})={ub_s_rec:.4f}, 纯滞后={ub_d:.4f}, 噪声={ub_noise:.4f}, 饱和={ub_sat:.4f}")

    if args.lam is not None:
        LAMBDA = args.lam
    else:
        lam_default = DEFAULT_LAMBDA if lam_min <= DEFAULT_LAMBDA <= lam_max else min(max(1.0, lam_min), lam_max)
        LAMBDA = ask_lambda(lam_min, lam_max, lam_default)

    lb_sel = max(LAMBDA / tau_s, lb_hard)
    print()
    print(f"->  按 λ = {LAMBDA:g} 计算的可行域:")
    if lb_sel > ub_hard:
        print(f"  ! 所选 λ={LAMBDA:g} 超出上限 {lam_max:.2f}，可行域为空: [{lb_sel:.4f}, {ub_hard:.4f}] s^-1")
    else:
        print(f"    alpha_v_per_s: [{lb_sel:.4f}, {ub_hard:.4f}] s^-1")
        lo, hi = sorted((tv_ms(lb_sel), tv_ms(ub_hard)))
        print(f"    t_v_ms:        [{lo:.4f}, {hi:.4f}] ms")
        if lb_sel <= ub_rec:
            lo_r, hi_r = sorted((tv_ms(lb_sel), tv_ms(ub_rec)))
            print(f"    (保守 Ns={NS_REC} 子区间: alpha_v=[{lb_sel:.4f}, {ub_rec:.4f}] s^-1, t_v=[{lo_r:.4f}, {hi_r:.4f}] ms)")
