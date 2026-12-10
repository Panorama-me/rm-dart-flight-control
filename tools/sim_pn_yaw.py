#!/usr/bin/env python3
"""
RoboMaster 飞镖偏航通道闭环比例导引（PN）仿真与参数扫描框架。

设计原则
--------
1. 气动被控对象直接由实飞遥测（12.10 telem_00011~00018 六发有效飞行）辨识得到，
   包含侧滑角→航迹转弯滞后（T_alpha）、舵机一阶滞后（tau_s）、气动失速/软饱和非线性
   （u_sat 与大舵角失速反效模型）以及相机视场半角（+-160 px @ f=600 px -> +-14.93 deg）。
2. 制导律、方案 A 惯性系线性 KF（500 Hz 预测 + 37 Hz 视觉更新 + 4 ms 延迟回溯 +
   第 2 帧两点速度初值 + +-6 deg 门限 + 300 ms 超时复位）、舵机步进限幅（30 us/2ms）、
   脱锁航向锁存（连续 2 帧丢目标切回 yaw_pid）均与 STM32 固件 Control_Task.c 1:1 对齐。
3. 先做「闭环实飞复现验证」（确保仿真能重现 N=3 / N=4 下真实飞行的末段大偏转、
   vis_rate 发散与脱靶量），再做全参数网格扫描 + 气动摄动鲁棒性检验。

用法:
    python tools/sim_pn_yaw.py --data-dir "D:/ROBOMASTER竞赛飞镖兵种代码"
    python tools/sim_pn_yaw.py --data-dir "D:/ROBOMASTER竞赛飞镖兵种代码" --sweep
"""

import argparse
import csv
import math
import os
import random

# =============================================================================
# 固件常量（与 ctl_task.h / Control_Task.c 严格一致）
# =============================================================================
DT_CTRL = 0.002               # 500 Hz 控制周期 (s)
FOCAL_PX = 600.0              # 相机等效焦距 (px)
HALF_WIDTH_PX = 160.0         # QVGA 半宽 (px)，对应半视场 14.93 deg
VISION_DELAY_MS = 4           # 中心净延迟补偿 (ms)
CAM_PERIOD_MS = 27            # OpenMV 实测 ~37 Hz 视觉帧间隔 (ms)

KF_Q = 1200.0                 # DART_VISION_INERT_Q ((deg/s)^2/s)
KF_R = 0.10                   # DART_VISION_INERT_R_DEG2 (deg^2)
KF_GATE_DEG = 6.0             # DART_VISION_INERT_GATE_DEG
KF_GATE_RESET_MS = 300        # DART_VISION_INERT_GATE_RESET_MS
KF_INIT_P11 = 400.0           # DART_VISION_INERT_INIT_P11
KF_INIT_MIN_DT_S = 0.010
KF_INIT_MAX_DT_S = 0.150

SERVO_MAX_STEP_US = 30.0      # DART_SERVO_MAX_STEP_US (us / 2ms)
UNLOCK_LOST_FRAMES = 2        # DART_DESCENT_UNLOCK_LOST_FRAMES

# 脱锁后自稳 PID（DART_YAW_KP / KI / KD）
YAW_STAB_KP = 20.0
YAW_STAB_KI = 5.0
YAW_STAB_KD = 2.5
YAW_STAB_OUT_MAX = 420.0
YAW_STAB_I_MAX = 120.0

# 12.10 六发实测闭环标定气动参数（名义模型）
# 标定依据：
#   1) 11.19 实测下降段侧向加速度 MotionAccel_b = 1.5~2.1 m/s^2 -> 6~8 deg 侧滑对应 T_alpha ≈ 1.10 s；
#   2) 12.10 六发真实初值（由各发实测初段 vis_rate 反推 g0_off = los0 - vr0*tgo0）下，
#      T_alpha = 1.10 s 在闭环复现 (max_gz, max_vx, max_vr) 上取得全局最小误差。
NOMINAL_PLANT = {
    "V": 18.0,                # 下降段平均空速 (m/s)
    "T_alpha": 1.10,          # 侧滑角 -> 航迹转弯时间常数 (s)，1/T_alpha = 0.91 s^-1
    "Bu": 2.24,               # 偏航舵面控制效能 ((deg/s^2)/us)
    "M_beta": 1.50,           # 偏航静稳定恢复系数 (1/s^2)
    "M_r": 3.40,              # 偏航角速率阻尼 (1/s)
    "tau_s": 0.045,           # 舵机+气动一阶等效滞后 (s)
    "u_stall_knee": 250.0,    # 气动线性上限 (us，对应 22.5 deg 纯偏航舵；叠加俯仰后单舵 >35 deg)
    "u_stall_slope": 0.15,    # 超过失速拐点后的边际舵效折减系数
    "u_stall_rev": 330.0,     # 严重失速反转阈值 (us，00017 在 -350 us 单舵 76.5 deg 时失速反效)
    "beta_lift_max": 25.0,    # 机身/尾翼侧滑升力线性上限 (deg)
}

# 12.10 六发实测初始条件（由系统辨识从 telem_00011~00018 抽取）
REAL_SHOT_FILES = [
    ("00011", 3.0, "telem_00011.csv"),
    ("00013", 3.0, "telem_00013.csv"),
    ("00014", 3.0, "telem_00014.csv"),
    ("00015", 3.0, "telem_00015.csv"),
    ("00017", 4.0, "telem_00017.csv"),
    ("00018", 4.0, "telem_00018.csv"),
]

# 每发的气动静偏置、上升段继承配平与过靶后至撞击的滑行延迟（g0_off 直接由各发实测初段 visR 算出）
REAL_SHOT_INITS = {
    "00011": {"u_trim": +60.0, "trim_ff": +35.0, "dt_post": 0.160},
    "00013": {"u_trim": +35.0, "trim_ff": +5.0,  "dt_post": 0.115},
    "00014": {"u_trim": +65.0, "trim_ff": -10.0, "dt_post": 0.210},
    "00015": {"u_trim": +30.0, "trim_ff": +15.0, "dt_post": 0.080},
    "00017": {"u_trim": -25.0, "trim_ff": -20.0, "dt_post": 0.145},
    "00018": {"u_trim": +42.0, "trim_ff": +15.0, "dt_post": 0.020},
}


def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def wrap_180(a):
    while a > 180.0:
        a -= 360.0
    while a <= -180.0:
        a += 360.0
    return a


def unwrap_deg(angles):
    out = [angles[0]]
    for a in angles[1:]:
        d = a - out[-1]
        while d > 180.0:
            d -= 360.0
        while d <= -180.0:
            d += 360.0
        out.append(out[-1] + d)
    return out


# =============================================================================
# 固件 1:1 方案 A 惯性系线性 KF
# =============================================================================
class InertialLinearKF:
    def __init__(self, rate_max=150.0):
        self.rate_max = rate_max
        self.reset()

    def reset(self):
        self.angle = 0.0
        self.rate = 0.0
        self.p00 = 0.0
        self.p01 = 0.0
        self.p11 = 0.0
        self.initialized = 0
        self.init_ms = 0
        self.last_update_ms = 0

    def predict(self, dt):
        if not self.initialized:
            return
        dt2 = dt * dt
        dt3 = dt2 * dt
        self.angle = wrap_180(self.angle + self.rate * dt)
        p00 = self.p00 + 2.0 * dt * self.p01 + dt2 * self.p11 + (KF_Q * dt3) / 3.0
        p01 = self.p01 + dt * self.p11 + 0.5 * KF_Q * dt2
        p11 = self.p11 + KF_Q * dt
        self.p00 = p00
        self.p01 = p01
        self.p11 = p11

    def in_gate(self, meas_lam_deg):
        if not self.initialized:
            return True
        innov = wrap_180(meas_lam_deg - self.angle)
        return -KF_GATE_DEG <= innov <= KF_GATE_DEG

    def update(self, meas_lam_deg, tick_ms):
        if self.initialized == 0:
            self.angle = wrap_180(meas_lam_deg)
            self.rate = 0.0
            self.p00 = 0.5
            self.p01 = 0.0
            self.p11 = 100.0
            self.initialized = 1
            self.init_ms = tick_ms
            self.last_update_ms = tick_ms
            return True

        if not self.in_gate(meas_lam_deg):
            if (tick_ms - self.last_update_ms) > KF_GATE_RESET_MS:
                self.reset()
                return self.update(meas_lam_deg, tick_ms)
            return False

        innov = wrap_180(meas_lam_deg - self.angle)
        if self.initialized == 1:
            dt_init_s = (tick_ms - self.init_ms) * 0.001
            self.initialized = 2
            if KF_INIT_MIN_DT_S <= dt_init_s <= KF_INIT_MAX_DT_S:
                self.angle = wrap_180(meas_lam_deg)
                self.rate = clamp(innov / dt_init_s, -self.rate_max, self.rate_max)
                self.p00 = KF_R
                self.p01 = 0.0
                self.p11 = KF_INIT_P11
                self.last_update_ms = tick_ms
                return True

        s = self.p00 + KF_R
        if s < 1e-6:
            return False
        k0 = self.p00 / s
        k1 = self.p01 / s
        self.angle = wrap_180(self.angle + k0 * innov)
        self.rate = clamp(self.rate + k1 * innov, -self.rate_max, self.rate_max)
        p00, p01, p11 = self.p00, self.p01, self.p11
        self.p00 = (1.0 - k0) * p00
        self.p01 = (1.0 - k0) * p01
        self.p11 = p11 - k1 * p01
        self.last_update_ms = tick_ms
        return True


# =============================================================================
# 单发闭环仿真内核
# =============================================================================
def aero_effective_u(u_net, plant, enable_stall=True):
    """气动舵效模型：低舵角线性；超过失速拐点饱和；极端舵角可出现失速反效。"""
    if not enable_stall:
        return u_net
    au = abs(u_net)
    knee = plant["u_stall_knee"]
    rev = plant["u_stall_rev"]
    slope = plant["u_stall_slope"]
    if au <= knee:
        return u_net
    if au <= rev:
        eff = knee + slope * (au - knee)
    else:
        peak = knee + slope * (rev - knee)
        # 超过严重失速区后升力坍塌（模拟 00017 单舵 76.5 deg 时 gz 反转）
        eff = max(0.0, peak - 0.8 * (au - rev))
    return math.copysign(eff, u_net)


def simulate_closed_loop(scenario, ctrl, plant=None, enable_stall=True,
                         cam_noise_px=0.5, seed=42, record_trace=False):
    """
    运行一次 500 Hz 完整偏航闭环拦截仿真。

    scenario dict:
        tgo0:        起锁到撞击目标面的标称飞行时间 (s)
        psi0:        起锁时机头偏航角 (deg)
        r0:          起锁时偏航角速率 gz (deg/s)
        los0:        起锁时目标相对机头视线角 (deg，左正右负，vx = -600*tan(los))
        g0_off:      起锁时速度航迹相对机头夹角 gamma0 - psi0 (deg)
        u_trim:      真实气动偏航静偏置 (us，需要加 +u_trim 舵量才能飞直)
        trim_ff:     上升段学到并继承给 PN 的偏航配平前馈 (us)

    ctrl dict:
        N:           DART_PN_N
        K_LOS:       DART_PN_K_LOS
        K_RATE:      DART_PN_K_RATE
        RATE_MAX:    DART_PN_RATE_MAX
        OUT_MAX:     DART_PN_OUT_MAX
        (可选) N_end: 若设置，支持线性调度或保持恒定
    """
    p = dict(NOMINAL_PLANT)
    if plant:
        p.update(plant)

    rng = random.Random(seed)
    V = p["V"]
    tgo0 = scenario["tgo0"]
    psi = scenario["psi0"]
    r = scenario["r0"]
    los0 = scenario["los0"]
    gamma = psi + scenario["g0_off"]
    u_trim = scenario["u_trim"]
    trim_ff = scenario["trim_ff"]

    lam0 = psi + los0
    R0 = V * tgo0
    # 局部平面坐标：飞镖起点 (0, 0)，目标在 (xt, yt) 处（距离 R0，方位 lam0）
    xt = R0 * math.cos(math.radians(lam0))
    yt = R0 * math.sin(math.radians(lam0))
    # 沿初始视线方向的单位向量，用于定义「穿过目标垂直面」时的横偏脱靶量
    ux = math.cos(math.radians(lam0))
    uy = math.sin(math.radians(lam0))

    x, y = 0.0, 0.0
    u_servo = trim_ff
    u_act = trim_ff

    kf = InertialLinearKF(rate_max=ctrl["RATE_MAX"])
    gyro_int = 0.0
    gyro_hist = []  # list of (tick_ms, gyro_int)
    # 视觉延迟队列（真实相机曝光在 t_exp，到达 F103 在 t_exp + VISION_DELAY_MS）
    pending_cam = []

    lost_frames = 0
    unlocked = False
    unlock_t = None
    unlock_reason = None
    unlock_yaw = psi
    stab_i = trim_ff
    last_los_cam = los0

    # 统计指标
    max_abs_gz = abs(r)
    max_abs_gz_late = 0.0     # tgo < 0.35 s 的峰值偏航角速率
    max_abs_vr = 0.0
    max_abs_vx = abs(-FOCAL_PX * math.tan(math.radians(los0)))
    max_abs_u = 0.0
    max_abs_beta = abs(psi - gamma)
    sat_steps = 0
    total_vis_steps = 0
    early_u_sum = 0.0
    early_steps = 0
    late_u_sum = 0.0
    late_steps = 0
    u_chatter_sum = 0.0
    prev_u_cmd = trim_ff
    vis_r_at_mid = None
    vis_r_at_late = None
    stall_steps = 0

    min_dist = R0
    miss_signed = 0.0
    prev_along = -R0

    trace = [] if record_trace else None
    max_steps = int((tgo0 + 0.35) / DT_CTRL)
    next_cam_ms = 0

    for step in range(max_steps):
        tick_ms = step * 2
        t = tick_ms * 0.001

        dx = xt - x
        dy = yt - y
        dist = math.hypot(dx, dy)
        if dist < min_dist:
            min_dist = dist

        # 沿初始视线轴到目标平面的剩余距离 along_rem = (xt-x)*ux + (yt-y)*uy
        along_rem = dx * ux + dy * uy
        cross_err = -dx * uy + dy * ux  # 目标在右侧为负，飞镖偏左为正
        tgo_est = along_rem / V

        # 检测穿过目标垂直面（精确线性插值求撞击脱靶量）
        if step > 0 and along_rem <= 0.0 and prev_along > 0.0:
            frac = prev_along / (prev_along - along_rem)
            x_hit = prev_x + frac * (x - prev_x)
            y_hit = prev_y + frac * (y - prev_y)
            miss_signed = -(xt - x_hit) * uy + (yt - y_hit) * ux
            min_dist = min(min_dist, abs(miss_signed))
            break
        prev_along = along_rem
        prev_x, prev_y = x, y

        # 记录陀螺积分历史（500 Hz）
        gyro_int += r * DT_CTRL
        gyro_hist.append((tick_ms, gyro_int))
        if len(gyro_hist) > 80:
            gyro_hist.pop(0)

        # 相机曝光采样（~37 Hz，含 4 ms 传输/卷帘净延迟）
        if tick_ms >= next_cam_ms:
            next_cam_ms += CAM_PERIOD_MS
            lam_true = math.degrees(math.atan2(dy, dx))
            los_true = wrap_180(lam_true - psi)
            # FOV 判断：+-160 px（约 +-14.93 deg）
            if abs(los_true) < 40.0:
                vx_true = -FOCAL_PX * math.tan(math.radians(los_true))
            else:
                vx_true = math.copysign(999.0, -los_true)
            vx_meas = vx_true + (rng.gauss(0.0, cam_noise_px) if cam_noise_px > 0 else 0.0)
            vx_meas = round(vx_meas)
            recognized = (abs(vx_meas) <= HALF_WIDTH_PX) and (dist > 0.15)
            pending_cam.append((tick_ms + VISION_DELAY_MS, vx_meas, recognized))

        # 处理到达 F103 的视觉帧
        while pending_cam and pending_cam[0][0] <= tick_ms:
            arr_ms, vx_meas, recognized = pending_cam.pop(0)
            if recognized:
                lost_frames = 0
                cam_yaw_deg = -math.degrees(math.atan(vx_meas / FOCAL_PX))
                # 回溯 arr_ms - VISION_DELAY_MS 时的 gyro_int
                target_ms = arr_ms - VISION_DELAY_MS
                g_del = gyro_hist[0][1]
                for hm, hg in reversed(gyro_hist):
                    if hm <= target_ms:
                        g_del = hg
                        break
                meas_lam = wrap_180(g_del + cam_yaw_deg)
                kf.update(meas_lam, arr_ms)
                last_los_cam = cam_yaw_deg
                if abs(vx_meas) > max_abs_vx:
                    max_abs_vx = abs(vx_meas)
            else:
                lost_frames += 1

        # 500 Hz KF 预测
        kf.predict(DT_CTRL)
        # 实时相对视线角（与 Control_Task.c 一致）
        los_now = wrap_180(kf.angle - gyro_int) if kf.initialized else last_los_cam
        omega_kf = kf.rate if kf.initialized else 0.0

        # 判断是否视觉脱锁
        if (not unlocked) and (lost_frames >= UNLOCK_LOST_FRAMES):
            unlocked = True
            unlock_t = t
            unlock_reason = "fov_out" if dist > 0.35 else "near_target"
            unlock_yaw = psi
            stab_i = trim_ff

        # 偏航控制律（500 Hz）
        if not unlocked:
            total_vis_steps += 1
            rate_cmd = ctrl["N"] * omega_kf + ctrl["K_LOS"] * los_now
            rate_cmd = clamp(rate_cmd, -ctrl["RATE_MAX"], ctrl["RATE_MAX"])
            u_cmd = trim_ff + ctrl["K_RATE"] * (rate_cmd - r)
            u_cmd = clamp(u_cmd, -ctrl["OUT_MAX"], ctrl["OUT_MAX"])

            if abs(u_cmd) >= ctrl["OUT_MAX"] - 2.0:
                sat_steps += 1
            if abs(u_cmd - u_trim) > p["u_stall_knee"]:
                stall_steps += 1
            if tgo_est >= 0.45:
                early_u_sum += abs(u_cmd)
                early_steps += 1
            else:
                late_u_sum += abs(u_cmd)
                late_steps += 1
            if abs(omega_kf) > max_abs_vr:
                max_abs_vr = abs(omega_kf)
            if vis_r_at_mid is None and tgo_est <= 0.45:
                vis_r_at_mid = omega_kf
            if vis_r_at_late is None and tgo_est <= 0.20:
                vis_r_at_late = omega_kf
        else:
            err = wrap_180(unlock_yaw - psi)
            stab_i = clamp(stab_i + YAW_STAB_KI * err * DT_CTRL, -YAW_STAB_I_MAX, YAW_STAB_I_MAX)
            u_cmd = clamp(YAW_STAB_KP * err + stab_i - YAW_STAB_KD * r,
                          -YAW_STAB_OUT_MAX, YAW_STAB_OUT_MAX)

        u_chatter_sum += abs(u_cmd - prev_u_cmd)
        prev_u_cmd = u_cmd

        # 舵机步进限幅（30 us / 2 ms）
        du = clamp(u_cmd - u_servo, -SERVO_MAX_STEP_US, SERVO_MAX_STEP_US)
        u_servo += du
        if abs(u_servo) > max_abs_u:
            max_abs_u = abs(u_servo)

        # 舵机/气动一阶滞后 + 失速非线性
        u_act += (u_servo - u_act) * (DT_CTRL / max(DT_CTRL, p["tau_s"]))
        u_eff = aero_effective_u(u_act - u_trim, p, enable_stall=enable_stall)

        # 偏航动力学积分
        beta = psi - gamma
        if abs(beta) > max_abs_beta:
            max_abs_beta = abs(beta)
        beta_lift = clamp(beta, -p["beta_lift_max"], p["beta_lift_max"])
        d_gamma = beta_lift / p["T_alpha"]
        d_psi = r
        d_r = p["Bu"] * u_eff - p["M_beta"] * beta - p["M_r"] * r

        x += V * math.cos(math.radians(gamma)) * DT_CTRL
        y += V * math.sin(math.radians(gamma)) * DT_CTRL
        gamma += d_gamma * DT_CTRL
        psi += d_psi * DT_CTRL
        r += d_r * DT_CTRL

        if abs(r) > max_abs_gz:
            max_abs_gz = abs(r)
        if tgo_est < 0.35 and abs(r) > max_abs_gz_late:
            max_abs_gz_late = abs(r)

        if record_trace and (step % 10 == 0):
            trace.append({
                "t": t, "tgo": tgo_est, "psi": psi, "gamma": gamma,
                "gz": r, "omega_kf": omega_kf, "los": los_now,
                "u_cmd": u_cmd, "u_servo": u_servo, "beta": beta,
                "cross_err": cross_err, "unlocked": unlocked,
            })

    return {
        "miss_m": abs(miss_signed) if prev_along > 0 and along_rem <= 0 else min_dist,
        "miss_signed_m": miss_signed,
        "max_gz": max_abs_gz,
        "max_gz_late": max_abs_gz_late,
        "max_vr": max_abs_vr,
        "vr_mid": abs(vis_r_at_mid) if vis_r_at_mid is not None else 0.0,
        "vr_late": abs(vis_r_at_late) if vis_r_at_late is not None else 0.0,
        "max_vx": max_abs_vx,
        "max_u": max_abs_u,
        "max_beta": max_abs_beta,
        "sat_pct": 100.0 * sat_steps / max(1, total_vis_steps),
        "stall_pct": 100.0 * stall_steps / max(1, total_vis_steps),
        "early_u": early_u_sum / max(1, early_steps),
        "late_u": late_u_sum / max(1, late_steps),
        "chatter": u_chatter_sum / max(1, step),
        "fov_unlock": unlocked and (unlock_reason == "fov_out"),
        "unlock_tgo": (tgo0 - unlock_t) if unlock_t is not None else 0.0,
        "trace": trace,
    }


# =============================================================================
# 从本地实飞 CSV 加载场景并做闭环复现验证
# =============================================================================
def load_real_scenarios(data_dir):
    scenarios = []
    for sid, N_real, fname in REAL_SHOT_FILES:
        path = os.path.join(data_dir, fname)
        if not os.path.exists(path):
            continue
        rows = list(csv.DictReader(open(path, "r", encoding="utf-8")))
        t0 = int(rows[0]["t_ms"])
        yaws = unwrap_deg([float(r["yaw_deg"]) for r in rows])
        st5 = [i for i, r in enumerate(rows) if int(r["state"]) == 5]
        st8 = [i for i, r in enumerate(rows) if int(r["state"]) == 8]
        vis = [i for i in st5 if (int(rows[i]["flags"]) & 2)
               and abs(float(rows[i]["out_pitch_deg"]) + 28.0) > 0.1]
        t_land = int(rows[st8[0]]["t_ms"]) - t0
        i0, i1 = vis[0], vis[-1]
        r0_row = rows[i0]
        init = REAL_SHOT_INITS[sid]
        t_cpa_ms = t_land - init["dt_post"] * 1000.0
        tgo0 = (t_cpa_ms - (int(r0_row["t_ms"]) - t0)) / 1000.0
        los0 = -math.degrees(math.atan(int(r0_row["vis_x_px"]) / FOCAL_PX))
        # 直接由起锁后第 2~5 帧实测惯性视线率反推初始速度航迹角偏差 g0_off = los0 - vr0*tgo0
        vrs_init = [float(rows[vis[k]]["vis_rate_dps"]) for k in range(2, min(6, len(vis)))]
        vr0_obs = sum(vrs_init) / len(vrs_init)
        g0_off_obs = los0 - vr0_obs * tgo0

        # 提取实飞指标用于对照
        gz_obs = [abs(float(rows[i]["gz_dps"])) for i in vis]
        vr_obs = [abs(float(rows[i]["vis_rate_dps"])) for i in vis]
        vx_obs = [abs(int(rows[i]["vis_x_px"])) for i in vis]
        dyaw_obs = yaws[i1] - yaws[i0]
        # 末段残余脱靶估算（按 CPA 时刻取 t_cpa - t >= 80 ms 的最后一帧）
        valid_tail = [i for i in vis if (t_cpa_ms - (int(rows[i]["t_ms"]) - t0)) >= 80]
        itail = valid_tail[-1] if valid_tail else i1
        tgo_tail = max(0.05, (t_cpa_ms - (int(rows[itail]["t_ms"]) - t0)) / 1000.0)
        zem_end_obs = abs(float(rows[itail]["vis_rate_dps"])) * (tgo_tail ** 2) * math.pi / 180.0 * NOMINAL_PLANT["V"]

        scenarios.append({
            "sid": sid,
            "N_real": N_real,
            "tgo0": tgo0,
            "psi0": yaws[i0],
            "r0": float(r0_row["gz_dps"]),
            "los0": los0,
            "g0_off": g0_off_obs,
            "u_trim": init["u_trim"],
            "trim_ff": init["trim_ff"],
            "obs": {
                "dyaw": dyaw_obs,
                "max_gz": max(gz_obs),
                "max_vr": max(vr_obs),
                "max_vx": max(vx_obs),
                "zem_end": zem_end_obs,
                "blind_ms": t_land - (int(rows[i1]["t_ms"]) - t0),
            },
        })
    return scenarios


def build_synthetic_suite():
    """构建覆盖典型 + 极端工况的合成测试集（初始脱靶 0.6~2.1 m，视觉时长 0.70~1.15 s）。"""
    suite = []
    # (name, tgo0, los0, g0_off, u_trim, trim_ff)
    # 初始脱靶 ≈ V * tgo0 * sin(g0_off - los0)
    cases = [
        ("S1_小偏_短段", 0.75, -1.5, +1.0, +20.0, +10.0),   # ~0.59 m
        ("S2_中偏_中段", 0.90, -2.5, +1.5, +40.0, +15.0),   # ~1.13 m
        ("S3_大偏_中段", 0.90, -3.5, +2.5, +50.0, +15.0),   # ~1.69 m
        ("S4_大偏_短段", 0.70, -3.5, +2.0, +40.0, +10.0),   # ~1.21 m
        ("S5_反向中偏",  0.90, +2.5, -1.5, -35.0, -10.0),   # -1.13 m 对称右偏
        ("S6_零偏抗扰",  0.95, -0.5, +0.2, +60.0, +10.0),   # ~0.21 m + 50 us 配平残差
        ("S7_超长段",    1.15, -3.0, +1.5, +35.0, +15.0),   # ~1.62 m
        ("S8_极限偏",    0.85, -4.5, +3.0, +60.0, +20.0),   # ~2.00 m
    ]
    for name, tgo0, los0, g0_off, u_trim, trim_ff in cases:
        suite.append({
            "sid": name, "N_real": 3.0,
            "tgo0": tgo0, "psi0": 0.0, "r0": -2.0,
            "los0": los0, "g0_off": g0_off,
            "u_trim": u_trim, "trim_ff": trim_ff,
        })
    return suite


def validate_real_flights(scenarios):
    print("=" * 102)
    print("一、闭环仿真 vs 12.10 实飞复现验证（相同初始条件 + 实飞实际 N=3 / N=4）")
    print("=" * 102)
    print(f"{'架次':<6} {'N':>3} | {'实飞max_gz':>10} {'仿真max_gz':>10} | {'实飞max_vr':>10} {'仿真max_vr':>10} | {'实飞末脱靶':>10} {'仿真脱靶':>9} | {'实飞maxVx':>9} {'仿真maxVx':>9}")
    print("-" * 102)
    for sc in scenarios:
        ctrl = {
            "N": sc["N_real"], "K_LOS": 2.5, "K_RATE": 12.0,
            "RATE_MAX": 150.0, "OUT_MAX": 350.0,
        }
        res = simulate_closed_loop(sc, ctrl, enable_stall=True, cam_noise_px=0.5)
        o = sc["obs"]
        print(f"{sc['sid']:<6} {sc['N_real']:3.0f} | {o['max_gz']:10.1f} {res['max_gz']:10.1f} | "
              f"{o['max_vr']:10.1f} {res['max_vr']:10.1f} | {o['zem_end']:9.2f}m {res['miss_m']:8.2f}m | "
              f"{o['max_vx']:9.0f} {res['max_vx']:9.0f}")


def eval_config(scenarios, ctrl, plant=None, enable_stall=True, cam_noise_px=0.5):
    results = [simulate_closed_loop(sc, ctrl, plant=plant, enable_stall=enable_stall,
                                    cam_noise_px=cam_noise_px)
               for sc in scenarios]
    misses = [r["miss_m"] for r in results]
    hit_035 = sum(1 for m in misses if m <= 0.35)
    hit_050 = sum(1 for m in misses if m <= 0.50)
    fov_losses = sum(1 for r in results if r["fov_unlock"])
    early_fov = sum(1 for r in results if r["fov_unlock"] and r["unlock_tgo"] > 0.25)
    return {
        "miss_mean": sum(misses) / len(misses),
        "miss_max": max(misses),
        "hit_035": hit_035,
        "hit_050": hit_050,
        "n": len(results),
        "gz_late_mean": sum(r["max_gz_late"] for r in results) / len(results),
        "gz_peak_max": max(r["max_gz"] for r in results),
        "vr_late_mean": sum(r["vr_late"] for r in results) / len(results),
        "max_vx_max": max(r["max_vx"] for r in results),
        "early_u_mean": sum(r["early_u"] for r in results) / len(results),
        "late_u_mean": sum(r["late_u"] for r in results) / len(results),
        "sat_pct_mean": sum(r["sat_pct"] for r in results) / len(results),
        "stall_pct_mean": sum(r["stall_pct"] for r in results) / len(results),
        "chatter_mean": sum(r["chatter"] for r in results) / len(results),
        "fov_losses": fov_losses,
        "early_fov": early_fov,
        "per_shot": results,
    }


def run_sweep(real_scenarios, synth_scenarios):
    print("\n" + "=" * 116)
    print("二、主参数网格扫描（6 发实飞场景 + 8 组合计 14 工况，含气动失速模型）")
    print("=" * 116)
    all_sc = real_scenarios + synth_scenarios

    # 1. 扫描 N 与 K_LOS（固定 K_RATE=12, RATE_MAX=150, OUT_MAX=240 与基准 350 对比）
    print("\n--- [扫描 A] N × K_LOS（OUT_MAX=240 us 防失速，K_RATE=12，RATE_MAX=150）---")
    hdr = (f"{'N':>4} {'K_LOS':>5} {'OUT':>4} | {'实飞均脱靶':>9} {'全14均脱靶':>9} {'最大脱靶':>8} "
           f"{'<=0.35m':>7} {'<=0.5m':>6} | {'末段gz':>6} {'末段vr':>6} {'前期u':>6} {'末段u':>6} "
           f"{'失速%':>5} {'早脱':>4}")
    print(hdr)
    print("-" * len(hdr))

    for N_b in (3.0, 4.0):
        ctrl = {"N": N_b, "K_LOS": 2.5, "K_RATE": 12.0, "RATE_MAX": 150.0, "OUT_MAX": 350.0}
        er = eval_config(real_scenarios, ctrl)
        ea = eval_config(all_sc, ctrl)
        print(f"{N_b:4.1f} {2.5:5.1f} {350:4d} | {er['miss_mean']:8.2f}m {ea['miss_mean']:8.2f}m {ea['miss_max']:7.2f}m "
              f"{ea['hit_035']:3d}/{ea['n']:<3d} {ea['hit_050']:2d}/{ea['n']:<3d} | "
              f"{ea['gz_late_mean']:6.1f} {ea['vr_late_mean']:6.1f} {ea['early_u_mean']:6.0f} {ea['late_u_mean']:6.0f} "
              f"{ea['stall_pct_mean']:5.1f} {ea['early_fov']:4d}  <-- 现状基线")

    print("-" * len(hdr))
    for K_LOS in (0.0, 1.0, 1.5, 2.0, 2.5, 3.0):
        for N_val in (4.0, 5.0, 6.0, 6.5, 7.0, 8.0):
            ctrl = {"N": N_val, "K_LOS": K_LOS, "K_RATE": 12.0, "RATE_MAX": 150.0, "OUT_MAX": 240.0}
            er = eval_config(real_scenarios, ctrl)
            ea = eval_config(all_sc, ctrl)
            print(f"{N_val:4.1f} {K_LOS:5.1f} {240:4d} | {er['miss_mean']:8.2f}m {ea['miss_mean']:8.2f}m {ea['miss_max']:7.2f}m "
                  f"{ea['hit_035']:3d}/{ea['n']:<3d} {ea['hit_050']:2d}/{ea['n']:<3d} | "
                  f"{ea['gz_late_mean']:6.1f} {ea['vr_late_mean']:6.1f} {ea['early_u_mean']:6.0f} {ea['late_u_mean']:6.0f} "
                  f"{ea['stall_pct_mean']:5.1f} {ea['early_fov']:4d}")

    # 2. 扫描 OUT_MAX 与 K_RATE / RATE_MAX（固定优选主力 N=7.0, K_LOS=2.5）
    print("\n--- [扫描 B] OUT_MAX × K_RATE × RATE_MAX（固定 N=7.0, K_LOS=2.5，14 工况）---")
    print(f"{'OUT':>4} {'K_RT':>5} {'RMAX':>5} | {'实飞均脱靶':>9} {'全14均脱靶':>9} {'最大脱靶':>8} "
          f"{'<=0.35m':>7} | {'末段gz':>6} {'前期u':>6} {'末段u':>6} {'饱和%':>5} {'失速%':>5} {'抖动':>5} {'早脱':>4}")
    print("-" * 112)
    for out_m in (180.0, 210.0, 240.0, 250.0, 300.0, 350.0):
        for k_rt in (10.0, 12.0, 15.0):
            for r_max in (120.0, 150.0):
                if k_rt != 12.0 and (out_m not in (240.0, 250.0) or r_max != 150.0):
                    continue
                if r_max != 150.0 and out_m not in (240.0, 250.0):
                    continue
                ctrl = {"N": 7.0, "K_LOS": 2.5, "K_RATE": k_rt, "RATE_MAX": r_max, "OUT_MAX": out_m}
                er = eval_config(real_scenarios, ctrl)
                ea = eval_config(all_sc, ctrl)
                print(f"{out_m:4.0f} {k_rt:5.1f} {r_max:5.0f} | {er['miss_mean']:8.2f}m {ea['miss_mean']:8.2f}m {ea['miss_max']:7.2f}m "
                      f"{ea['hit_035']:3d}/{ea['n']:<3d} | {ea['gz_late_mean']:6.1f} {ea['early_u_mean']:6.0f} {ea['late_u_mean']:6.0f} "
                      f"{ea['sat_pct_mean']:5.1f} {ea['stall_pct_mean']:5.1f} {ea['chatter_mean']:5.1f} {ea['early_fov']:4d}")

    # 3. 跨 T_alpha 全气动包线鲁棒性检验（Ta = 0.55 ~ 2.00 s + 慢舵机 + 高噪）
    print("\n--- [扫描 C] 候选方案跨全气动包线鲁棒性对比（14 工况；格式: 均脱靶/末gz/早脱框数）---")
    candidates = [
        ("现状 N=3.0 KL=2.5 OUT=350", {"N": 3.0, "K_LOS": 2.5, "K_RATE": 12.0, "RATE_MAX": 150.0, "OUT_MAX": 350.0}),
        ("现状 N=4.0 KL=2.5 OUT=350", {"N": 4.0, "K_LOS": 2.5, "K_RATE": 12.0, "RATE_MAX": 150.0, "OUT_MAX": 350.0}),
        ("稳健档 N=6.0 KL=2.0 OUT=240", {"N": 6.0, "K_LOS": 2.0, "K_RATE": 12.0, "RATE_MAX": 150.0, "OUT_MAX": 240.0}),
        ("推荐档 N=7.0 KL=2.5 OUT=240", {"N": 7.0, "K_LOS": 2.5, "K_RATE": 12.0, "RATE_MAX": 150.0, "OUT_MAX": 240.0}),
        ("激进档 N=8.0 KL=2.5 OUT=240", {"N": 8.0, "K_LOS": 2.5, "K_RATE": 12.0, "RATE_MAX": 150.0, "OUT_MAX": 240.0}),
        ("反例 N=7.0 KL=0.0 OUT=240",   {"N": 7.0, "K_LOS": 0.0, "K_RATE": 12.0, "RATE_MAX": 150.0, "OUT_MAX": 240.0}),
    ]
    plant_variants = [
        ("Ta=0.55(高升)", {"T_alpha": 0.55}, 0.5),
        ("Ta=0.75",       {"T_alpha": 0.75}, 0.5),
        ("Ta=1.10(名义)", {"T_alpha": 1.10}, 0.5),
        ("Ta=1.50(低升)", {"T_alpha": 1.50}, 0.5),
        ("Ta=2.00(极低)", {"T_alpha": 2.00}, 0.5),
        ("高噪1.5px",     {"T_alpha": 1.10}, 1.5),
    ]
    print(f"{'方案':<26} | " + " | ".join(f"{pv[0]:<15}" for pv in plant_variants) + " | 跨包线均脱")
    print("-" * 142)
    for cname, ctrl in candidates:
        cells = []
        ms = []
        for pname, p_ov, noise in plant_variants:
            ea = eval_config(all_sc, ctrl, plant=p_ov, enable_stall=True, cam_noise_px=noise)
            if "高噪" not in pname:
                ms.append(ea["miss_mean"])
            cells.append(f"{ea['miss_mean']:4.2f}m/{ea['gz_late_mean']:3.0f}/早{ea['early_fov']:<2d}")
        print(f"{cname:<26} | " + " | ".join(f"{c:<15}" for c in cells) + f" | {sum(ms)/len(ms):.3f}m")

    # 4. 逐发对照：6 发实飞在「现状」vs「稳健档 N=6/KL=2」vs「推荐档 N=7/KL=2.5」vs「激进档 N=8/KL=2.5」
    print("\n--- [扫描 D] 12.10 六发实飞逐发对比（名义 Ta=1.10 s；格式: 脱靶 / 末段gz / 脱锁剩余tgo）---")
    c6 = {"N": 6.0, "K_LOS": 2.0, "K_RATE": 12.0, "RATE_MAX": 150.0, "OUT_MAX": 240.0}
    c7 = {"N": 7.0, "K_LOS": 2.5, "K_RATE": 12.0, "RATE_MAX": 150.0, "OUT_MAX": 240.0}
    c8 = {"N": 8.0, "K_LOS": 2.5, "K_RATE": 12.0, "RATE_MAX": 150.0, "OUT_MAX": 240.0}
    print(f"{'架次':<6} | {'现状 (N=3/4,KL=2.5)':<22} | {'稳健 (N=6.0,KL=2.0)':<22} | {'推荐 (N=7.0,KL=2.5)':<22} | {'激进 (N=8.0,KL=2.5)':<22}")
    print("-" * 106)
    for sc in real_scenarios:
        cb = {"N": sc["N_real"], "K_LOS": 2.5, "K_RATE": 12.0, "RATE_MAX": 150.0, "OUT_MAX": 350.0}
        rb = simulate_closed_loop(sc, cb)
        r6 = simulate_closed_loop(sc, c6)
        r7 = simulate_closed_loop(sc, c7)
        r8 = simulate_closed_loop(sc, c8)
        fmt = lambda r: f"{r['miss_m']:.2f}m / {r['max_gz_late']:4.0f} / {r['unlock_tgo']*1000:3.0f}ms"
        print(f"{sc['sid']:<6} | {fmt(rb):<22} | {fmt(r6):<22} | {fmt(r7):<22} | {fmt(r8):<22}")


def main():
    ap = argparse.ArgumentParser(description="RoboMaster 飞镖偏航 PN 闭环仿真与参数扫描")
    ap.add_argument("--data-dir", default=r"D:\ROBOMASTER竞赛飞镖兵种代码",
                    help="存放 telem_00011~00018.csv 的目录")
    ap.add_argument("--sweep", action="store_true", help="运行完整参数扫描与鲁棒性检验")
    args = ap.parse_args()

    real_sc = load_real_scenarios(args.data_dir)
    if real_sc:
        validate_real_flights(real_sc)
    else:
        print(f"[WARN] 未在 {args.data_dir} 找到 telem_00011~00018.csv，仅使用合成场景。")
    synth_sc = build_synthetic_suite()
    if args.sweep:
        run_sweep(real_sc, synth_sc)


if __name__ == "__main__":
    main()
