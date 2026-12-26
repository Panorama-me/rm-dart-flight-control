#include "ctl_task.h"

#include "ins_task.h"
#include "tim.h"
#include "usart.h"

#include <math.h>
#include <string.h>

/* 全局飞控运行时数据结构，保存状态、PID、遥测、视觉滤波等信息 */
DartControlRuntime_t DartControl;

#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
static float debug_ref_gyro_yaw_deg;
static float debug_ref_gyro_pitch_deg;
#else
static float debug_ref_yaw_deg;
static float debug_ref_pitch_deg;
#endif
static uint32_t debug_imu_ready_ms;
static uint8_t debug_ref_valid;
/* 视线角速率可选低通状态（MODE 1）。无目标时清零，避免陈旧值带进下一次视觉。 */
static float pn_omega_lpf;
/* 下降段 MODE 1 偏航配平前馈：首次锁定目标时锁存上升段 yaw_pid.Iout，抵消气动偏置。 */
static float yaw_pn_trim_ff;
/* 下降段末端脱锁航向/俯仰锁存：已锁定追踪后目标出视野时保持当前姿态（航向带制动提前量），
   避免回拉 launch_yaw 或切回 -29 度滑翔造成临撞前大幅反向打舵。 */
static float descent_unlock_yaw_deg;
static uint8_t descent_unlock_yaw_valid;
static float descent_unlock_pitch_deg;
static uint8_t descent_unlock_pitch_valid;
#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
/* 方案 A 双轴：机体陀螺积分角历史缓冲（int_gz 左转为正、int_gy 低头为正，含 gx 离轴滚转补偿；
   不用欧拉 yaw，避免大俯冲角下 1/cos(pitch) 放大导致 gz 泄漏；共占 384 字节 RAM）。 */
static float gyro_yaw_int_deg;
static float gyro_pitch_down_int_deg;
static int16_t gyro_yaw_hist_deg100[DART_YAW_HIST_LEN];
static int16_t gyro_pitch_hist_deg100[DART_YAW_HIST_LEN];
static uint16_t gyro_hist_ms[DART_YAW_HIST_LEN];
static uint8_t gyro_hist_head;
static uint8_t gyro_hist_count;
static uint8_t gyro_hist_imu_armed;
/* 首帧初始化时间戳：用于第 2 帧两点差分直接赋予速度初值，消除起步归零滞后。 */
static uint32_t vision_x_init_ms;
static uint32_t vision_y_init_ms;
/* 单轴最近一次通过门限更新时间戳：防止另一轴续命 last_target_ms 导致被拒收轴永久锁死。 */
static uint32_t vision_x_last_update_ms;
static uint32_t vision_y_last_update_ms;
/* 当前帧生效的卷帘快门动态延迟（毫秒），供陀螺回溯与前推输出共用。 */
static uint32_t vision_eff_delay_ms;
#endif

/* 握手 ACK 接收缓冲（OpenMV -> F103） */
static uint8_t ack_buf[DART_ACK_FRAME_LEN];
static uint8_t ack_index = 0U;
static uint8_t reset_buf[DART_RESET_FRAME_LEN];
static uint8_t reset_index = 0U;

/**
 * @brief 浮点数限幅
 * @param value 输入值
 * @param minimum 下限
 * @param maximum 上限
 * @return 限幅后的值
 */
static float constrain_float(float value, float minimum, float maximum)
{
    if (value < minimum)
        return minimum;
    if (value > maximum)
        return maximum;
    return value;
}

/**
 * @brief 将角度归一化到 [-180, 180] 度
 * @param angle 输入角度（度）
 * @return 归一化后的角度
 */
static float wrap_180(float angle)
{
    while (angle > 180.0f)
        angle -= 360.0f;
    while (angle < -180.0f)
        angle += 360.0f;
    return angle;
}

/**
 * @brief 攻角增益调度（MODE 2）：返回幅值 G(|dpsi|) >= 0，符号由调用方 dpsi 自带
 */
static float dart_aoa_gain_of(float dpsi)
{
    float mag = fabsf(dpsi);
    float g = DART_YAW_AOA_GAIN_MIN +
              (DART_YAW_AOA_GAIN_MAX - DART_YAW_AOA_GAIN_MIN) *
              mag / (mag + DART_YAW_AOA_RAW_HALF);

    return g;
}
#if DART_YAW_CALIB_ENABLE
/*
 * @brief 对原始偏航角做上电零偏补偿
 * @param raw_yaw 原始偏航角（度）
 * @param now_ms 当前时间戳（毫秒）
 * @return 补偿后的偏航角（度）
 *
 * 补偿量 = 标定期总漂移 + 漂移速率 x 标定结束后的经过时间。
 * 标定未完成或漂移低于阈值时原样返回。
 */
static float yaw_with_bias_compensation(float raw_yaw, uint32_t now_ms)
{
    if (!DartControl.yaw_calib_done)
        return raw_yaw;
    return wrap_180(raw_yaw -
                    DartControl.yaw_calib_drift_deg -
                    DartControl.yaw_bias_dps *
                    ((now_ms - DartControl.yaw_calib_end_ms) * 0.001f));
}
#endif


/**
 * @brief 设置飞行状态并记录进入该状态的时间戳
 * @param state 目标飞行状态
 */
static void set_state(DartFlightState_e state)
{
    DartControl.flight_state = state;
    DartControl.telemetry.state = state;
    DartControl.state_enter_ms = HAL_GetTick();
}

/**
 * @brief 复位单个 PID 控制器的内部状态
 * @param pid PID 结构体指针
 */
static void reset_pid(PID_t *pid)
{
    pid->Iout = 0.0f;
    pid->ITerm = 0.0f;
    pid->Output = 0.0f;
    pid->Last_Output = 0.0f;
    pid->Last_Err = 0.0f;
    pid->Last_Dout = 0.0f;
    pid->DWT_CNT = DWT->CYCCNT;
}

/**
 * @brief 复位所有控制轴（偏航、俯仰、横滚）的 PID
 */
static void reset_all_control_pids(void)
{
    reset_pid(&DartControl.yaw_pid);
    reset_pid(&DartControl.yaw_vision_pid);
    reset_pid(&DartControl.pitch_pid);
    reset_pid(&DartControl.pitch_vision_pid);
    reset_pid(&DartControl.roll_pid);
}

/* 陀螺角速率（输入单位 rad/s）作为 PID 的微分反馈。 */
static void gyro_rate_derivative(PID_t *pid)
{
    pid->Dout = -pid->Kd * pid->Measure;
}

static float calculate_axis_pid(PID_t *pid, float error, float rate_rad_s)
{
    float rate_deg_s = rate_rad_s * DART_RAD_TO_DEG;

    /* Ref - Measure 仍等于角度误差；Measure 输入的是陀螺角速率。 */
    return PID_Calculate(pid, rate_deg_s, rate_deg_s + error);
}

/**
 * @brief 初始化单轴 PID（挂接陀螺角速率微分回调，各轴独立指定变速积分窗口与标志位）
 */
static void init_axis_pid(PID_t *pid, float kp, float ki, float kd,
                          float changing_a, float changing_b,
                          uint8_t improve)
{
    PID_Init(pid,
             DART_PID_MAX_OUTPUT_US,
             DART_PID_INTEGRAL_LIMIT_US,
             DART_PID_DEADBAND_DEG,
             kp,
             ki,
             kd,
             changing_a,
             changing_b,
             DART_PID_OUTPUT_LPF_RC,
             DART_PID_DERIVATIVE_LPF_RC,
             DART_PID_OLS_ORDER,
             improve);
    pid->User_Func2_f = gyro_rate_derivative;
}
/*
 * @brief 俯仰速率环：把俯仰角拉向目标角，增益/限幅由调用方给
 * @param ins 惯性导航数据
 * @param target_deg 目标俯仰角（度）
 * @param gain 角度偏差 -> 期望低头速率的换算系数（1/秒），决定收敛快慢
 * @param max_rate 期望低头速率限幅（度/秒）
 * @return pitch 通道舵机输出（微秒），输出侧按低头/抬头分别限幅
 *
 * 不直接按角度误差给力，而是先算「期望低头速率」= gain x 角度偏差，
 * 再限幅到正负 max_rate；舵面 = RATE_KD x (期望速率 - 实际速率)。
 * 接近目标时期望速率自动减小，到达即稳定，不会过冲。
 *
 * 增益做成参数，是为了让「视觉段快、滑翔段慢」两套参数互不牵连：
 * 共用一个 gain 时，为了视觉跟得快把 gain 调大，滑翔段就会过驱。
 */
static float pitch_rate_loop(const INS_t *ins, float target_deg,
                             float gain, float max_rate)
{
    float rate_cmd;
    float rate_now;
    float rate_err;

    /* 低头为正：当前角高于目标角时给正速率 */
    rate_cmd = gain * (DART_INS_PITCH_DEG(ins) - target_deg);
    rate_cmd = constrain_float(rate_cmd, -max_rate, max_rate);

    rate_now = -DART_INS_PITCH_RATE_RAD_S(ins) * DART_RAD_TO_DEG;
    rate_err = rate_cmd - rate_now;

    /* 低头侧限幅挡在力矩反转点之前：11.14 实测俯仰通道超过约 17 度后，
       舵面越大机头反而越抬头，pitch 卡在 -20 下不去。
       抬头侧放宽，刹车本来就要靠大偏度。 */
    return constrain_float(
        DART_DESCENT_PITCH_OUTPUT_SIGN * DART_GLIDE_RATE_KD * rate_err,
        -DART_GLIDE_MAX_OUTPUT_DOWN_US,
        DART_GLIDE_MAX_OUTPUT_UP_US);
}

/* 滑翔段：慢速拉向基准滑翔角（无目标时用）。 */
static float glide_pitch_output(const INS_t *ins, float target_deg)
{
    return pitch_rate_loop(ins, target_deg,
                           DART_GLIDE_RATE_GAIN,
                           DART_GLIDE_MAX_RATE);
}

#if (DART_PITCH_GUIDANCE_MODE == DART_PITCH_GUIDANCE_RATE_LOOP)
/* 视觉段原方案：按俯仰角度偏差给期望低头速率。 */
static float vision_pitch_output(const INS_t *ins, float target_deg)
{
    return pitch_rate_loop(ins, target_deg,
                           DART_VISION_PITCH_RATE_GAIN,
                           DART_VISION_PITCH_MAX_RATE);
}
#endif


/**
 * @brief 设置指定舵机通道的 PWM 比较值（脉宽，单位 us）
 * @param index 舵机索引 0~3
 * @param pulse_us 脉宽微秒值
 *
 * 注意：索引与定时器通道的映射关系在 switch 中定义，需与硬件连接一致。
 */
static void set_servo_compare(uint8_t index, uint16_t pulse_us)
{
    DartControl.telemetry.servo_us[index] = pulse_us;
    switch (index)
    {
    case 0U:
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, pulse_us);
        break;
    case 1U:
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pulse_us);
        break;
    case 2U:
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse_us);
        break;
    default:
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, pulse_us);
        break;
    }
}

/**
 * @brief 舵机混控输出
 * @param pitch_us 俯仰通道控制量（us）
 * @param yaw_us 偏航通道控制量（us）
 * @param roll_us 横滚通道控制量（us）
 *
 * 说明：采用 X 型尾翼布局进行混控，将三个轴的指令分配到四个舵机。
 *       输出前进行限幅和步进限制，防止舵机行程过大或变化过快。
 */
static void write_servo_outputs(float pitch_us, float yaw_us, float roll_us)
{
    float mixed[4];
    uint16_t requested;
    uint16_t previous;
    uint8_t i;

    /* 应用各轴输出符号，适配机械安装方向 */
    pitch_us *= DART_PITCH_OUTPUT_SIGN;
    yaw_us *= DART_YAW_OUTPUT_SIGN;
    roll_us *= DART_ROLL_OUTPUT_SIGN;

    /* X 型尾翼混控分配。舵机编号与方向必须在约束状态下逐项验证。 */
    /* X 型尾翼分配：四个舵机分别组合俯仰、偏航、横滚指令 */
    mixed[0] = pitch_us + yaw_us + roll_us;
    mixed[1] = pitch_us - yaw_us + roll_us;
    mixed[2] = -pitch_us - yaw_us + roll_us;
    mixed[3] = -pitch_us + yaw_us + roll_us;

    for (i = 0U; i < 4U; i++)
    {
        /* 将混控量限制在舵机机械行程范围内 */
        mixed[i] = constrain_float(mixed[i],
                                   (float)DART_SERVO_MIN_US - DART_SERVO_CENTER_US,
                                   (float)DART_SERVO_MAX_US - DART_SERVO_CENTER_US);
        requested = (uint16_t)((float)DART_SERVO_CENTER_US + mixed[i]);
        previous = DartControl.telemetry.servo_us[i];
        if (previous == 0U)
            previous = DART_SERVO_CENTER_US;

        /* 限制每个控制周期内舵机脉宽的最大变化量，保护舵机 */
        if (requested > (uint16_t)(previous + DART_SERVO_MAX_STEP_US))
            requested = (uint16_t)(previous + DART_SERVO_MAX_STEP_US);
        else if ((uint16_t)(requested + DART_SERVO_MAX_STEP_US) < previous)
            requested = (uint16_t)(previous - DART_SERVO_MAX_STEP_US);

        DartControl.telemetry.servo_us[i] = requested;
        /* 调试模式只算不驱动：遥测照常更新，PWM 保持中位。 */
        if (DART_MODE != DART_MODE_DEBUG)
            set_servo_compare(i, requested);
    }
}

/**
 * @brief 将所有舵机回中
 */
static void center_servos(void)
{
    uint8_t i;

    for (i = 0U; i < 4U; i++)
        set_servo_compare(i, DART_SERVO_CENTER_US);
}

/**
 * @brief 复位视觉 EKF 滤波器
 * @param ekf EKF 结构体指针
 */
static void vision_ekf_reset(DartVisionAxisEkf_t *ekf)
{
    memset(ekf, 0, sizeof(*ekf));
}

#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
/* 方案 A 双轴：清空机体陀螺积分角与历史环形缓冲。 */
static void gyro_hist_reset(void)
{
    gyro_yaw_int_deg = 0.0f;
    gyro_pitch_down_int_deg = 0.0f;
    gyro_hist_head = 0U;
    gyro_hist_count = 0U;
    vision_x_init_ms = 0U;
    vision_y_init_ms = 0U;
    vision_x_last_update_ms = 0U;
    vision_y_last_update_ms = 0U;
    vision_eff_delay_ms = DART_VISION_DELAY_MS;
}

/* 每控制周期压入一条 (int_gz, int_gy_down, now_ms)，供视觉帧按延迟回溯对齐。 */
static void gyro_hist_push(float yaw_int_deg, float pitch_down_int_deg, uint32_t now_ms)
{
    gyro_yaw_hist_deg100[gyro_hist_head] = (int16_t)(wrap_180(yaw_int_deg) * 100.0f);
    gyro_pitch_hist_deg100[gyro_hist_head] = (int16_t)(wrap_180(pitch_down_int_deg) * 100.0f);
    gyro_hist_ms[gyro_hist_head] = (uint16_t)now_ms;
    gyro_hist_head = (uint8_t)((gyro_hist_head + 1U) % DART_YAW_HIST_LEN);
    if (gyro_hist_count < DART_YAW_HIST_LEN)
        gyro_hist_count++;
}

/* 按时间戳线性插值查出 (sample_tick_ms - delay_ms) 时刻的历史积分角（度）。 */
static float gyro_hist_get_delayed(const int16_t *deg100_buf,
                                   uint32_t sample_tick_ms,
                                   uint32_t delay_ms,
                                   float fallback_deg)
{
    uint16_t target_ms;
    uint8_t i;
    uint8_t idx;
    uint8_t prev_idx = 0U;
    int16_t prev_diff = 0;

    if (gyro_hist_count == 0U)
        return fallback_deg;

    target_ms = (uint16_t)(sample_tick_ms - delay_ms);
    idx = (uint8_t)((gyro_hist_head + DART_YAW_HIST_LEN - 1U) % DART_YAW_HIST_LEN);

    for (i = 0U; i < gyro_hist_count; i++)
    {
        int16_t diff = (int16_t)(gyro_hist_ms[idx] - target_ms);

        if (diff <= 0)
        {
            float a0 = (float)deg100_buf[idx] * 0.01f;

            if ((i > 0U) && (prev_diff > 0) && (prev_diff > diff))
            {
                float a1 = (float)deg100_buf[prev_idx] * 0.01f;
                float frac = (float)(-diff) / (float)(prev_diff - diff);

                return wrap_180(a0 + frac * wrap_180(a1 - a0));
            }
            return a0;
        }
        prev_idx = idx;
        prev_diff = diff;
        idx = (uint8_t)((idx + DART_YAW_HIST_LEN - 1U) % DART_YAW_HIST_LEN);
    }
    return (float)deg100_buf[prev_idx] * 0.01f;
}

/* 方案 A 惯性系单轴线性 KF（yaw/pitch 共用；状态 [惯性视线角(度), 速率(度/秒)]）。 */
static void vision_inert_init(DartVisionAxisEkf_t *kf, float meas_lam_deg)
{
    kf->angle = wrap_180(meas_lam_deg);
    kf->rate = 0.0f;
    kf->p00 = 0.5f;
    kf->p01 = 0.0f;
    kf->p10 = 0.0f;
    kf->p11 = 100.0f;
    kf->initialized = 1U;
}

static void vision_inert_predict(DartVisionAxisEkf_t *kf, float dt)
{
    float dt2;
    float dt3;
    float p00;
    float p01;
    float p11;

    if (!kf->initialized)
        return;

    dt2 = dt * dt;
    dt3 = dt2 * dt;
    kf->angle = wrap_180(kf->angle + kf->rate * dt);

    /* 连续白噪声角加速度过程噪声：Q * [dt^3/3, dt^2/2; dt^2/2, dt] */
    p00 = kf->p00 + dt * (kf->p01 + kf->p10) + dt2 * kf->p11 +
          (DART_VISION_INERT_Q * dt3) * 0.33333333f;
    p01 = kf->p01 + dt * kf->p11 + 0.5f * DART_VISION_INERT_Q * dt2;
    p11 = kf->p11 + DART_VISION_INERT_Q * dt;

    kf->p00 = p00;
    kf->p01 = p01;
    kf->p10 = p01;
    kf->p11 = p11;
}

static uint8_t vision_inert_in_gate(const DartVisionAxisEkf_t *kf,
                                    float meas_lam_deg)
{
    float innov;

    if (!kf->initialized)
        return 1U;

    innov = wrap_180(meas_lam_deg - kf->angle);
    return ((innov >= -DART_VISION_INERT_GATE_DEG) &&
            (innov <= DART_VISION_INERT_GATE_DEG)) ? 1U : 0U;
}

static void vision_inert_update(DartVisionAxisEkf_t *kf,
                                float meas_lam_deg,
                                uint32_t sample_tick_ms,
                                uint32_t *init_ms_slot)
{
    float innov;
    float s;
    float k0;
    float k1;
    float p00;
    float p01;
    float p10;
    float p11;

    if (kf->initialized == 0U)
    {
        vision_inert_init(kf, meas_lam_deg);
        *init_ms_slot = sample_tick_ms;
        return;
    }

    innov = wrap_180(meas_lam_deg - kf->angle);
    if (kf->initialized == 1U)
    {
        float dt_init_s = (float)(sample_tick_ms - *init_ms_slot) * 0.001f;

        kf->initialized = 2U;
        if ((dt_init_s >= DART_VISION_INERT_INIT_MIN_DT_S) &&
            (dt_init_s <= DART_VISION_INERT_INIT_MAX_DT_S))
        {
            /* 第 2 帧两点差分直接给角速率初值，消除首 2 帧起步归零滞后。 */
            kf->angle = wrap_180(meas_lam_deg);
            kf->rate = constrain_float(innov / dt_init_s,
                                       -DART_PN_RATE_MAX, DART_PN_RATE_MAX);
            kf->p00 = DART_VISION_INERT_R_DEG2;
            kf->p01 = 0.0f;
            kf->p10 = 0.0f;
            kf->p11 = DART_VISION_INERT_INIT_P11;
            return;
        }
    }

    s = kf->p00 + DART_VISION_INERT_R_DEG2;
    if (s < 0.000001f)
        return;

    k0 = kf->p00 / s;
    k1 = kf->p10 / s;
    kf->angle = wrap_180(kf->angle + k0 * innov);
    kf->rate = constrain_float(kf->rate + k1 * innov,
                               -DART_PN_RATE_MAX, DART_PN_RATE_MAX);

    p00 = kf->p00;
    p01 = kf->p01;
    p10 = kf->p10;
    p11 = kf->p11;
    kf->p00 = (1.0f - k0) * p00;
    kf->p01 = (1.0f - k0) * p01;
    kf->p10 = p10 - k1 * p00;
    kf->p11 = p11 - k1 * p01;
    kf->p01 = 0.5f * (kf->p01 + kf->p10);
    kf->p10 = kf->p01;
}
#endif

#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_RAW_RATE
/* 保留最新视线角不做滤波，只对帧间角速率做平滑。 */
static void vision_raw_rate_update(DartVisionAxisEkf_t *state,
                                   float measured_angle,
                                   float inv_frame_dt,
                                   float rate_alpha,
                                   uint8_t rate_valid)
{
    float raw_rate;
    const float rate_limit =
        DART_VISION_RAW_RATE_LIMIT_DEG_S * DART_DEG_TO_RAD;

    if (rate_valid && state->initialized)
    {
        raw_rate = (measured_angle - state->angle) * inv_frame_dt;
        raw_rate = constrain_float(raw_rate, -rate_limit, rate_limit);
        state->rate += rate_alpha * (raw_rate - state->rate);
    }
    else
    {
        /* 首帧或帧间隔异常：没有可信的速率增量，按衰减处理，不硬清零。
           首帧时 rate 本来就是 0，这条分支只在帧间隔越界时起作用。 */
        state->rate *= DART_VISION_RATE_LOST_DECAY;
    }

    state->angle = measured_angle;
    state->initialized = 1U;
}
#endif

/**
 * @brief 更新视觉滤波器，包括预测、读取邮箱数据、更新、链路状态判断
 * @param dt 时间步长（秒）
 * @param now_ms 当前系统时间（毫秒）
 */
static void update_vision_filter(float dt, uint32_t now_ms,
                                 float gyro_yaw_deg,
                                 float gyro_pitch_down_deg,
                                 uint8_t ins_valid)
{
    uint32_t sequence_before;
    uint32_t sequence_after;
    uint32_t sample_tick;
    int16_t sample_x;
    int16_t sample_y;
    uint8_t sample_recognized;
    uint8_t measurement_valid;
#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
    float meas_yaw_deg = 0.0f;
    float meas_pitch_deg = 0.0f;
    uint8_t yaw_in_gate = 0U;
    uint8_t pitch_in_gate = 0U;
#else
    uint8_t previous_recognized;
    uint8_t rate_valid;
    uint32_t frame_dt_ms;
    float frame_dt_s;
    float inv_frame_dt;
    float rate_alpha;
    float measured_x_angle;
    float measured_y_angle;
#endif
    /* 引导中心固定为 (0,0)：OpenMV 发送相对 ROI 中心的像素偏移 */
    float center_x = 0.0f;
    float center_y = 0.0f;
    float focal_x = DART_CAMERA_FOCAL_X_PX;
    float focal_y = DART_CAMERA_FOCAL_Y_PX;

#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
    /* 方案 A 双轴预测：yaw 与 pitch 均走惯性系线性 KF */
    vision_inert_predict(&DartControl.vision_x_ekf, dt);
    vision_inert_predict(&DartControl.vision_y_ekf, dt);
#else
    (void)dt;
    (void)gyro_yaw_deg;
    (void)gyro_pitch_down_deg;
    (void)ins_valid;
#endif

    /* 无锁读取视觉邮箱，确保帧数据一致性 */
    do
    {
        sequence_before = DartControl.vision_mailbox.sequence;
        sample_x = DartControl.vision_mailbox.x;
        sample_y = DartControl.vision_mailbox.y;
        sample_recognized = DartControl.vision_mailbox.recognized;
        sample_tick = DartControl.vision_mailbox.tick_ms;
        sequence_after = DartControl.vision_mailbox.sequence;
    } while (sequence_before != sequence_after);

    if (sequence_after != DartControl.processed_vision_sequence)
    {
        DartControl.processed_vision_sequence = sequence_after;
        DartControl.telemetry.vision.last_frame_ms = sample_tick;
        DartControl.telemetry.vision.frame_count = sequence_after;
#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_RAW_RATE
        previous_recognized = DartControl.telemetry.vision.recognized;
#endif
        DartControl.telemetry.vision.recognized = 0U;

        measurement_valid =
            (sample_recognized &&
             (fabsf((float)sample_x) <= (DART_IMAGE_WIDTH_PX * 0.5f)) &&
             (fabsf((float)sample_y) <= (DART_IMAGE_HEIGHT_PX * 0.5f))) ? 1U : 0U;

#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
        if (measurement_valid)
        {
            float cam_yaw_deg;
            float cam_pitch_deg;
            float eff_delay_f;
            uint32_t eff_delay_ms;
            float yaw_delayed;
            float pitch_delayed;

            cam_yaw_deg = DART_CAMERA_YAW_SIGN *
                          atanf(((float)sample_x - center_x) / focal_x) *
                          DART_RAD_TO_DEG + DART_CAMERA_YAW_BIAS_DEG;
            cam_pitch_deg = DART_CAMERA_PITCH_SIGN *
                            atanf(((float)sample_y - center_y) / focal_y) *
                            DART_RAD_TO_DEG + DART_CAMERA_PITCH_BIAS_DEG;
            /* 卷帘快门行位置补偿：底边(sample_y > 0)曝光更晚，所需延迟更小。 */
            eff_delay_f = DART_VISION_DELAY_CENTER_MS -
                          ((float)sample_y / DART_IMAGE_HEIGHT_PX) *
                          DART_VISION_ROLLING_SHUTTER_MS;
            eff_delay_ms = (eff_delay_f <= 0.0f)
                           ? 0U
                           : (uint32_t)(eff_delay_f + 0.5f);
            if (eff_delay_ms > DART_VISION_DELAY_MAX_MS)
                eff_delay_ms = DART_VISION_DELAY_MAX_MS;
            yaw_delayed = ins_valid
                          ? gyro_hist_get_delayed(gyro_yaw_hist_deg100,
                                                  sample_tick,
                                                  eff_delay_ms,
                                                  gyro_yaw_deg)
                          : 0.0f;
            pitch_delayed = ins_valid
                            ? gyro_hist_get_delayed(gyro_pitch_hist_deg100,
                                                    sample_tick,
                                                    eff_delay_ms,
                                                    gyro_pitch_down_deg)
                            : 0.0f;

            meas_yaw_deg = wrap_180(yaw_delayed + cam_yaw_deg);
            meas_pitch_deg = wrap_180(pitch_delayed + cam_pitch_deg);
            /* 双轴独立门限 + 单轴超时独立复位：防止边缘跳变连带拒收，同时杜绝另一轴续命导致永久锁死。 */
            yaw_in_gate = vision_inert_in_gate(&DartControl.vision_x_ekf,
                                               meas_yaw_deg);
            if (!yaw_in_gate &&
                DartControl.vision_x_ekf.initialized &&
                ((sample_tick - vision_x_last_update_ms) > DART_VISION_INERT_GATE_RESET_MS))
            {
                vision_ekf_reset(&DartControl.vision_x_ekf);
                yaw_in_gate = 1U;
            }
            pitch_in_gate = vision_inert_in_gate(&DartControl.vision_y_ekf,
                                                 meas_pitch_deg);
            if (!pitch_in_gate &&
                DartControl.vision_y_ekf.initialized &&
                ((sample_tick - vision_y_last_update_ms) > DART_VISION_INERT_GATE_RESET_MS))
            {
                vision_ekf_reset(&DartControl.vision_y_ekf);
                pitch_in_gate = 1U;
            }
            measurement_valid = (yaw_in_gate || pitch_in_gate) ? 1U : 0U;
            if (measurement_valid)
                vision_eff_delay_ms = eff_delay_ms;
        }
#endif

        if (measurement_valid)
        {
#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
            if (yaw_in_gate)
            {
                vision_inert_update(&DartControl.vision_x_ekf,
                                    meas_yaw_deg, sample_tick,
                                    &vision_x_init_ms);
                vision_x_last_update_ms = sample_tick;
            }
            if (pitch_in_gate)
            {
                vision_inert_update(&DartControl.vision_y_ekf,
                                    meas_pitch_deg, sample_tick,
                                    &vision_y_init_ms);
                vision_y_last_update_ms = sample_tick;
            }
#else
            frame_dt_ms = sample_tick -
                          DartControl.telemetry.vision.last_target_ms;
            rate_valid =
                (previous_recognized &&
                 DartControl.vision_x_ekf.initialized &&
                 DartControl.vision_y_ekf.initialized &&
                 (frame_dt_ms >= DART_VISION_RATE_MIN_DT_MS) &&
                 (frame_dt_ms <= DART_VISION_RATE_MAX_DT_MS)) ? 1U : 0U;

            inv_frame_dt = 0.0f;
            rate_alpha = 1.0f;
            if (rate_valid)
            {
                frame_dt_s = (float)frame_dt_ms * 0.001f;
                inv_frame_dt = 1.0f / frame_dt_s;
                rate_alpha = frame_dt_s /
                             (DART_VISION_RATE_LPF_RC_S + frame_dt_s);
            }

            measured_x_angle = atanf(((float)sample_x - center_x) / focal_x);
            measured_y_angle = atanf(((float)sample_y - center_y) / focal_y);
            vision_raw_rate_update(&DartControl.vision_x_ekf,
                                   measured_x_angle,
                                   inv_frame_dt, rate_alpha, rate_valid);
            vision_raw_rate_update(&DartControl.vision_y_ekf,
                                   measured_y_angle,
                                   inv_frame_dt, rate_alpha, rate_valid);
#endif
            DartControl.telemetry.vision.recognized = 1U;
            DartControl.telemetry.vision.lost_frames = 0U;
#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
            if (yaw_in_gate)
                DartControl.telemetry.vision.raw_x = sample_x;
            if (pitch_in_gate)
                DartControl.telemetry.vision.raw_y = sample_y;
#else
            DartControl.telemetry.vision.raw_x = sample_x;
            DartControl.telemetry.vision.raw_y = sample_y;
#endif
            DartControl.telemetry.vision.last_target_ms = sample_tick;
        }
        else
        {
            DartControl.telemetry.vision.lost_frame_count++;
            if (DartControl.telemetry.vision.lost_frames < 255U)
                DartControl.telemetry.vision.lost_frames++;
#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_RAW_RATE
            DartControl.vision_x_ekf.rate *= DART_VISION_RATE_LOST_DECAY;
            DartControl.vision_y_ekf.rate *= DART_VISION_RATE_LOST_DECAY;
            if (fabsf(DartControl.vision_x_ekf.rate) <
                (DART_VISION_RATE_LOST_FLOOR_DEG_S * DART_DEG_TO_RAD))
                DartControl.vision_x_ekf.rate = 0.0f;
            if (fabsf(DartControl.vision_y_ekf.rate) <
                (DART_VISION_RATE_LOST_FLOOR_DEG_S * DART_DEG_TO_RAD))
                DartControl.vision_y_ekf.rate = 0.0f;
#endif
        }
    }

    DartControl.telemetry.vision.link_valid =
        ((DartControl.telemetry.vision.frame_count != 0U) &&
         ((now_ms - DartControl.telemetry.vision.last_frame_ms) <=
          DART_VISION_LINK_TIMEOUT_MS)) ? 1U : 0U;

    if (DartControl.vision_x_ekf.initialized &&
        DartControl.vision_y_ekf.initialized)
    {
#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
        /* 方案 A 双轴：惯性视线角前推至当前时刻并减去实时陀螺积分角，得零转动滞后相对视线角 */
        {
            float delay_s = (float)vision_eff_delay_ms * 0.001f;
            float lam_yaw_now = wrap_180(
                DartControl.vision_x_ekf.angle +
                DartControl.vision_x_ekf.rate * delay_s);
            float lam_pitch_now = wrap_180(
                DartControl.vision_y_ekf.angle +
                DartControl.vision_y_ekf.rate * delay_s);

            DartControl.telemetry.vision.los_yaw_deg =
                wrap_180(lam_yaw_now - (ins_valid ? gyro_yaw_deg : 0.0f));
            DartControl.telemetry.vision.los_pitch_deg =
                wrap_180(lam_pitch_now - (ins_valid ? gyro_pitch_down_deg : 0.0f));
        }
#else
        DartControl.telemetry.vision.los_yaw_deg =
            DART_CAMERA_YAW_SIGN * DartControl.vision_x_ekf.angle * DART_RAD_TO_DEG +
            DART_CAMERA_YAW_BIAS_DEG;
        DartControl.telemetry.vision.los_pitch_deg =
            DART_CAMERA_PITCH_SIGN * DartControl.vision_y_ekf.angle * DART_RAD_TO_DEG +
            DART_CAMERA_PITCH_BIAS_DEG;
#endif

        DartControl.telemetry.vision.valid =
            (DartControl.telemetry.vision.link_valid &&
             ((now_ms - DartControl.telemetry.vision.last_target_ms) <=
              DART_TARGET_LOST_HOLD_MS)) ? 1U : 0U;

        if ((now_ms - DartControl.telemetry.vision.last_target_ms) >
            DART_TARGET_REACQUIRE_RESET_MS)
        {
            vision_ekf_reset(&DartControl.vision_x_ekf);
            vision_ekf_reset(&DartControl.vision_y_ekf);
#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
            vision_eff_delay_ms = DART_VISION_DELAY_MS;
#endif
            DartControl.telemetry.vision.valid = 0U;
        }
    }
    else
    {
        DartControl.telemetry.vision.valid = 0U;
    }

    DartControl.vision_link_error =
        (((now_ms - DartControl.control_start_ms) > DART_VISION_STARTUP_GRACE_MS) &&
         !DartControl.telemetry.vision.link_valid) ? 1U : 0U;
    DartControl.telemetry.state = control_get_state();
}

/* 相机平面惯性视线偏航角速率（度/秒，左转为正）。 */
static float vision_inertial_yaw_rate_dps(const INS_t *ins)
{
#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
    (void)ins;
    return DartControl.vision_x_ekf.rate;
#else
    return (DART_CAMERA_YAW_SIGN * DartControl.vision_x_ekf.rate +
            DART_INS_YAW_RATE_RAD_S(ins)) * DART_RAD_TO_DEG;
#endif
}

/* 相机平面惯性视线俯仰角速率（度/秒，低头/目标下移为正）。 */
static float vision_inertial_pitch_rate_dps(const INS_t *ins)
{
#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
    (void)ins;
    return DartControl.vision_y_ekf.rate;
#else
    return DART_CAMERA_PITCH_SIGN *
           (DartControl.vision_y_ekf.rate -
            DART_INS_PITCH_RATE_RAD_S(ins)) * DART_RAD_TO_DEG;
#endif
}

/**
 * @brief 捕获起飞瞬间的姿态（偏航、横滚和俯仰），用于上升段稳定
 * @param ins 惯性导航数据
 *
 * 对多次采样的偏航角做圆均值，横滚角和俯仰角做算术平均。
 */
static void capture_launch_attitude(const INS_t *ins)
{
    float yaw_rad;

    if (DartControl.attitude_sample_count >= DART_LAUNCH_ATTITUDE_SAMPLE_COUNT)
        return;

    yaw_rad = ins->Yaw * DART_DEG_TO_RAD;
    DartControl.yaw_sin_sum += sinf(yaw_rad);
    DartControl.yaw_cos_sum += cosf(yaw_rad);
    DartControl.roll_sum += DART_INS_ROLL_DEG(ins);
    DartControl.pitch_sum += DART_INS_PITCH_DEG(ins);
    DartControl.attitude_sample_count++;

    if (DartControl.attitude_sample_count == DART_LAUNCH_ATTITUDE_SAMPLE_COUNT)
    {
        /* 圆均值计算平均偏航角 */
        DartControl.telemetry.launch_yaw_deg =
            atan2f(DartControl.yaw_sin_sum, DartControl.yaw_cos_sum) * DART_RAD_TO_DEG;
        DartControl.telemetry.launch_roll_deg =
            DartControl.roll_sum / (float)DART_LAUNCH_ATTITUDE_SAMPLE_COUNT;
        DartControl.telemetry.launch_pitch_deg =
            DartControl.pitch_sum / (float)DART_LAUNCH_ATTITUDE_SAMPLE_COUNT;
    }
}

static float calculate_yaw_hold(const INS_t *ins)
{
    float error = wrap_180(DartControl.telemetry.launch_yaw_deg - ins->Yaw);
    return calculate_axis_pid(&DartControl.yaw_pid, error,
                              DART_INS_YAW_RATE_RAD_S(ins));
}

/*
 * @brief 记录「目标最居中」时的机体航向
 * @param ins 惯性导航数据
 *
 * 判据只有一条：|视线偏航角| 变小，说明目标更靠近画面中心，此时把当前 yaw 记下来。
 * 全程只读 ins->Yaw，不参与视线角的加减，所以不存在符号歧义。
 * 目标丢失后本函数不再被更新，最佳航向自然冻结。
 */
static void update_yaw_best_lock(const INS_t *ins)
{
#if DART_YAW_BEST_TRACK_ENABLE
    float los_abs;

    if (!DartControl.telemetry.vision.valid ||
        !DartControl.telemetry.vision.recognized)
    {
        DartControl.yaw_best_streak = 0U;
        return;
    }

    los_abs = fabsf(DartControl.telemetry.vision.los_yaw_deg);

    /* 首帧无条件记录，给后续比较一个基准。 */
    if (!DartControl.yaw_best_valid)
    {
        DartControl.yaw_best_deg = ins->Yaw;
        DartControl.yaw_best_los_deg = los_abs;
        DartControl.yaw_best_valid = 1U;
        DartControl.yaw_best_streak = 0U;
        return;
    }

    /* 连续两帧都比历史最优更小才更新：单帧识别跳变可能让 |los| 假性变小，
       连续两帧同时被骗的概率低得多。任何一帧不满足就重新计数。 */
    if (los_abs < (DartControl.yaw_best_los_deg - DART_YAW_BEST_MARGIN_DEG))
    {
        DartControl.yaw_best_streak++;
        if (DartControl.yaw_best_streak >= DART_YAW_BEST_CONFIRM_FRAMES)
        {
            DartControl.yaw_best_deg = ins->Yaw;
            DartControl.yaw_best_los_deg = los_abs;
            DartControl.yaw_best_streak = 0U;
        }
    }
    else
    {
        DartControl.yaw_best_streak = 0U;
    }
#else
    (void)ins;
#endif
}

/*
 * @brief 脱锁后的 yaw 输出
 * @param ins 惯性导航数据
 * @return yaw 舵机输出（微秒）
 *
 * 优先朝「目标最居中时的航向」闭环；从未识别到目标则回发射航向。
 * 与视觉分支用同一个 PID 和符号，保证脱锁瞬间输出连续、不跳变。
 */
static float yaw_unlock_output(const INS_t *ins)
{
#if DART_YAW_ABS_LOCK_ENABLE
    if (DartControl.yaw_best_valid)
    {
        float error = wrap_180(DartControl.yaw_best_deg - ins->Yaw);
        return calculate_axis_pid(&DartControl.yaw_vision_pid, error,
                                  DART_INS_YAW_RATE_RAD_S(ins));
    }
#endif
    if (descent_unlock_yaw_valid)
    {
        float error = wrap_180(descent_unlock_yaw_deg - ins->Yaw);
        return calculate_axis_pid(&DartControl.yaw_pid, error,
                                  DART_INS_YAW_RATE_RAD_S(ins));
    }
    return calculate_yaw_hold(ins);
}

/*
 * @brief 遥测上报的 yaw 目标角
 * @return 记录过最佳航向/脱锁瞬间航向则报该角，否则报发射航向
 *
 * 脱锁后这个值不再等于发射航向，上位机能直接看出「目标指向哪里」。
 */
static float yaw_abs_output_deg(void)
{
#if DART_YAW_ABS_LOCK_ENABLE
    if (DartControl.yaw_best_valid)
        return DartControl.yaw_best_deg;
#endif
    if (descent_unlock_yaw_valid)
        return descent_unlock_yaw_deg;
    return DartControl.telemetry.launch_yaw_deg;
}

/* 横滚参考角：固定为 DART_ROLL_HOLD_DEG（0°），即机翼水平。
   原来在未启用补偿时保持起飞横滚角，会把发射架的初始倾斜带入整段飞行。 */
static float roll_reference_deg(void)
{
    return DART_ROLL_HOLD_DEG;
}

static float calculate_roll_hold(const INS_t *ins)
{
    float error = wrap_180(roll_reference_deg() - DART_INS_ROLL_DEG(ins));
    return calculate_axis_pid(&DartControl.roll_pid, error,
                              DART_INS_ROLL_RATE_RAD_S(ins));
}

/* 前视追踪指令：视线角 + 前视时间 × 惯性系视线角速率。
   前视项单独限幅并设速率死区，避免静止目标下把图像噪声放大成指令抖动。 */
static float lead_pursuit_command(float los_deg, float los_rate_deg_s)
{
    float lead_deg = 0.0f;

    if (fabsf(los_rate_deg_s) > DART_LEAD_RATE_DEADBAND_DEG_S)
        lead_deg = DART_LEAD_TIME_S * los_rate_deg_s;

    lead_deg = constrain_float(lead_deg,
                               -DART_LEAD_MAX_DEG,
                               DART_LEAD_MAX_DEG);

    return constrain_float(los_deg + lead_deg,
                           -DART_LEAD_COMMAND_LIMIT_DEG,
                           DART_LEAD_COMMAND_LIMIT_DEG);
}

/* 上升段视觉 yaw 指令：视线角 + 前视修正，再按横滚投影到机体 yaw 轴。
   与下降段 yaw 引导使用同一套视觉量，但只取 yaw 分量，不参与 pitch。 */
static float vision_yaw_command(const INS_t *ins)
{
    float camera_yaw_rate;
    float camera_yaw_command;
    float roll_rad;

    camera_yaw_rate = vision_inertial_yaw_rate_dps(ins);
    camera_yaw_rate = constrain_float(camera_yaw_rate,
                                      -DART_LOS_RATE_LIMIT_DEG_S,
                                      DART_LOS_RATE_LIMIT_DEG_S);

    camera_yaw_command = lead_pursuit_command(
        DartControl.telemetry.vision.los_yaw_deg, camera_yaw_rate);

    roll_rad = DART_INS_ROLL_DEG(ins) * DART_DEG_TO_RAD;
    camera_yaw_command = cosf(roll_rad) * camera_yaw_command;

    return constrain_float(camera_yaw_command,
                           -DART_LEAD_COMMAND_LIMIT_DEG,
                           DART_LEAD_COMMAND_LIMIT_DEG);
}

/* 上升段姿态控制：
   - yaw：默认自稳保持起飞航向；
   - pitch：按 DART_ASCENT_PITCH_MODE 执行 HOLD / LIFT_PID（阶段1 固定抬升 + 阶段2 速率串级）/ LIFT_BANG；
   - roll：按 DART_ROLL_HOLD_DEG（0 度）PID 自稳水平（或可选初始补偿）。 */
static void run_ascent_stabilization(const INS_t *ins)
{
    float pitch_deg = DART_INS_PITCH_DEG(ins);
    float pitch_output = 0.0f;
    float output_pitch_deg = 0.0f;
    float yaw_command_deg;

    /* 上升段 yaw：识别到目标时只由视觉控制 yaw；脱锁后回到起飞 yaw 自稳。 */
    if ((DART_MODE != DART_MODE_PITCH) && DartControl.telemetry.vision.valid)
    {
        if (!DartControl.ascent_vision_yaw_active)
        {
            DartControl.ascent_vision_yaw_active = 1U;
            reset_pid(&DartControl.yaw_vision_pid);
        }

        yaw_command_deg = vision_yaw_command(ins);
        DartControl.telemetry.yaw_output_us =
            calculate_axis_pid(&DartControl.yaw_vision_pid, yaw_command_deg,
                               DART_INS_YAW_RATE_RAD_S(ins));
        /* 等效目标 yaw = 当前 yaw + 视觉修正角。 */
        DartControl.telemetry.output_yaw_deg = ins->Yaw + yaw_command_deg;
    }
    else
    {
        if (DartControl.ascent_vision_yaw_active)
        {
            DartControl.ascent_vision_yaw_active = 0U;
            reset_pid(&DartControl.yaw_vision_pid);
        }

        DartControl.telemetry.yaw_output_us = calculate_yaw_hold(ins);
        DartControl.telemetry.output_yaw_deg = DartControl.telemetry.launch_yaw_deg;
    }

    /* ---------- pitch：三种策略，由 DART_ASCENT_PITCH_MODE 选择 ---------- */
#if DART_ASCENT_PITCH_MODE == DART_PITCH_MODE_HOLD
    /* 策略 0：不补偿也不自稳，不调用 PID，pitch 输出恒为 0。 */
    (void)pitch_deg;
    pitch_output = 0.0f;
    output_pitch_deg = 0.0f;
#else
    if (!DartControl.ascent_pitch_done)
    {
        if (pitch_deg < DART_ASCENT_PITCH_TARGET_DEG)
            DartControl.ascent_pitch_below_target = 1U;

        if (!DartControl.ascent_pitch_below_target)
        {
            /* 阶段1：尚未低头，固定抬升抵消发射低头。 */
            pitch_output = DART_ASCENT_PITCH_LIFT_US;
            output_pitch_deg = DART_ASCENT_PITCH_TARGET_DEG;
        }
#if DART_ASCENT_PITCH_MODE == DART_PITCH_MODE_LIFT_PID
        else if (DartControl.ascent_pitch_below_stop &&
                 pitch_deg >= DART_ASCENT_PITCH_STOP_DEG)
        {
            /* 策略 1：阶段2 已把机头从下方抬回停止角，补偿完成并锁存。
               必须额外要求「阶段2 曾经低于停止角」。否则发射后低头穿过
               停止角到目标角之间的区间时，会在同一周期直接锁存，阶段2
               一次都不执行——11.14 的 00005~00014 就是这个现象：目标角
               从 23 改成 30 之后阶段2 帧数为 0，整个上升段俯仰通道恒 0。 */
            DartControl.ascent_pitch_done = 1U;
            reset_pid(&DartControl.pitch_pid);
        }
        else
        {
            /* 策略 1（LIFT_PID）：角度 + 速率串级，误差取 actual - cmd（抬头为正） */
            float rate_cmd;
            float rate_now;
            float rate_err;

            /* 先记录「已进入停止角以下」，阶段2 抬回 23 度后据此判定完成。 */
            if (pitch_deg < DART_ASCENT_PITCH_STOP_DEG)
                DartControl.ascent_pitch_below_stop = 1U;

            rate_cmd = DART_ASCENT_PITCH_RATE_GAIN *
                       (pitch_deg - DART_ASCENT_PITCH_STOP_DEG);
            rate_cmd = constrain_float(rate_cmd,
                                       -DART_ASCENT_PITCH_MAX_RATE,
                                       DART_ASCENT_PITCH_MAX_RATE);
            rate_now = -DART_INS_PITCH_RATE_RAD_S(ins) * DART_RAD_TO_DEG;
            rate_err = rate_now - rate_cmd;
            pitch_output = DART_ASCENT_PITCH_RATE_KD * rate_err;
            output_pitch_deg = DART_ASCENT_PITCH_STOP_DEG;
        }
#else
        else if (pitch_deg >= DART_ASCENT_PITCH_STOP_DEG)
        {
            /* 策略 2：抬头到停止角，补偿完成并锁存，此后不再输出 pitch。 */
            DartControl.ascent_pitch_done = 1U;
        }
        else
        {
            /* 策略 2：固定抬头，全程开环，不调用 PID。 */
            pitch_output = DART_ASCENT_PITCH_PULL_US;
            output_pitch_deg = DART_ASCENT_PITCH_STOP_DEG;
        }
#endif
    }
#endif
    DartControl.telemetry.pitch_output_us = pitch_output;

    /* ---------- roll：启用补偿则先固定抬升再闭环，未启用则自稳 ---------- */
    if (DART_ASCENT_ROLL_COMPENSATION_ENABLE && !DartControl.ascent_roll_done)
    {
        float roll_deg = DART_INS_ROLL_DEG(ins);

        if (roll_deg < DART_ASCENT_ROLL_TARGET_DEG)
            DartControl.ascent_roll_below_target = 1U;
        else if (DartControl.ascent_roll_below_target)
        {
            /* 从下方回到目标角：固定抬升阶段结束，交回 PID 闭环保持目标角。 */
            DartControl.ascent_roll_done = 1U;
            reset_pid(&DartControl.roll_pid);
        }

        if (!DartControl.ascent_roll_below_target)
            DartControl.telemetry.roll_output_us = DART_ASCENT_ROLL_LIFT_US;
        else
            DartControl.telemetry.roll_output_us = calculate_roll_hold(ins);
    }
    else
    {
        DartControl.telemetry.roll_output_us = calculate_roll_hold(ins);
    }

    /* ---------- 回传当前控制目标角（yaw 已在上方按视觉/自稳赋值） ---------- */
    DartControl.telemetry.output_pitch_deg = output_pitch_deg;
    DartControl.telemetry.output_roll_deg = roll_reference_deg();
    DartControl.telemetry.output_valid = 1U;

    /* ---------- 混控输出 ---------- */
    write_servo_outputs(DartControl.telemetry.pitch_output_us,
                        DartControl.telemetry.yaw_output_us,
                        DartControl.telemetry.roll_output_us);
}

/**
 * @brief 下降段引导：横滚水平自稳 + 俯仰速率环 + 偏航 PN/PID/AOA 制导
 */
/* yaw 制导遥测调试量（控制任务写、遥测任务读；32 位对齐原子存取） */
static float dbg_a_cmd;
static float dbg_pn_omega;

static void run_descent_guidance(const INS_t *ins)
{
    float camera_yaw_rate;
    float camera_pitch_rate;
    float camera_yaw_command;
    float camera_pitch_command;
    float roll_rad;
    float cos_roll;
    float sin_roll;
    float yaw_command;
    float pitch_command;
    float pn_omega_yaw;
    float yaw_rate_now;
    float yaw_u;
#if (DART_DESCENT_LOCK_LAST_VISUAL_COMMAND_ENABLE && !DART_DESCENT_GLIDE_ENABLE)
    uint32_t target_age_ms;
#endif

    /* 每周期更新最佳航向；目标丢失后自然冻结，供脱锁后保持。 */
    update_yaw_best_lock(ins);

    /* 下降段 roll 保持参考角（默认 0 度水平）。 */
    DartControl.telemetry.roll_output_us = calculate_roll_hold(ins);
    DartControl.telemetry.output_roll_deg = roll_reference_deg();
    DartControl.telemetry.output_valid = 1U;

#if DART_DESCENT_LOCK_LAST_VISUAL_COMMAND_ENABLE
    /* 连续丢帧达到阈值即脱锁，不再等 vision.valid 的 120 ms 超时；
       链路中断（收不到帧，计数不再增加）仍由 !valid 兜底。 */
    if (!DartControl.telemetry.vision.valid ||
        (DartControl.telemetry.vision.lost_frames >=
         DART_DESCENT_UNLOCK_LOST_FRAMES))
#else
    /* 关闭锁存时，收到明确的无目标帧就立即退出视觉引导；
       原有超时逻辑仍可兜底串口帧丢失。 */
    if (!DartControl.telemetry.vision.valid ||
        !DartControl.telemetry.vision.recognized)
#endif
    {
        pn_omega_lpf = 0.0f;   /* 无目标：清零低通历史 */
        if (DartControl.descent_vision_active)
        {
            /* 视觉追踪后脱锁（常见于末端近距目标出视野或横向早脱框）：
               1) 航向带制动提前量锁存并继承配平，抑制高速转弯脱锁后 yaw_pid 猛拉回头；
               2) 俯仰锁存脱锁瞬间姿态（限幅 [-31, -15]），避免末段从抬头满舵突切滑翔栽地。 */
            float unlock_gz_dps = DART_INS_YAW_RATE_RAD_S(ins) * DART_RAD_TO_DEG;
            float yaw_lead_deg = constrain_float(
                DART_DESCENT_UNLOCK_YAW_LEAD_S * unlock_gz_dps,
                -DART_DESCENT_UNLOCK_YAW_LEAD_MAX_DEG,
                DART_DESCENT_UNLOCK_YAW_LEAD_MAX_DEG);

            DartControl.descent_vision_active = 0U;
            reset_pid(&DartControl.yaw_vision_pid);
            reset_pid(&DartControl.pitch_vision_pid);
            descent_unlock_yaw_deg = wrap_180(ins->Yaw + yaw_lead_deg);
            descent_unlock_yaw_valid = 1U;
            descent_unlock_pitch_deg = constrain_float(
                DART_INS_PITCH_DEG(ins),
                DART_DESCENT_UNLOCK_PITCH_MIN_DEG,
                DART_DESCENT_UNLOCK_PITCH_MAX_DEG);
            descent_unlock_pitch_valid = 1U;
            reset_pid(&DartControl.yaw_pid);
            DartControl.yaw_pid.Iout = yaw_pn_trim_ff;
        }
#if DART_DESCENT_GLIDE_ENABLE
        /* 无目标/链路中断：未见过目标时走基准滑翔角，已追踪脱锁则保持脱锁俯仰角。 */
        if (DART_MODE != DART_MODE_YAW)
        {
            float glide_target_pitch = descent_unlock_pitch_valid
                                       ? descent_unlock_pitch_deg
                                       : DART_GLIDE_PITCH_DEG;

            DartControl.telemetry.pitch_output_us =
                glide_pitch_output(ins, glide_target_pitch);
            DartControl.telemetry.output_pitch_deg = glide_target_pitch;
            DartControl.telemetry.target_pitch_deg = glide_target_pitch;
            DartControl.telemetry.yaw_output_us = yaw_unlock_output(ins);
            dbg_pn_omega = 0.0f;
            DartControl.telemetry.output_yaw_deg =
                yaw_abs_output_deg();
            write_servo_outputs(DartControl.telemetry.pitch_output_us,
                                DartControl.telemetry.yaw_output_us,
                                DartControl.telemetry.roll_output_us);
            return;
        }
#endif
/* 滑翔开启时，锁定逻辑被滑翔取代，不再编译 */
#if (DART_DESCENT_LOCK_LAST_VISUAL_COMMAND_ENABLE && !DART_DESCENT_GLIDE_ENABLE)
        target_age_ms = HAL_GetTick() -
                        DartControl.telemetry.vision.last_target_ms;
        if (DartControl.descent_target_seen &&
            (target_age_ms <= DART_TARGET_REACQUIRE_RESET_MS))
        {
            /* 可选锁存：保持最后一次相对视觉指令，
               但不超过视觉状态重捕获超时。 */
            DartControl.telemetry.yaw_output_us = 0.0f;
            if (DART_MODE != DART_MODE_PITCH)
                DartControl.telemetry.yaw_output_us =
                    calculate_axis_pid(&DartControl.yaw_vision_pid,
                                       DartControl.telemetry.target_yaw_deg,
                                       DART_INS_YAW_RATE_RAD_S(ins));
            DartControl.telemetry.pitch_output_us = 0.0f;
            if (DART_MODE != DART_MODE_YAW)
                DartControl.telemetry.pitch_output_us =
                    DART_DESCENT_PITCH_OUTPUT_SIGN *
                    calculate_axis_pid(&DartControl.pitch_vision_pid,
                                       DartControl.telemetry.target_pitch_deg,
                                       DART_INS_PITCH_RATE_RAD_S(ins));
            DartControl.telemetry.output_yaw_deg =
                DartControl.telemetry.target_yaw_deg;
            DartControl.telemetry.output_pitch_deg =
                DART_DESCENT_PITCH_OUTPUT_SIGN *
                DartControl.telemetry.target_pitch_deg;
            write_servo_outputs(DartControl.telemetry.pitch_output_us,
                                DartControl.telemetry.yaw_output_us,
                                DartControl.telemetry.roll_output_us);
            return;
        }
#endif
#if !DART_DESCENT_GLIDE_ENABLE

        if (DartControl.descent_vision_active)
        {
            DartControl.descent_vision_active = 0U;
            reset_pid(&DartControl.yaw_vision_pid);
            reset_pid(&DartControl.pitch_vision_pid);
        }

        if (DartControl.descent_target_seen)
            reset_pid(&DartControl.yaw_pid);
        DartControl.descent_target_seen = 0U;

        /* 锁存关闭或已超时：丢弃旧视觉指令，改为保持起飞偏航、俯仰回中。 */
        DartControl.telemetry.target_yaw_deg = 0.0f;
        DartControl.telemetry.target_pitch_deg = 0.0f;
        DartControl.telemetry.yaw_output_us = yaw_unlock_output(ins);
        DartControl.telemetry.output_yaw_deg = yaw_abs_output_deg();
        DartControl.telemetry.pitch_output_us = 0.0f;
        DartControl.telemetry.output_pitch_deg = 0.0f;
        write_servo_outputs(0.0f,
                            DartControl.telemetry.yaw_output_us,
                            DartControl.telemetry.roll_output_us);
        return;
#endif
    }

    if (!DartControl.descent_target_seen)
    {
        /* 首次进入下降段视觉：锁存上升段/滑翔自稳学到的气动偏航配平（限幅 +-80 us）。 */
        yaw_pn_trim_ff = constrain_float(DartControl.yaw_pid.Iout,
                                         -DART_PN_TRIM_FF_MAX_US,
                                         DART_PN_TRIM_FF_MAX_US);
    }
    if (!DartControl.descent_vision_active)
    {
        reset_pid(&DartControl.yaw_vision_pid);
        reset_pid(&DartControl.pitch_vision_pid);
        DartControl.descent_vision_active = 1U;
        descent_unlock_yaw_valid = 0U;
        descent_unlock_pitch_valid = 0U;
    }
    DartControl.descent_target_seen = 1U;

    /* 双轴惯性视线角速率（EKF 模式下两轴均由方案 A 机体陀螺积分延迟对齐） */
    camera_yaw_rate = vision_inertial_yaw_rate_dps(ins);
    camera_pitch_rate = vision_inertial_pitch_rate_dps(ins);
    roll_rad = DART_INS_ROLL_DEG(ins) * DART_DEG_TO_RAD;
    cos_roll = cosf(roll_rad);
    sin_roll = sinf(roll_rad);

    pn_omega_yaw = constrain_float(camera_yaw_rate,
                                   -DART_PN_RATE_MAX, DART_PN_RATE_MAX);
    {
        float rc = DART_PN_RATE_LPF_RC_S;
        float alpha = (rc > 0.0f)
                      ? ((DART_CONTROL_PERIOD_MS * 0.001f) /
                         (rc + (DART_CONTROL_PERIOD_MS * 0.001f)))
                      : 1.0f;

        pn_omega_lpf += alpha * (pn_omega_yaw - pn_omega_lpf);
        pn_omega_yaw = pn_omega_lpf;
    }

    /* 遥测在 roll 旋转前取样（相机平面口径，保持 eval_vis_rate.py 兼容） */
    dbg_pn_omega = pn_omega_yaw;

    /* 将双轴惯性视线角速率与纯视线角从相机平面旋转到机体轴 */
    {
        float rate_pitch_cam = constrain_float(camera_pitch_rate,
                                               -DART_PITCH_PN_RATE_MAX,
                                               DART_PITCH_PN_RATE_MAX);
        float omega_body_yaw = cos_roll * pn_omega_yaw + sin_roll * rate_pitch_cam;
        float omega_body_pitch = -sin_roll * pn_omega_yaw + cos_roll * rate_pitch_cam;
        float los_body_yaw = constrain_float(
            cos_roll * DartControl.telemetry.vision.los_yaw_deg +
            sin_roll * DartControl.telemetry.vision.los_pitch_deg,
            -DART_LEAD_COMMAND_LIMIT_DEG, DART_LEAD_COMMAND_LIMIT_DEG);
        float los_body_pitch = constrain_float(
            -sin_roll * DartControl.telemetry.vision.los_yaw_deg +
            cos_roll * DartControl.telemetry.vision.los_pitch_deg,
            -DART_PITCH_COMMAND_LIMIT_DEG, DART_PITCH_COMMAND_LIMIT_DEG);

        camera_yaw_rate = constrain_float(camera_yaw_rate,
                                          -DART_LOS_RATE_LIMIT_DEG_S,
                                          DART_LOS_RATE_LIMIT_DEG_S);
        camera_pitch_rate = constrain_float(camera_pitch_rate,
                                            -DART_LOS_RATE_LIMIT_DEG_S,
                                            DART_LOS_RATE_LIMIT_DEG_S);

        /* 前视追踪指令（供 yaw MODE 0/2、pitch 原方案及遥测输出使用） */
        camera_yaw_command = lead_pursuit_command(
            DartControl.telemetry.vision.los_yaw_deg, camera_yaw_rate);
        camera_pitch_command = lead_pursuit_command(
            DartControl.telemetry.vision.los_pitch_deg, camera_pitch_rate);

        yaw_command = constrain_float(
            cos_roll * camera_yaw_command + sin_roll * camera_pitch_command,
            -DART_LEAD_COMMAND_LIMIT_DEG, DART_LEAD_COMMAND_LIMIT_DEG);
        pitch_command = constrain_float(
            -sin_roll * camera_yaw_command + cos_roll * camera_pitch_command,
            -DART_PITCH_COMMAND_LIMIT_DEG, DART_PITCH_COMMAND_LIMIT_DEG);

        if (DART_MODE == DART_MODE_PITCH)
        {
            yaw_command = 0.0f;
            reset_pid(&DartControl.yaw_vision_pid);
        }
        else if (DART_MODE == DART_MODE_YAW)
        {
            pitch_command = 0.0f;
            reset_pid(&DartControl.pitch_vision_pid);
        }

        DartControl.telemetry.target_yaw_deg = yaw_command;
        DartControl.telemetry.target_pitch_deg = pitch_command;
        DartControl.telemetry.output_yaw_deg = yaw_command;
        DartControl.telemetry.output_pitch_deg =
            DART_DESCENT_PITCH_OUTPUT_SIGN * pitch_command;

        /* yaw 制导：0=角度 PID / 1=速率型 PN+纯视线角居中 / 2=PID+攻角增益 */
        yaw_rate_now = DART_INS_YAW_RATE_RAD_S(ins) * DART_RAD_TO_DEG;
        yaw_u = 0.0f;
        dbg_a_cmd = 0.0f;
        if (DART_MODE != DART_MODE_PITCH)
        {
#if (DART_YAW_PN_MODE == DART_YAW_PN_MODE_RATE)
            {
                float rate_cmd = DART_PN_SIGN * DART_PN_N * omega_body_yaw +
                                 DART_PN_K_LOS * los_body_yaw;
                rate_cmd = constrain_float(rate_cmd,
                                           -DART_PN_RATE_MAX, DART_PN_RATE_MAX);
                yaw_u = yaw_pn_trim_ff + DART_PN_K_RATE * (rate_cmd - yaw_rate_now);
                yaw_u = constrain_float(yaw_u,
                                        -DART_PN_OUT_MAX, DART_PN_OUT_MAX);
            }
#elif (DART_YAW_PN_MODE == DART_YAW_PN_MODE_AOA)
            {
                float aoa_deg = 0.0f;

                (void)yaw_rate_now;
                (void)omega_body_yaw;
                (void)los_body_yaw;
                if (DartControl.yaw_best_valid)
                {
                    float dpsi = wrap_180(DartControl.yaw_best_deg -
                                          DartControl.telemetry.launch_yaw_deg);
                    aoa_deg = dart_aoa_gain_of(dpsi) * dpsi;
                    aoa_deg = constrain_float(aoa_deg,
                                              -DART_YAW_AOA_MAX_DEG,
                                              DART_YAW_AOA_MAX_DEG);
                }
                {
                    float cmd = constrain_float(
                        yaw_command + aoa_deg,
                        -(DART_LEAD_COMMAND_LIMIT_DEG + DART_YAW_AOA_MAX_DEG),
                        (DART_LEAD_COMMAND_LIMIT_DEG + DART_YAW_AOA_MAX_DEG));
                    dbg_a_cmd = aoa_deg;
                    yaw_u = calculate_axis_pid(&DartControl.yaw_vision_pid, cmd,
                                               DART_INS_YAW_RATE_RAD_S(ins));
                }
            }
#else
            (void)yaw_rate_now;
            (void)omega_body_yaw;
            (void)los_body_yaw;
            yaw_u = calculate_axis_pid(&DartControl.yaw_vision_pid, yaw_command,
                                       DART_INS_YAW_RATE_RAD_S(ins));
#endif
        }
        DartControl.telemetry.yaw_output_us = yaw_u;

        /* pitch 制导：0=原速率环 / 1=Yaw 同款 PN+中心对齐（沿用不对称限幅 -125/+280 us） */
        DartControl.telemetry.pitch_output_us = 0.0f;
        if (DART_MODE != DART_MODE_YAW)
        {
#if (DART_PITCH_GUIDANCE_MODE == DART_PITCH_GUIDANCE_PN)
            float rate_cmd_p = DART_PITCH_PN_N * omega_body_pitch +
                               DART_PITCH_PN_K_LOS * los_body_pitch;
            float rate_now_p = -DART_INS_PITCH_RATE_RAD_S(ins) * DART_RAD_TO_DEG;

            /* 大俯冲角下压保护：低于 -42 度时禁止继续压低头，防 -55 度诱发横滚崩溃。 */
            if ((DART_INS_PITCH_DEG(ins) < DART_PITCH_PN_MAX_DIVE_DEG) &&
                (rate_cmd_p > 0.0f))
                rate_cmd_p = 0.0f;

            rate_cmd_p = constrain_float(rate_cmd_p,
                                         -DART_PITCH_PN_RATE_MAX,
                                         DART_PITCH_PN_RATE_MAX);
            DartControl.telemetry.pitch_output_us = constrain_float(
                DART_DESCENT_PITCH_OUTPUT_SIGN * DART_PITCH_PN_K_RATE *
                (rate_cmd_p - rate_now_p),
                -DART_GLIDE_MAX_OUTPUT_DOWN_US,
                DART_GLIDE_MAX_OUTPUT_UP_US);
#else
            (void)omega_body_pitch;
            (void)los_body_pitch;
            DartControl.telemetry.pitch_output_us =
                vision_pitch_output(ins,
                                    DART_INS_PITCH_DEG(ins) - pitch_command);
#endif
        }
    }
    write_servo_outputs(DartControl.telemetry.pitch_output_us,
                        DartControl.telemetry.yaw_output_us,
                        DartControl.telemetry.roll_output_us);
}

/* 调试模式引导：与下降段同一套前视追踪，只计算指令，不驱动舵机。 */
static void run_debug_guidance(const INS_t *ins)
{
    float camera_yaw_rate = 0.0f;
    float camera_pitch_rate = 0.0f;
    float camera_yaw_command = 0.0f;
    float camera_pitch_command = 0.0f;
    float roll_rad;
    float cos_roll;
    float sin_roll;
    float yaw_command;
    float pitch_command;

    if (DartControl.telemetry.vision.valid)
    {
        camera_yaw_rate = vision_inertial_yaw_rate_dps(ins);
        camera_pitch_rate = vision_inertial_pitch_rate_dps(ins);
        camera_yaw_rate = constrain_float(camera_yaw_rate,
                                          -DART_LOS_RATE_LIMIT_DEG_S,
                                          DART_LOS_RATE_LIMIT_DEG_S);
        camera_pitch_rate = constrain_float(camera_pitch_rate,
                                            -DART_LOS_RATE_LIMIT_DEG_S,
                                            DART_LOS_RATE_LIMIT_DEG_S);

        camera_yaw_command = lead_pursuit_command(
            DartControl.telemetry.vision.los_yaw_deg, camera_yaw_rate);
        camera_pitch_command = lead_pursuit_command(
            DartControl.telemetry.vision.los_pitch_deg, camera_pitch_rate);
    }

    roll_rad = DART_INS_ROLL_DEG(ins) * DART_DEG_TO_RAD;
    cos_roll = cosf(roll_rad);
    sin_roll = sinf(roll_rad);
    yaw_command = cos_roll * camera_yaw_command + sin_roll * camera_pitch_command;
    pitch_command = -sin_roll * camera_yaw_command + cos_roll * camera_pitch_command;
    yaw_command = constrain_float(yaw_command,
                                  -DART_LEAD_COMMAND_LIMIT_DEG,
                                  DART_LEAD_COMMAND_LIMIT_DEG);
    /* pitch 用更紧的限幅：俯仰指令要乘速率增益变成低头速率，
       15 度会要求 75 度/秒，超过舵面稳定能力；yaw 仍用 15 度。 */
    pitch_command = constrain_float(pitch_command,
                                    -DART_PITCH_COMMAND_LIMIT_DEG,
                                    DART_PITCH_COMMAND_LIMIT_DEG);

    DartControl.telemetry.target_yaw_deg = yaw_command;
    DartControl.telemetry.target_pitch_deg = pitch_command;
    DartControl.telemetry.output_yaw_deg = yaw_command;
    DartControl.telemetry.output_pitch_deg =
        DART_DESCENT_PITCH_OUTPUT_SIGN * pitch_command;
    DartControl.telemetry.output_roll_deg = DART_INS_ROLL_DEG(ins);
    DartControl.telemetry.output_valid = 1U;
    DartControl.telemetry.roll_output_us = 0.0f;

    if (DartControl.telemetry.vision.valid)
    {
        DartControl.telemetry.yaw_output_us =
            calculate_axis_pid(&DartControl.yaw_vision_pid, yaw_command,
                               DART_INS_YAW_RATE_RAD_S(ins));
        DartControl.telemetry.pitch_output_us =
            DART_DESCENT_PITCH_OUTPUT_SIGN *
            calculate_axis_pid(&DartControl.pitch_vision_pid, pitch_command,
                               DART_INS_PITCH_RATE_RAD_S(ins));
    }
    else
    {
        DartControl.telemetry.yaw_output_us = 0.0f;
        DartControl.telemetry.pitch_output_us = 0.0f;
        reset_pid(&DartControl.yaw_vision_pid);
        reset_pid(&DartControl.pitch_vision_pid);
    }

    write_servo_outputs(DartControl.telemetry.pitch_output_us,
                        DartControl.telemetry.yaw_output_us,
                        DartControl.telemetry.roll_output_us);
}

/**
 * @brief 计算 CRC8 校验值
 * @param data 数据指针
 * @param length 数据长度
 * @return CRC8 结果
 */
static uint8_t vision_crc8(const uint8_t *data, uint8_t length)
{
    uint8_t crc = DART_VISION_CRC8_INIT;
    uint8_t byte_index;
    uint8_t bit_index;

    for (byte_index = 0U; byte_index < length; byte_index++)
    {
        crc ^= data[byte_index];
        for (bit_index = 0U; bit_index < 8U; bit_index++)
        {
            if (crc & 0x01U)
                crc = (uint8_t)((crc >> 1U) ^ DART_VISION_CRC8_POLY);
            else
                crc >>= 1U;
        }
    }
    return crc;
}

/**
 * @brief 向 OpenMV 发送 49 字节姿态遥测帧（格式见 ctl_task.h DART_ATT_*）
 *        握手完成且 IMU 就绪后由低优先级任务以 50 Hz 调用。
 */
void attitude_telemetry_send(void)
{
    const INS_t *ins;
    float pitch_deg;
    float yaw_deg;
    float roll_deg;
    float gyro_x_deg;
    float gyro_y_deg;
    float gyro_z_deg;
    float output_pitch_deg;
    float output_yaw_deg;
    float output_roll_deg;
    int16_t pitch_raw;
    int16_t yaw_raw;
    int16_t roll_raw;
    int16_t gyro_x_raw;
    int16_t gyro_y_raw;
    int16_t gyro_z_raw;
    int16_t output_pitch_raw;
    int16_t output_yaw_raw;
    int16_t output_roll_raw;
    int16_t los_yaw_raw;
    int16_t los_pitch_raw;
    int16_t servo_raw[4];
    int16_t a_meas_raw;
    int16_t a_cmd_raw;
    int16_t pn_omega_raw;
    int16_t vis_rate_raw;
    int16_t vis_x_raw;
    int16_t vis_y_raw;
    float a_meas_snap;
    float a_cmd_snap;
    float pn_omega_snap;
    float vis_rate_snap;
    float los_yaw_snap;
    float los_pitch_snap;
#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
    float gyro_yaw_snap;
    float gyro_pitch_snap;
#endif
    float los_yaw_deg_out;
    float los_pitch_deg_out;
    uint8_t dbg_flags;
    uint8_t i;
    uint8_t output_valid;
    uint32_t primask;
    static uint8_t tx_frame[DART_ATT_FRAME_LEN];

    /* 握手成功后开始发送姿态遥测；IMU 未就绪时不发。 */
    if (!DartControl.attitude_tx_armed)
        return;
    if (!DartControl.imu_ready)
        return;
    /* HAL_UART_Transmit_IT 在发送完成前一直使用这块静态缓冲。 */
    if (huart1.gState != HAL_UART_STATE_READY)
        return;

    ins = get_gyro_data_Point();
    primask = __get_PRIMASK();
    __disable_irq();
    pitch_deg = DART_INS_PITCH_DEG(ins);
#if DART_YAW_CALIB_ENABLE
    yaw_deg = yaw_with_bias_compensation(ins->Yaw, HAL_GetTick());
#else
    yaw_deg = ins->Yaw;
#endif
    roll_deg = DART_INS_ROLL_DEG(ins);
    gyro_x_deg = ins->Gyro[0] * DART_RAD_TO_DEG;
    gyro_y_deg = ins->Gyro[1] * DART_RAD_TO_DEG;
    gyro_z_deg = ins->Gyro[2] * DART_RAD_TO_DEG;
    output_pitch_deg = DartControl.telemetry.output_pitch_deg;
    output_yaw_deg = DartControl.telemetry.output_yaw_deg;
    output_roll_deg = DartControl.telemetry.output_roll_deg;
    output_valid = DartControl.telemetry.output_valid;
    /* 遥测槽映射：A_MEAS -> dpsi，PN_OMEGA -> 攻角偏置，A_CMD -> dbg_a_cmd，VIS_RATE -> 惯性视线率 */
    a_meas_snap = 0.0f;
    pn_omega_snap = 0.0f;
    if (DartControl.yaw_best_valid)
    {
        a_meas_snap = wrap_180(DartControl.yaw_best_deg -
                               DartControl.telemetry.launch_yaw_deg);
        pn_omega_snap = constrain_float(dart_aoa_gain_of(a_meas_snap) * a_meas_snap,
                                        -DART_YAW_AOA_MAX_DEG,
                                        DART_YAW_AOA_MAX_DEG);
    }
    a_cmd_snap = dbg_a_cmd;
    vis_rate_snap = dbg_pn_omega;   /* 惯性视线角速率，度/秒 */
    los_yaw_snap = DartControl.telemetry.vision.los_yaw_deg;
    los_pitch_snap = DartControl.telemetry.vision.los_pitch_deg;
#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
    gyro_yaw_snap = gyro_yaw_int_deg;
    gyro_pitch_snap = gyro_pitch_down_int_deg;
#endif
    if (primask == 0U)
        __enable_irq();

    /* LOS 增量：相对上电 1 s 参考角；EKF 模式用机体陀螺积分角保持与方案 A 同口径，
       俯仰统一取抬头为正（消除欧拉 1/cos(pitch) 漂移及原俯仰符号叠加错误）。 */
    if (debug_ref_valid)
    {
#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
        los_yaw_deg_out = wrap_180(gyro_yaw_snap - debug_ref_gyro_yaw_deg) +
                          los_yaw_snap;
        los_pitch_deg_out = -(wrap_180(gyro_pitch_snap - debug_ref_gyro_pitch_deg) +
                              los_pitch_snap);
#else
        los_yaw_deg_out = wrap_180(yaw_deg - debug_ref_yaw_deg) +
                          los_yaw_snap;
        los_pitch_deg_out = (pitch_deg - debug_ref_pitch_deg) -
                            los_pitch_snap;
#endif
        dbg_flags = DART_DBG_FLAG_REF_VALID;
    }
    else
    {
        los_yaw_deg_out = 0.0f;
        los_pitch_deg_out = 0.0f;
        dbg_flags = 0U;
    }

    pitch_raw = (int16_t)(pitch_deg * DART_ATT_ANGLE_SCALE);
    yaw_raw = (int16_t)(yaw_deg * DART_ATT_ANGLE_SCALE);
    roll_raw = (int16_t)(roll_deg * DART_ATT_ANGLE_SCALE);
    gyro_x_raw = (int16_t)(gyro_x_deg * DART_ATT_GYRO_SCALE);
    gyro_y_raw = (int16_t)(gyro_y_deg * DART_ATT_GYRO_SCALE);
    gyro_z_raw = (int16_t)(gyro_z_deg * DART_ATT_GYRO_SCALE);
    output_pitch_raw = (int16_t)(output_pitch_deg * DART_ATT_ANGLE_SCALE);
    output_yaw_raw = (int16_t)(output_yaw_deg * DART_ATT_ANGLE_SCALE);
    output_roll_raw = (int16_t)(output_roll_deg * DART_ATT_ANGLE_SCALE);
    los_yaw_raw = (int16_t)(los_yaw_deg_out * DART_ATT_LOS_SCALE);
    los_pitch_raw = (int16_t)(los_pitch_deg_out * DART_ATT_LOS_SCALE);
    for (i = 0U; i < 4U; i++)
        servo_raw[i] = (int16_t)((DartControl.telemetry.servo_us[i] -
                                  (float)DART_SERVO_CENTER_US) *
                                 DART_ATT_SERVO_DEG_PER_US *
                                 DART_ATT_SERVO_SCALE);

    tx_frame[DART_ATT_SOF_INDEX] = DART_ATT_SOF;
    tx_frame[DART_ATT_GYRO_X_H_INDEX] = (uint8_t)((uint16_t)gyro_x_raw >> 8U);
    tx_frame[DART_ATT_GYRO_X_L_INDEX] = (uint8_t)gyro_x_raw;
    tx_frame[DART_ATT_GYRO_Y_H_INDEX] = (uint8_t)((uint16_t)gyro_y_raw >> 8U);
    tx_frame[DART_ATT_GYRO_Y_L_INDEX] = (uint8_t)gyro_y_raw;
    tx_frame[DART_ATT_GYRO_Z_H_INDEX] = (uint8_t)((uint16_t)gyro_z_raw >> 8U);
    tx_frame[DART_ATT_GYRO_Z_L_INDEX] = (uint8_t)gyro_z_raw;
    tx_frame[DART_ATT_PITCH_H_INDEX] = (uint8_t)((uint16_t)pitch_raw >> 8U);
    tx_frame[DART_ATT_PITCH_L_INDEX] = (uint8_t)pitch_raw;
    tx_frame[DART_ATT_YAW_H_INDEX] = (uint8_t)((uint16_t)yaw_raw >> 8U);
    tx_frame[DART_ATT_YAW_L_INDEX] = (uint8_t)yaw_raw;
    tx_frame[DART_ATT_ROLL_H_INDEX] = (uint8_t)((uint16_t)roll_raw >> 8U);
    tx_frame[DART_ATT_ROLL_L_INDEX] = (uint8_t)roll_raw;
    tx_frame[DART_ATT_OUTPUT_PITCH_H_INDEX] =
        (uint8_t)((uint16_t)output_pitch_raw >> 8U);
    tx_frame[DART_ATT_OUTPUT_PITCH_L_INDEX] = (uint8_t)output_pitch_raw;
    tx_frame[DART_ATT_OUTPUT_YAW_H_INDEX] =
        (uint8_t)((uint16_t)output_yaw_raw >> 8U);
    tx_frame[DART_ATT_OUTPUT_YAW_L_INDEX] = (uint8_t)output_yaw_raw;
    tx_frame[DART_ATT_OUTPUT_ROLL_H_INDEX] =
        (uint8_t)((uint16_t)output_roll_raw >> 8U);
    tx_frame[DART_ATT_OUTPUT_ROLL_L_INDEX] = (uint8_t)output_roll_raw;
    tx_frame[DART_ATT_MODE_INDEX] = (uint8_t)DART_MODE;
    tx_frame[DART_ATT_STATE_INDEX] = (uint8_t)control_get_state();
    tx_frame[DART_ATT_FLAGS_INDEX] = (uint8_t)(
        (DartControl.telemetry.vision.link_valid ? DART_ATT_FLAG_LINK_VALID : 0U) |
        (DartControl.telemetry.vision.valid ? DART_ATT_FLAG_TARGET_VALID : 0U) |
        (DartControl.imu_ready ? DART_ATT_FLAG_IMU_READY : 0U) |
        (DartControl.attitude_tx_armed ? DART_ATT_FLAG_HANDSHAKE_DONE : 0U) |
        (output_valid ? DART_ATT_FLAG_OUTPUT_VALID : 0U) |
        DART_ATT_FLAG_DBG_ALWAYS_ON);
    tx_frame[DART_ATT_LOS_YAW_H_INDEX] = (uint8_t)((uint16_t)los_yaw_raw >> 8U);
    tx_frame[DART_ATT_LOS_YAW_L_INDEX] = (uint8_t)los_yaw_raw;
    tx_frame[DART_ATT_LOS_PITCH_H_INDEX] = (uint8_t)((uint16_t)los_pitch_raw >> 8U);
    tx_frame[DART_ATT_LOS_PITCH_L_INDEX] = (uint8_t)los_pitch_raw;
    tx_frame[DART_ATT_SERVO1_H_INDEX] = (uint8_t)((uint16_t)servo_raw[0] >> 8U);
    tx_frame[DART_ATT_SERVO1_L_INDEX] = (uint8_t)servo_raw[0];
    tx_frame[DART_ATT_SERVO2_H_INDEX] = (uint8_t)((uint16_t)servo_raw[1] >> 8U);
    tx_frame[DART_ATT_SERVO2_L_INDEX] = (uint8_t)servo_raw[1];
    tx_frame[DART_ATT_SERVO3_H_INDEX] = (uint8_t)((uint16_t)servo_raw[2] >> 8U);
    tx_frame[DART_ATT_SERVO3_L_INDEX] = (uint8_t)servo_raw[2];
    tx_frame[DART_ATT_SERVO4_H_INDEX] = (uint8_t)((uint16_t)servo_raw[3] >> 8U);
    tx_frame[DART_ATT_SERVO4_L_INDEX] = (uint8_t)servo_raw[3];
    tx_frame[DART_ATT_DBG_FLAGS_INDEX] = dbg_flags;

    /* yaw 制导调试量。前两槽自 2026-11-19 起改为：
       A_MEAS -> dpsi（度），PN_OMEGA -> 攻角偏置（度）；A_CMD 在 MODE 2 下也是度。 */
    a_meas_raw = (int16_t)(a_meas_snap * DART_ATT_ACCEL_SCALE);
    a_cmd_raw = (int16_t)(a_cmd_snap * DART_ATT_ACCEL_SCALE);
    pn_omega_raw = (int16_t)(pn_omega_snap * DART_ATT_RATE_SCALE);
    vis_rate_raw = (int16_t)(vis_rate_snap * DART_ATT_RATE_SCALE);
    vis_x_raw = DartControl.telemetry.vision.raw_x;
    vis_y_raw = DartControl.telemetry.vision.raw_y;
    tx_frame[DART_ATT_A_MEAS_H_INDEX] = (uint8_t)((uint16_t)a_meas_raw >> 8U);
    tx_frame[DART_ATT_A_MEAS_L_INDEX] = (uint8_t)a_meas_raw;
    tx_frame[DART_ATT_A_CMD_H_INDEX] = (uint8_t)((uint16_t)a_cmd_raw >> 8U);
    tx_frame[DART_ATT_A_CMD_L_INDEX] = (uint8_t)a_cmd_raw;
    tx_frame[DART_ATT_PN_OMEGA_H_INDEX] = (uint8_t)((uint16_t)pn_omega_raw >> 8U);
    tx_frame[DART_ATT_PN_OMEGA_L_INDEX] = (uint8_t)pn_omega_raw;
    tx_frame[DART_ATT_VIS_RATE_H_INDEX] = (uint8_t)((uint16_t)vis_rate_raw >> 8U);
    tx_frame[DART_ATT_VIS_RATE_L_INDEX] = (uint8_t)vis_rate_raw;
    tx_frame[DART_ATT_VIS_X_H_INDEX] = (uint8_t)((uint16_t)vis_x_raw >> 8U);
    tx_frame[DART_ATT_VIS_X_L_INDEX] = (uint8_t)vis_x_raw;
    tx_frame[DART_ATT_VIS_Y_H_INDEX] = (uint8_t)((uint16_t)vis_y_raw >> 8U);
    tx_frame[DART_ATT_VIS_Y_L_INDEX] = (uint8_t)vis_y_raw;
    tx_frame[DART_ATT_EOF_INDEX] = DART_ATT_EOF;
    tx_frame[DART_ATT_CRC_INDEX] =
        vision_crc8(tx_frame, DART_ATT_CRC_INDEX);

    /* 37 字节在低优先级任务里阻塞发送会被高优先级任务抢占并超时，
       改由 USART1 中断连续发送；gState 忙时跳过本帧。 */
    (void)HAL_UART_Transmit_IT(&huart1, tx_frame, DART_ATT_FRAME_LEN);
}

/**
 * @brief 周期发送握手帧，直到收到 OpenMV 的 ACK
 *
 * 帧格式：A5 MODE FLAGS FE CRC8（5 字节）。
 * FLAGS bit0 = IMU 就绪。
 */
void openmv_handshake_send(void)
{
    static uint32_t last_ms = 0U;
    uint32_t now_ms = HAL_GetTick();
    uint8_t tx_frame[DART_HANDSHAKE_FRAME_LEN];

    if (DartControl.attitude_tx_armed)
        return;
    if ((now_ms - last_ms) < DART_HANDSHAKE_TX_PERIOD_MS)
        return;
    last_ms = now_ms;

    tx_frame[0] = DART_HANDSHAKE_SOF;
    tx_frame[1] = (uint8_t)DART_MODE;
    tx_frame[2] = (uint8_t)(DartControl.imu_ready ? 0x01U : 0U);
    tx_frame[3] = DART_HANDSHAKE_EOF;
    tx_frame[4] = vision_crc8(tx_frame, 4U);
    (void)HAL_UART_Transmit(&huart1, tx_frame,
                            DART_HANDSHAKE_FRAME_LEN,
                            DART_ATT_TX_TIMEOUT_MS);
}

/**
 * @brief 将解析后的视觉帧发布到邮箱，供控制任务读取
 */
static void publish_vision_frame(void)
{
    /* x/y 为相对引导中心的有符号像素偏移（int16，大端） */
    DartControl.vision_mailbox.x = (int16_t)(
        ((uint16_t)DartControl.uart_frame[DART_VISION_X_H_INDEX] << 8U) |
        DartControl.uart_frame[DART_VISION_X_L_INDEX]);
    DartControl.vision_mailbox.y = (int16_t)(
        ((uint16_t)DartControl.uart_frame[DART_VISION_Y_H_INDEX] << 8U) |
        DartControl.uart_frame[DART_VISION_Y_L_INDEX]);
    DartControl.vision_mailbox.recognized =
        DartControl.uart_frame[DART_VISION_RECOGNIZED_INDEX] ? 1U : 0U;
    DartControl.vision_mailbox.tick_ms = HAL_GetTick();
    DartControl.vision_mailbox.sequence++;   /* 序号递增，用于无锁读取 */
}

/**
 * @brief 初始化视觉串口接收（USART1），启动中断接收
 */
static void vision_uart_init(void)
{
    DartControl.uart_frame_index = 0U;
    (void)HAL_UART_AbortReceive(&huart1);
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    (void)HAL_UART_Receive_IT(&huart1, &DartControl.uart_rx_byte, 1U);
}

/**
 * @brief 控制模块初始化
 *
 * 清零运行时结构体（保留 IMU 就绪标志），初始化 PID，设置初始状态，
 * 初始化视觉串口，标记初始化完成。
 */
void control_Init(void)
{
    uint8_t imu_ready;
    uint8_t i;
    uint32_t primask;

    /* 关中断保护，避免清零时被中断修改 */
    primask = __get_PRIMASK();
    __disable_irq();
    imu_ready = DartControl.imu_ready;
    memset(&DartControl, 0, sizeof(DartControl));
    DartControl.imu_ready = imu_ready;
    if (primask == 0U)
        __enable_irq();

    pn_omega_lpf = 0.0f;
    yaw_pn_trim_ff = 0.0f;
    descent_unlock_yaw_deg = 0.0f;
    descent_unlock_yaw_valid = 0U;
    descent_unlock_pitch_deg = 0.0f;
    descent_unlock_pitch_valid = 0U;
    debug_ref_valid = 0U;
#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
    debug_ref_gyro_yaw_deg = 0.0f;
    debug_ref_gyro_pitch_deg = 0.0f;
    gyro_hist_reset();
    gyro_hist_imu_armed = 0U;
#endif

    /* 舵机遥测初始化为中位 */
    for (i = 0U; i < 4U; i++)
        DartControl.telemetry.servo_us[i] = DART_SERVO_CENTER_US;

    /* 初始化各轴 PID：yaw/roll 自稳及 yaw 视觉启用变速积分防饱和 */
    init_axis_pid(&DartControl.yaw_pid,
                  DART_YAW_STAB_KP, DART_YAW_STAB_KI, DART_YAW_STAB_KD,
                  DART_PID_CHANGING_A, DART_PID_CHANGING_B,
                  (DART_PID_IMPROVE_FLAGS | ChangingIntegrationRate));
    init_axis_pid(&DartControl.yaw_vision_pid,
                  DART_YAW_VISION_KP, DART_YAW_VISION_KI, DART_YAW_VISION_KD,
                  DART_YAW_VISION_CHANGING_A, DART_YAW_VISION_CHANGING_B,
                  (DART_PID_IMPROVE_FLAGS | ChangingIntegrationRate));
    init_axis_pid(&DartControl.pitch_pid,
                  DART_PITCH_STAB_KP, DART_PITCH_STAB_KI, DART_PITCH_STAB_KD,
                  DART_PID_CHANGING_A, DART_PID_CHANGING_B,
                  DART_PID_IMPROVE_FLAGS);
    init_axis_pid(&DartControl.pitch_vision_pid,
                  DART_PITCH_VISION_KP, DART_PITCH_VISION_KI, DART_PITCH_VISION_KD,
                  DART_PID_CHANGING_A, DART_PID_CHANGING_B,
                  DART_PID_IMPROVE_FLAGS);
    init_axis_pid(&DartControl.roll_pid,
                  DART_ROLL_KP, DART_ROLL_KI, DART_ROLL_KD,
                  DART_PID_CHANGING_A, DART_PID_CHANGING_B,
                  (DART_PID_IMPROVE_FLAGS | ChangingIntegrationRate));

    set_state(DART_STATE_READY);
    DartControl.last_control_ms = HAL_GetTick();
    DartControl.control_start_ms = DartControl.last_control_ms;
    vision_uart_init();
    DartControl.initialized = 1U;
}

/**
 * @brief 舵机初始化：启动 PWM 输出并回中
 */
void servo_Init(void)
{
    HAL_StatusTypeDef status = HAL_OK;

    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK)
        status = HAL_ERROR;
    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2) != HAL_OK)
        status = HAL_ERROR;
    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3) != HAL_OK)
        status = HAL_ERROR;
    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4) != HAL_OK)
        status = HAL_ERROR;
    center_servos();
    DartControl.servo_ready = (status == HAL_OK) ? 1U : 0U;
}

#if DART_LANDING_DETECT_ENABLE
/*
 * @brief 停止四路舵机 PWM 输出，让舵机失去信号、自由转动
 */
static void stop_servo_outputs(void)
{
    (void)HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);
    (void)HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_3);
    (void)HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_4);
    DartControl.servo_ready = 0U;
}
#endif

/**
 * @brief 控制主任务，按固定周期调用
 *
 * 实现飞行状态机：
 * READY -> IMU_READY -> SERVO_READY -> LAUNCHED -> ASCENT -> DESCENT
 * 各状态执行相应的初始化、检测和控制逻辑。
 */
void control_Task(void)
{
    const INS_t *shared_ins;
    INS_t ins_snapshot;
    uint32_t primask;
    uint32_t now_ms;
    uint32_t elapsed_ms;
    float dt;
    float launch_accel;

    if (!DartControl.initialized)
        return;

    /* 已落地：停止一切控制输出，等待断电 */
    if (DartControl.flight_state == DART_STATE_LANDED)
        return;

    /* 计算控制周期，限制最大 dt */
    now_ms = HAL_GetTick();
    elapsed_ms = now_ms - DartControl.last_control_ms;
    if (elapsed_ms == 0U)
        elapsed_ms = DART_CONTROL_PERIOD_MS;
    if (elapsed_ms > DART_MAX_CONTROL_DT_MS)
        elapsed_ms = DART_MAX_CONTROL_DT_MS;
    dt = (float)elapsed_ms * 0.001f;
    DartControl.last_control_ms = now_ms;

    if (!DartControl.imu_ready)
    {
        /* IMU 就绪前仍更新视觉链路状态，保证起飞前链路告警正常。 */
        update_vision_filter(dt, now_ms, 0.0f, 0.0f, 0U);
        return;
    }

    /* 先取 IMU 快照并积分机体角速率写入历史缓冲，再更新视觉滤波（零 1/cos(pitch) 畸变）。 */
    shared_ins = get_gyro_data_Point();
    primask = __get_PRIMASK();
    __disable_irq();
    memcpy(&ins_snapshot, shared_ins, sizeof(ins_snapshot));
    if (primask == 0U)
        __enable_irq();

#if DART_YAW_CALIB_ENABLE
    /* yaw 零偏补偿（标定完成前原样返回，不干扰 IMU_READY 标定采集）。 */
    ins_snapshot.Yaw = yaw_with_bias_compensation(ins_snapshot.Yaw, now_ms);
#endif

#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
    if (!gyro_hist_imu_armed)
    {
        gyro_hist_reset();
        vision_ekf_reset(&DartControl.vision_x_ekf);
        vision_ekf_reset(&DartControl.vision_y_ekf);
        gyro_hist_imu_armed = 1U;
    }
    {
        float gz_dps = DART_INS_YAW_RATE_RAD_S(&ins_snapshot) * DART_RAD_TO_DEG;
        float gy_down_dps =
            (-DART_INS_PITCH_RATE_RAD_S(&ins_snapshot)) * DART_RAD_TO_DEG;

        if (DartControl.telemetry.vision.valid)
        {
            float gx_dps = DART_INS_ROLL_RATE_RAD_S(&ins_snapshot) * DART_RAD_TO_DEG;
            float los_p_rad = constrain_float(
                DartControl.telemetry.vision.los_pitch_deg, -20.0f, 20.0f) *
                DART_DEG_TO_RAD;
            float los_y_rad = constrain_float(
                DartControl.telemetry.vision.los_yaw_deg, -20.0f, 20.0f) *
                DART_DEG_TO_RAD;

            /* 3D 离轴滚转耦合补偿（FLU 机体右手法则）：
               绕光轴以 +gx（右倾）滚转时，离轴像点产生 cam_yaw += -gx*los_p、
               cam_pitch += +gx*los_y 的表观旋转，此处等量补偿以防大滚转泄漏进视线率。 */
            gz_dps += gx_dps * los_p_rad;
            gy_down_dps -= gx_dps * los_y_rad;
        }
        gyro_yaw_int_deg = wrap_180(gyro_yaw_int_deg + gz_dps * dt);
        gyro_pitch_down_int_deg = wrap_180(gyro_pitch_down_int_deg + gy_down_dps * dt);
    }
    gyro_hist_push(gyro_yaw_int_deg, gyro_pitch_down_int_deg, now_ms);
    update_vision_filter(dt, now_ms, gyro_yaw_int_deg, gyro_pitch_down_int_deg, 1U);
#else
    update_vision_filter(dt, now_ms, 0.0f, 0.0f, 1U);
#endif

    /* 制导调试量每周期更新，地面/DEBUG 态同样经遥测上报。 */
    dbg_a_cmd = 0.0f;
    dbg_pn_omega = constrain_float(
        vision_inertial_yaw_rate_dps(&ins_snapshot),
        -DART_PN_RATE_MAX, DART_PN_RATE_MAX);
#if (DART_YAW_PN_MODE == DART_YAW_PN_MODE_AOA)
    if (((DartControl.flight_state <= DART_STATE_SERVO_READY) ||
         (DartControl.flight_state == DART_STATE_DEBUG)) &&
        DartControl.yaw_best_valid)
    {
        float dpsi = wrap_180(DartControl.yaw_best_deg -
                              DartControl.telemetry.launch_yaw_deg);
        dbg_a_cmd = constrain_float(dart_aoa_gain_of(dpsi) * dpsi,
                                    -DART_YAW_AOA_MAX_DEG,
                                    DART_YAW_AOA_MAX_DEG);
    }
#endif

    /* 若舵机未就绪：先在 IMU_READY 标定 yaw 零偏，再初始化舵机 */
    if (!DartControl.servo_ready)
    {
        if (DartControl.flight_state == DART_STATE_READY)
            set_state(DART_STATE_IMU_READY);

#if DART_YAW_CALIB_ENABLE
        if (DartControl.flight_state == DART_STATE_IMU_READY)
        {
            if (!DartControl.yaw_calib_active)
            {
                DartControl.yaw_calib_active = 1U;
                DartControl.yaw_calib_start_deg = ins_snapshot.Yaw;
                DartControl.yaw_calib_gz_sum = 0.0f;
                DartControl.yaw_calib_count = 0U;
            }
            DartControl.yaw_calib_gz_sum += fabsf(ins_snapshot.Gyro[2]);
            DartControl.yaw_calib_count++;

            if ((now_ms - DartControl.state_enter_ms) < DART_YAW_CALIB_MS)
                return;

            /* 采集结束：算总漂移与速率；期间平均角速率过大则放弃 */
            DartControl.yaw_calib_drift_deg =
                wrap_180(ins_snapshot.Yaw - DartControl.yaw_calib_start_deg);
            if (DartControl.yaw_calib_count > 0U)
            {
                float avg_gz = DartControl.yaw_calib_gz_sum /
                               (float)DartControl.yaw_calib_count;
                if (avg_gz <= DART_YAW_CALIB_MAX_RATE_RAD_S)
                {
                    DartControl.yaw_bias_dps =
                        DartControl.yaw_calib_drift_deg /
                        (DART_YAW_CALIB_MS * 0.001f);
                    if (fabsf(DartControl.yaw_bias_dps) <
                        DART_YAW_CALIB_MIN_DPS)
                    {
                        DartControl.yaw_bias_dps = 0.0f;
                        DartControl.yaw_calib_drift_deg = 0.0f;
                    }
                }
                else
                {
                    DartControl.yaw_bias_dps = 0.0f;
                    DartControl.yaw_calib_drift_deg = 0.0f;
                }
            }
            DartControl.yaw_calib_end_ms = now_ms;
            DartControl.yaw_calib_done = 1U;
            DartControl.yaw_calib_active = 0U;
#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
            /* 标定结束（静止状态），同步归零双轴陀螺积分与惯性 KF，保持干净初态。 */
            gyro_hist_reset();
            vision_ekf_reset(&DartControl.vision_x_ekf);
            vision_ekf_reset(&DartControl.vision_y_ekf);
#endif
        }
#endif

#if DART_YAW_CALIB_ENABLE
        if ((now_ms - DartControl.state_enter_ms) >= DART_YAW_CALIB_MS)
#else
        if ((now_ms - DartControl.state_enter_ms) >= DART_IMU_LED_HOLD_MS)
#endif
        {
            servo_Init();
            if (DartControl.servo_ready)
                set_state(DART_STATE_SERVO_READY);
            else
                DartControl.state_enter_ms = now_ms;
        }
        return;
    }

    /* 上电静止参考角：IMU 就绪 1 s 后采样一次，调试模式的 LOS 增量以此为零点。 */
    if (!debug_ref_valid &&
        ((now_ms - debug_imu_ready_ms) >= DART_DEBUG_REF_DELAY_MS))
    {
#if DART_VISION_FILTER_MODE == DART_VISION_FILTER_EKF
        debug_ref_gyro_yaw_deg = gyro_yaw_int_deg;
        debug_ref_gyro_pitch_deg = gyro_pitch_down_int_deg;
#else
        debug_ref_yaw_deg = ins_snapshot.Yaw;
        debug_ref_pitch_deg = DART_INS_PITCH_DEG(&ins_snapshot);
#endif
        debug_ref_valid = 1U;
    }

    /* 调试模式：不做起飞检测、不驱动舵机，只运行视觉引导并上报。 */
    if (DART_MODE == DART_MODE_DEBUG)
    {
        if (DartControl.flight_state != DART_STATE_DEBUG)
        {
            reset_all_control_pids();
            set_state(DART_STATE_DEBUG);
        }
        run_debug_guidance(&ins_snapshot);
        return;
    }

    /* 状态：SERVO_READY —— 检测起飞加速度，确认起飞 */
    if (DartControl.flight_state == DART_STATE_SERVO_READY)
    {
        launch_accel = DART_LAUNCH_X_SIGN * ins_snapshot.MotionAccel_b[0];
        if (launch_accel >= DART_LAUNCH_ACCEL_THRESHOLD)
        {
            if (DartControl.launch_confirm_count < DART_LAUNCH_CONFIRM_COUNT)
                DartControl.launch_confirm_count++;
        }
        else
        {
            DartControl.launch_confirm_count = 0U;
        }

        if (DartControl.launch_confirm_count >= DART_LAUNCH_CONFIRM_COUNT)
        {
            /* 先播种偏航/横滚参考角，保证本周期三轴都参与控制。 */
            reset_all_control_pids();
            DartControl.attitude_sample_count = 0U;
            DartControl.yaw_sin_sum = 0.0f;
            DartControl.yaw_cos_sum = 0.0f;
            DartControl.roll_sum = 0.0f;
            DartControl.pitch_sum = 0.0f;
            DartControl.ascent_pitch_done = 0U;
            DartControl.ascent_pitch_below_target = 0U;
            DartControl.ascent_pitch_below_stop = 0U;
            DartControl.ascent_roll_done = 0U;
            DartControl.ascent_roll_below_target = 0U;
            DartControl.ascent_vision_yaw_active = 0U;
            DartControl.descent_target_seen = 0U;
            DartControl.descent_vision_active = 0U;
            descent_unlock_yaw_deg = 0.0f;
            descent_unlock_yaw_valid = 0U;
            descent_unlock_pitch_deg = 0.0f;
            descent_unlock_pitch_valid = 0U;
            DartControl.yaw_best_valid = 0U;
    DartControl.yaw_best_streak = 0U;
            DartControl.telemetry.vision.lost_frames = 0U;
            DartControl.yaw_best_deg = 0.0f;
            DartControl.yaw_best_los_deg = 0.0f;
            DartControl.telemetry.launch_yaw_deg = ins_snapshot.Yaw;
            DartControl.telemetry.launch_pitch_deg =
                DART_INS_PITCH_DEG(&ins_snapshot);
            DartControl.telemetry.launch_roll_deg =
                DART_INS_ROLL_DEG(&ins_snapshot);
            set_state(DART_STATE_LAUNCHED);
            run_ascent_stabilization(&ins_snapshot);
        }
        return;
    }

    /* 状态：LAUNCHED —— 采集起飞姿态，短暂稳定后进入 ASCENT */
    if (DartControl.flight_state == DART_STATE_LAUNCHED)
    {
        capture_launch_attitude(&ins_snapshot);
        run_ascent_stabilization(&ins_snapshot);
        if ((DartControl.attitude_sample_count >= DART_LAUNCH_ATTITUDE_SAMPLE_COUNT) &&
            ((now_ms - DartControl.state_enter_ms) >= DART_LAUNCH_LED_HOLD_MS))
        {
            set_state(DART_STATE_ASCENT);
        }
        return;
    }

    /* 状态：ASCENT —— 上升段稳定，检测俯仰角判断是否进入下降 */
    if (DartControl.flight_state == DART_STATE_ASCENT)
    {
        run_ascent_stabilization(&ins_snapshot);
        if (((now_ms - DartControl.state_enter_ms) >= DART_MIN_ASCENT_TIME_MS) &&
            (DART_INS_PITCH_DEG(&ins_snapshot) < DART_DESCENT_PITCH_THRESHOLD_DEG))
        {
            if (DartControl.descent_confirm_count < DART_DESCENT_CONFIRM_COUNT)
                DartControl.descent_confirm_count++;
        }
        else
        {
            DartControl.descent_confirm_count = 0U;
        }

        if (DartControl.descent_confirm_count >= DART_DESCENT_CONFIRM_COUNT)
        {
            /* 进入下降段即停止上升段 pitch 补偿，此后 pitch 只由视觉引导控制。
               保留 yaw/roll PID 状态，姿态保持不中断。 */
            DartControl.ascent_pitch_done = 1U;
            DartControl.telemetry.pitch_output_us = 0.0f;
            DartControl.telemetry.output_pitch_deg = 0.0f;
            reset_pid(&DartControl.pitch_pid);
            reset_pid(&DartControl.yaw_vision_pid);
            reset_pid(&DartControl.pitch_vision_pid);
            DartControl.descent_target_seen = 0U;
            DartControl.descent_vision_active = 0U;
            yaw_pn_trim_ff = 0.0f;
            descent_unlock_yaw_deg = 0.0f;
            descent_unlock_yaw_valid = 0U;
            descent_unlock_pitch_deg = 0.0f;
            descent_unlock_pitch_valid = 0U;
            DartControl.telemetry.target_yaw_deg = 0.0f;
            DartControl.telemetry.target_pitch_deg = 0.0f;
            set_state(DART_STATE_DESCENT);
        }
        return;
    }

    /* 状态：DESCENT —— 下降段视觉引导 */
    if (DartControl.flight_state == DART_STATE_DESCENT)
    {
#if DART_LANDING_DETECT_ENABLE
        /* 落地检测：三轴合成角速率突增。单帧 >500 判定，>400 需连续两帧。 */
        if (!DartControl.landed)
        {
            float w2 = ins_snapshot.Gyro[0] * ins_snapshot.Gyro[0] +
                       ins_snapshot.Gyro[1] * ins_snapshot.Gyro[1] +
                       ins_snapshot.Gyro[2] * ins_snapshot.Gyro[2];
            if ((w2 > DART_LANDING_W2_HARD) ||
                (w2 > DART_LANDING_W2_SOFT &&
                 DartControl.landing_prev_w2 > DART_LANDING_W2_SOFT))
            {
                DartControl.landed = 1U;
                stop_servo_outputs();
                set_state(DART_STATE_LANDED);
                return;
            }
            DartControl.landing_prev_w2 = w2;
        }
#endif
        run_descent_guidance(&ins_snapshot);
    }
}

/**
 * @brief 通知控制模块 IMU 是否就绪
 * @param ready 1 表示就绪，0 表示未就绪
 */
void control_notify_imu_ready(uint8_t ready)
{
    if (ready && !DartControl.imu_ready)
        debug_imu_ready_ms = HAL_GetTick();
    DartControl.imu_ready = ready ? 1U : 0U;
}

/**
 * @brief 串口接收回调（USART1），逐字节解析视觉帧
 * @param huart UART 句柄
 *
 * 帧格式：SOF + 数据 + CRC + EOF，校验通过后发布到邮箱。
 */
void control_uart_rx_callback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1)
        return;

    /* 上位机启动复位帧：5B 5B 5B CRC8，清除握手锁存，允许重新握手 */
    if (reset_index == 0U)
    {
        if (DartControl.uart_rx_byte == DART_RESET_SOF)
            reset_buf[reset_index++] = DartControl.uart_rx_byte;
    }
    else
    {
        reset_buf[reset_index++] = DartControl.uart_rx_byte;
        if (reset_index >= DART_RESET_FRAME_LEN)
        {
            if ((reset_buf[1] == DART_RESET_SOF) &&
                (reset_buf[2] == DART_RESET_SOF) &&
                (reset_buf[3] == vision_crc8(reset_buf, 3U)))
            {
                DartControl.attitude_tx_armed = 0U;
                ack_index = 0U;
            }
            reset_index = 0U;
        }
    }

    /* 握手 ACK：5A MODE FE CRC8；收到后允许发送姿态遥测 */
    if (!DartControl.attitude_tx_armed)
    {
        if (ack_index == 0U)
        {
            if (DartControl.uart_rx_byte == DART_ACK_SOF)
                ack_buf[ack_index++] = DartControl.uart_rx_byte;
        }
        else
        {
            ack_buf[ack_index++] = DartControl.uart_rx_byte;
            if (ack_index >= DART_ACK_FRAME_LEN)
            {
                if ((ack_buf[2] == DART_HANDSHAKE_EOF) &&
                    (ack_buf[1] == (uint8_t)DART_MODE) &&
                    (ack_buf[3] == vision_crc8(ack_buf, 3U)))
                {
                    DartControl.attitude_tx_armed = 1U;
                }
                ack_index = 0U;
            }
        }
    }

    if (DartControl.uart_frame_index == 0U)
    {
        /* 等待帧头 SOF */
        if (DartControl.uart_rx_byte == DART_VISION_SOF)
            DartControl.uart_frame[DartControl.uart_frame_index++] =
                DartControl.uart_rx_byte;
    }
    else
    {
        /* 接收后续字节 */
        DartControl.uart_frame[DartControl.uart_frame_index++] =
            DartControl.uart_rx_byte;
        if (DartControl.uart_frame_index >= DART_VISION_FRAME_LEN)
        {
            /* 一帧接收完毕，校验 SOF、EOF 和 CRC */
            if ((DartControl.uart_frame[DART_VISION_SOF_INDEX] == DART_VISION_SOF) &&
                (DartControl.uart_frame[DART_VISION_EOF_INDEX] == DART_VISION_EOF) &&
                (DartControl.uart_frame[DART_VISION_CRC_INDEX] ==
                 vision_crc8(DartControl.uart_frame, DART_VISION_CRC_INDEX)))
            {
                publish_vision_frame();
            }
            else
            {
                DartControl.telemetry.vision.crc_error_count++;
            }
            DartControl.uart_frame_index = 0U;
        }
    }

    /* 重新启动接收中断 */
    (void)HAL_UART_Receive_IT(&huart1, &DartControl.uart_rx_byte, 1U);
}

/**
 * @brief 串口错误回调，复位接收状态并重新启动接收
 * @param huart UART 句柄
 */
void control_uart_error_callback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1)
        return;

    DartControl.uart_frame_index = 0U;
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    (void)HAL_UART_Receive_IT(&huart1, &DartControl.uart_rx_byte, 1U);
}

/**
 * @brief HAL 串口接收完成回调，转发到控制模块处理
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    control_uart_rx_callback(huart);
}

/**
 * @brief HAL 串口错误回调，转发到控制模块处理
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    control_uart_error_callback(huart);
}

/**
 * @brief 根据逻辑电平写入 RGB LED
 * @param red 红色分量（0/1）
 * @param green 绿色分量（0/1）
 * @param blue 蓝色分量（0/1）
 */
static void led_write(uint8_t red, uint8_t green, uint8_t blue)
{
    GPIO_PinState inactive =
        (DART_LED_ACTIVE_LEVEL == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;

    HAL_GPIO_WritePin(DART_LED_GPIO_PORT, DART_LED_RED_PIN,
                      red ? DART_LED_ACTIVE_LEVEL : inactive);
    HAL_GPIO_WritePin(DART_LED_GPIO_PORT, DART_LED_GREEN_PIN,
                      green ? DART_LED_ACTIVE_LEVEL : inactive);
    HAL_GPIO_WritePin(DART_LED_GPIO_PORT, DART_LED_BLUE_PIN,
                      blue ? DART_LED_ACTIVE_LEVEL : inactive);
}

/**
 * @brief LED 任务：根据当前飞行状态显示不同颜色
 */
void led_Task(void)
{
    switch (control_get_state())
    {
    case DART_STATE_READY:
        led_write(0U, 0U, 1U);          /* 蓝：就绪 */
        break;
    case DART_STATE_IMU_READY:
        led_write(0U, 1U, 0U);          /* 绿：IMU 就绪 */
        break;
    case DART_STATE_SERVO_READY:
        led_write(0U, 1U, 1U);          /* 青：舵机就绪 */
        break;
    case DART_STATE_LAUNCHED:
        led_write(1U, 0U, 0U);          /* 红：已起飞 */
        break;
    case DART_STATE_ASCENT:
        led_write(1U, 1U, 0U);          /* 黄：上升段 */
        break;
    case DART_STATE_DESCENT:
        led_write(1U, 0U, 1U);          /* 紫：下降段 */
        break;
    case DART_STATE_LANDED:
        led_write(1U, 1U, 1U);          /* 白：已落地 */
        break;
    case DART_STATE_DEBUG:
        /* 调试模式：蓝绿闪烁，提示未发射、舵机不输出 */
        if (((HAL_GetTick() / DART_LED_ERROR_BLINK_HALF_PERIOD_MS) & 0x01U) != 0U)
            led_write(0U, 1U, 1U);
        else
            led_write(0U, 0U, 0U);
        break;
    case DART_STATE_VISION_ERROR:
        /* 视觉错误：白色闪烁 */
        if (((HAL_GetTick() / DART_LED_ERROR_BLINK_HALF_PERIOD_MS) & 0x01U) != 0U)
            led_write(1U, 1U, 1U);
        else
            led_write(0U, 0U, 0U);
        break;
    default:
        led_write(0U, 0U, 0U);          /* 其他状态：熄灭 */
        break;
    }
}

/**
 * @brief 获取当前对外显示的飞行状态
 * @return 飞行状态枚举
 *
 * 若使能了预起飞链路错误指示，且视觉链路错误发生在起飞前，
 * 则返回 VISION_ERROR 状态，用于 LED 闪烁提示。
 */
DartFlightState_e control_get_state(void)
{
    if (DART_ENABLE_PRELAUNCH_LINK_ERROR_LED &&
        DartControl.vision_link_error &&
        (DartControl.flight_state < DART_STATE_LAUNCHED))
    {
        return DART_STATE_VISION_ERROR;
    }
    return DartControl.flight_state;
}

/**
 * @brief 获取遥测数据结构指针
 * @return 指向遥测数据的常量指针
 */
const DartControlTelemetry_t *control_get_telemetry(void)
{
    return &DartControl.telemetry;
}

