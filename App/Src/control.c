#include "control.h"
#include "motor.h"
#include "main.h"

#include <math.h>
#include <string.h>

// 控制周期 1 ms
#define CTRL_DT_S (0.001f)

// ===== 内部状态 =====
static CtrlState_t s_state;
static uint32_t s_state_ms;       // 当前状态计时
static uint32_t s_ok_ms;          // 启动条件连续满足计时
static uint32_t s_cycle_count;    // 往返次数
static uint32_t s_track_err_ms;   // 跟踪误差超限计时
static uint32_t s_sync_fault_ms;  // 两电机位置差超限计时

static int64_t s_home_counts[MOTOR_NUM];  // 循环起点的编码器计数
static uint8_t s_home_valid;

static float s_dir;               // 当前运动方向 +1 / -1
static float s_leg_time_s;        // 当前单程已运行时间

static float s_pos_ref_m;         // 位置给定
static float s_vel_ref_m;         // 速度给定
static float s_pos_meas_m;        // 实际位置
static float s_vel_meas_mps;      // 实际速度
static float s_sync_err_m;        // 两电机位置差
static float s_sync_vel_mps;      // 两电机速度差

static float s_v1_f;              // ID1 滤波后速度
static float s_v2_f;              // ID2 滤波后速度

static float s_speed_integ;       // 速度环积分

static float s_i_common;          // 公共电流指令
static int16_t s_raw1;            // ID1 原始电流指令
static int16_t s_raw2;            // ID2 原始电流指令

// 按键事件
typedef enum
{
    KEY_EVENT_NONE = 0,
    KEY_EVENT_SHORT_PRESS,
    KEY_EVENT_MEDIUM_PRESS,
    KEY_EVENT_LONG_PRESS,
    KEY_EVENT_VERY_LONG_PRESS
} KeyEvent_t;

// 6 个 3508 速度挡位：默认速度的 0%, 25%, 50%, 100%, 150%, 200%
static const float k_speed_gears[SPEED_GEAR_COUNT] = {
    0.00f, 0.25f, 0.50f, 1.00f, 1.50f, 2.00f
};

// PA0 短按循环切换的目标速度表（单位：cnt/s，对应 0%, 10%, 25%, 50%, 75%, 100% 满速）
static const float k_aux_target_presets[AUX_SPEED_PRESET_COUNT] = {
    0.0f, 300.0f, 750.0f, 1500.0f, 2250.0f, 3000.0f
};

static uint8_t s_speed_gear = SPEED_GEAR_DEFAULT;
static float s_speed_scale = 1.00f; // 平滑后的当前实际速度倍率
static float s_pwm_duty_now = 0.0f; // PE9 当前实时输出占空比（带符号 -1.0 ~ 1.0）
static uint16_t s_enc_last_cnt = 0U;// TIM8 上一次计数值
static int32_t s_enc_accum = 0;     // 编码器周期累计脉冲数
static uint16_t s_aux_pid_ms = 0U;  // 速度闭环分频计时 (ms)
static uint8_t s_aux_preset_idx = 0U;       // PA0 短按当前预设速度索引
static float s_aux_target_cps = 0.0f;       // 编码电机目标速率 (cnt/s，带符号)
static float s_aux_speed_cps = 0.0f;        // 编码器滤波后实测速率 (cnt/s，带符号)
static float s_aux_prev_speed_cps = 0.0f;   // 上一周期实测速率（微分先行用）
static float s_aux_speed_integ = 0.0f;      // 速度环积分项
static float s_aux_kp = AUX_SPEED_KP;
static float s_aux_ki = AUX_SPEED_KI;
static float s_aux_kd = AUX_SPEED_KD;
static uint8_t s_dir_out_state = 0U;        // 0=正方向为 PE11高/PE13低，1=正方向为 PE11低/PE13高
static int8_t s_aux_enc_sign = 1;           // 编码器方向符号（+1 或 -1）
static uint8_t s_aux_cal_done = 0U;         // 是否已通过标定确定编码器符号
static uint8_t s_aux_estop = 0U;            // 急停标志
static uint8_t s_aux_cal_active = 0U;       // 方向标定进行中
static uint16_t s_aux_cal_ms = 0U;          // 标定计时 (ms)
static int32_t s_aux_cal_accum = 0;         // 标定期间累计脉冲
static uint8_t s_aux_cal_result = 0U;       // 0=无事件, 1=成功, 2=失败
static int32_t s_aux_cal_last_delta = 0;    // 最近一次标定脉冲数

static uint8_t s_key_raw;           // 消抖前按键状态，1=按下
static uint8_t s_key_stable;        // 消抖后按键状态
static uint16_t s_key_stable_ms;    // 按键连续稳定时间
static uint16_t s_key_cooldown_ms;  // 松手后的防误触冷却计时
static uint32_t s_key_hold_ms;      // 稳定按下后的持续计时
static uint8_t s_key_long_fired;    // 本次按下是否已触发过长按事件
static uint8_t s_key_very_long_fired; // 本次按下是否已触发过超长按（3秒归0挡）事件

static ControlTelemetry_t s_telem;

// 设置 PE11 / PE13 互补输出电平（或双低停止）
// dir_cmd > 0: 正向；dir_cmd < 0: 反向；dir_cmd == 0: 双低自由停止
static void Aux_ApplyMotorDir(int8_t dir_cmd)
{
    if (dir_cmd == 0)
    {
        HAL_GPIO_WritePin(GPIOE, GPIO_PIN_11, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_RESET);
        return;
    }

    uint8_t reverse = (dir_cmd < 0) ? 1U : 0U;
    uint8_t state = s_dir_out_state ^ reverse;
    if (state == 0U)
    {
        HAL_GPIO_WritePin(GPIOE, GPIO_PIN_11, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_RESET);
    }
    else
    {
        HAL_GPIO_WritePin(GPIOE, GPIO_PIN_11, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_SET);
    }
}

// 按给定带符号占空比（-1.0 ~ 1.0）设置 PE11/PE13 方向与 PE9 (TIM1_CH1) PWM 输出
static void Aux_WriteSignedDuty(float signed_duty)
{
    if (signed_duty > 1.0f)
    {
        signed_duty = 1.0f;
    }
    else if (signed_duty < -1.0f)
    {
        signed_duty = -1.0f;
    }
    s_pwm_duty_now = signed_duty;

    float mag = fabsf(signed_duty);
    if (mag < 0.0005f)
    {
        Aux_ApplyMotorDir(0);
        TIM1->CCR1 = 0U;
        return;
    }

    Aux_ApplyMotorDir((signed_duty > 0.0f) ? 1 : -1);
    uint32_t ccr = (uint32_t)((float)PE9_PWM_PERIOD * mag + 0.5f);
    if (ccr > PE9_PWM_PERIOD)
    {
        ccr = PE9_PWM_PERIOD;
    }
    TIM1->CCR1 = ccr;
}

// 每毫秒采样 TIM8 编码器，每 AUX_PID_PERIOD_MS (10 ms) 运行一次速度闭环 PID 控制 PE9 PWM
static void Aux_UpdatePwm(void)
{
    // 每毫秒读取一次 TIM8 16 位增量，防止高速溢出
    uint16_t cnt = (uint16_t)TIM8->CNT;
    int16_t delta = (int16_t)(cnt - s_enc_last_cnt);
    s_enc_last_cnt = cnt;
    s_enc_accum += (int32_t)delta;

    // 方向标定模式：以固定占空比正向试转 AUX_CALIB_TIME_MS，自动检测编码器方向符号
    if (s_aux_cal_active != 0U)
    {
        s_aux_cal_accum += (int32_t)delta;
        s_aux_cal_ms++;
        Aux_WriteSignedDuty(AUX_CALIB_DUTY);

        if (s_aux_cal_ms >= AUX_CALIB_TIME_MS)
        {
            s_aux_cal_active = 0U;
            s_aux_cal_last_delta = s_aux_cal_accum;
            if (s_aux_cal_accum >= AUX_CALIB_MIN_PULSES)
            {
                s_aux_enc_sign = 1;
                s_aux_cal_done = 1U;
                s_aux_cal_result = 1U;
            }
            else if (s_aux_cal_accum <= -AUX_CALIB_MIN_PULSES)
            {
                s_aux_enc_sign = -1;
                s_aux_cal_done = 1U;
                s_aux_cal_result = 1U;
            }
            else
            {
                s_aux_cal_result = 2U;
            }
            s_aux_target_cps = 0.0f;
            s_aux_speed_integ = 0.0f;
            Aux_WriteSignedDuty(0.0f);
        }
        return;
    }

    s_aux_pid_ms++;
    if (s_aux_pid_ms < AUX_PID_PERIOD_MS)
    {
        return;
    }
    s_aux_pid_ms = 0U;

    const float dt = (float)AUX_PID_PERIOD_MS * 0.001f;
    float raw_signed_cps = ((float)s_enc_accum * (float)s_aux_enc_sign) / dt;
    s_enc_accum = 0;

    // 未标定前按目标方向取幅值，防止编码器 A/B 相反接导致正反馈飞车；标定后使用真实有符号速度
    float meas_cps = raw_signed_cps;
    if ((s_aux_cal_done == 0U) && (fabsf(s_aux_target_cps) > 1.0f))
    {
        float sign_t = (s_aux_target_cps >= 0.0f) ? 1.0f : -1.0f;
        meas_cps = sign_t * fabsf(raw_signed_cps);
    }
    s_aux_speed_cps += AUX_VEL_LPF_ALPHA * (meas_cps - s_aux_speed_cps);

    // 急停或目标速度为 0：立刻关断输出并清积分
    if ((s_aux_estop != 0U) || (fabsf(s_aux_target_cps) < 1.0f))
    {
        s_aux_speed_integ = 0.0f;
        s_aux_prev_speed_cps = s_aux_speed_cps;
        Aux_WriteSignedDuty(0.0f);
        return;
    }

    float err_norm = (s_aux_target_cps - s_aux_speed_cps) / AUX_MAX_SPEED_CPS;
    // 微分先行（对测量值求导），避免目标阶跃引起微分冲击
    float d_meas_norm = (s_aux_speed_cps - s_aux_prev_speed_cps) / (AUX_MAX_SPEED_CPS * dt);
    s_aux_prev_speed_cps = s_aux_speed_cps;

    s_aux_speed_integ += s_aux_ki * err_norm * dt;
    if (s_aux_speed_integ > AUX_SPEED_I_LIMIT)
    {
        s_aux_speed_integ = AUX_SPEED_I_LIMIT;
    }
    else if (s_aux_speed_integ < -AUX_SPEED_I_LIMIT)
    {
        s_aux_speed_integ = -AUX_SPEED_I_LIMIT;
    }

    float ff = (s_aux_target_cps >= 0.0f) ? AUX_DUTY_FF_BASE : -AUX_DUTY_FF_BASE;
    float duty_unsat = ff + s_aux_kp * err_norm + s_aux_speed_integ - s_aux_kd * d_meas_norm;
    float duty = duty_unsat;

    if (s_aux_cal_done == 0U)
    {
        // 未标定前限制输出与目标同向，避免反向抖动
        if (s_aux_target_cps > 0.0f)
        {
            if (duty < 0.0f) duty = 0.0f;
            if (duty > 1.0f) duty = 1.0f;
        }
        else
        {
            if (duty > 0.0f) duty = 0.0f;
            if (duty < -1.0f) duty = -1.0f;
        }
    }
    else
    {
        if (duty > 1.0f) duty = 1.0f;
        else if (duty < -1.0f) duty = -1.0f;
    }

    // 抗积分饱和回退
    if (duty != duty_unsat)
    {
        s_aux_speed_integ -= (duty_unsat - duty);
        if (s_aux_speed_integ > AUX_SPEED_I_LIMIT)
        {
            s_aux_speed_integ = AUX_SPEED_I_LIMIT;
        }
        else if (s_aux_speed_integ < -AUX_SPEED_I_LIMIT)
        {
            s_aux_speed_integ = -AUX_SPEED_I_LIMIT;
        }
    }

    Aux_WriteSignedDuty(duty);
}

// 设置 RGB LED 颜色（C 板 PH12=红, PH11=绿, PH10=蓝，高电平点亮）
static void Led_SetRGB(uint8_t r, uint8_t g, uint8_t b)
{
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_12, (r != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_11, (g != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_10, (b != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

// 更新板载 RGB LED 状态指示：
// - PA0 按下期间：全灭
// - FAULT：红灯快闪（100 ms）
// - WAIT：黄灯慢闪（250 ms）
// - 运行且 3508 为 0% 挡：蓝灯常亮（PE11高/PE13低）或 紫灯常亮（PE11低/PE13高）
// - 运行且 3508 为 25%~200% 挡（1~5 挡）：绿灯（PE11高/PE13低）或 青灯（PE11低/PE13高）按挡位闪 1~5 下
static void Led_Update(uint32_t now_ms)
{
    // 按键按下时（低电平）立刻熄灭 LED
    if (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET)
    {
        Led_SetRGB(0U, 0U, 0U);
        return;
    }

    if (s_state == CTRL_STATE_FAULT)
    {
        uint8_t on = ((now_ms / 100U) % 2U == 0U) ? 1U : 0U;
        Led_SetRGB(on, 0U, 0U);
        return;
    }

    if (s_state == CTRL_STATE_WAIT)
    {
        uint8_t on = ((now_ms / 250U) % 2U == 0U) ? 1U : 0U;
        Led_SetRGB(on, on, 0U);
        return;
    }

    if (s_state == CTRL_STATE_DISABLED)
    {
        uint8_t on = ((now_ms / 500U) % 2U == 0U) ? 1U : 0U;
        Led_SetRGB(on, on, on);
        return;
    }

    // 正常运行态（MOVE / SETTLE / DWELL）
    if (s_speed_gear == 0U)
    {
        // 0% 静止挡：PE11高/PE13低=蓝灯常亮，PE11低/PE13高=紫灯常亮
        Led_SetRGB(s_dir_out_state, 0U, 1U);
    }
    else
    {
        // 1~5 挡（25%~200%）：每周期闪 s_speed_gear 下（亮120ms/灭120ms）后停顿600ms
        uint32_t blink_window_ms = (uint32_t)s_speed_gear * 240U;
        uint32_t cycle_ms = blink_window_ms + 600U;
        uint32_t phase = now_ms % cycle_ms;
        uint8_t on = ((phase < blink_window_ms) && ((phase % 240U) < 120U)) ? 1U : 0U;
        // PE11高/PE13低=绿灯，PE11低/PE13高=青灯（绿+蓝）
        Led_SetRGB(0U, on, (on != 0U && s_dir_out_state != 0U) ? 1U : 0U);
    }
}

// 初始化 PE9 (TIM1_CH1 PWM, 1 kHz)、PE11/PE13 方向输出、PC6/PI6 (TIM8 编码器) 及 RGB LED
static void Aux_OutputInit(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOI_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM8_CLK_ENABLE();

    // PH10(蓝)、PH11(绿)、PH12(红) 配置为推挽输出，默认熄灭
    gpio.Pin = GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = 0U;
    HAL_GPIO_Init(GPIOH, &gpio);
    Led_SetRGB(0U, 0U, 0U);

    // PC6 (TIM8_CH1) 与 PI6 (TIM8_CH2) 复用为正交编码器输入 (AF3，开上拉兼容开漏/推挽编码器)
    gpio.Pin = GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF3_TIM8;
    HAL_GPIO_Init(GPIOC, &gpio);
    HAL_GPIO_Init(GPIOI, &gpio);

    // TIM8 硬件正交编码器模式（模式 3：TI1 & TI2 双边沿 4 倍频计数，带数字滤波）
    TIM8->CR1 = 0U;
    TIM8->PSC = 0U;
    TIM8->ARR = 0xFFFFU;
    TIM8->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 |
                  (6U << TIM_CCMR1_IC1F_Pos) | (6U << TIM_CCMR1_IC2F_Pos);
    TIM8->CCER = 0U;
    TIM8->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;
    TIM8->CNT = 0U;
    TIM8->CR1 = TIM_CR1_CEN;

    // PE9 复用为 TIM1_CH1 (AF1)
    gpio.Pin = GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOE, &gpio);

    // PE11、PE13 配置为普通推挽输出
    gpio.Pin = GPIO_PIN_11 | GPIO_PIN_13;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = 0U;
    HAL_GPIO_Init(GPIOE, &gpio);

    // TIM1 时钟 168 MHz：PSC=16-1 -> 10.5 MHz，ARR=1050-1 -> 10 kHz PWM
    TIM1->CR1 = 0U;
    TIM1->PSC = PE9_PWM_PSC - 1U;
    TIM1->ARR = PE9_PWM_PERIOD - 1U;
    TIM1->CCR1 = 0U;
    TIM1->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM1->CCER = TIM_CCER_CC1E;
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

    s_enc_last_cnt = (uint16_t)TIM8->CNT;
    s_enc_accum = 0;
    s_aux_pid_ms = 0U;
    s_aux_preset_idx = 0U;
    s_aux_target_cps = 0.0f;
    s_aux_speed_cps = 0.0f;
    s_aux_prev_speed_cps = 0.0f;
    s_aux_speed_integ = 0.0f;
    s_aux_kp = AUX_SPEED_KP;
    s_aux_ki = AUX_SPEED_KI;
    s_aux_kd = AUX_SPEED_KD;
    s_dir_out_state = 0U;
    s_aux_enc_sign = 1;
    s_aux_cal_done = 0U;
    s_aux_estop = 0U;
    s_aux_cal_active = 0U;
    s_aux_cal_ms = 0U;
    s_aux_cal_accum = 0;
    s_aux_cal_result = 0U;
    s_aux_cal_last_delta = 0;
    Aux_WriteSignedDuty(0.0f);
}

// 读取 PA0 按键（低电平有效）并区分短按 / 中按 / 长按：
// - 按住 < KEY_MEDIUM_PRESS_MS (400 ms) 松手 -> KEY_EVENT_SHORT_PRESS（调 PE9 PWM 占空比）
// - 按住 400 ms ~ 1200 ms 松手              -> KEY_EVENT_MEDIUM_PRESS（翻转 PE11/PE13 电平）
// - 按住满 KEY_LONG_PRESS_MS (1200 ms) 立即 -> KEY_EVENT_LONG_PRESS（切 3508 速度挡位）
static KeyEvent_t Key_UpdateEvent(void)
{
    uint8_t pressed = (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET) ? 1U : 0U;

    if (s_key_cooldown_ms > 0U)
    {
        s_key_cooldown_ms--;
        if (pressed == 0U)
        {
            s_key_raw = 0U;
            s_key_stable = 0U;
            s_key_stable_ms = KEY_RELEASE_DEBOUNCE_MS;
        }
        return KEY_EVENT_NONE;
    }

    // 按下用 30 ms 消抖，松手用 80 ms 长消抖（防止按住期间触点抖动导致误判松手后再次触发长按或短按）
    uint16_t debounce_need = (pressed != 0U) ? KEY_DEBOUNCE_MS : KEY_RELEASE_DEBOUNCE_MS;

    if (pressed != s_key_raw)
    {
        s_key_raw = pressed;
        s_key_stable_ms = 0U;
    }
    else if (s_key_stable_ms < debounce_need)
    {
        s_key_stable_ms++;
    }

    if ((s_key_stable_ms >= debounce_need) && (s_key_stable != s_key_raw))
    {
        s_key_stable = s_key_raw;
        if (s_key_stable != 0U)
        {
            // 刚稳定按下
            s_key_hold_ms = 0U;
            s_key_long_fired = 0U;
            s_key_very_long_fired = 0U;
        }
        else
        {
            // 刚稳定松开：启动冷却期，若本次未触发过长按则按按住时长区分短按与中按
            uint32_t held = s_key_hold_ms;
            s_key_hold_ms = 0U;
            s_key_cooldown_ms = KEY_COOLDOWN_MS;
            if (s_key_long_fired == 0U)
            {
                if (held >= KEY_MEDIUM_PRESS_MS)
                {
                    return KEY_EVENT_MEDIUM_PRESS;
                }
                return KEY_EVENT_SHORT_PRESS;
            }
        }
    }

    if (s_key_stable != 0U)
    {
        if (s_key_hold_ms < KEY_VERY_LONG_PRESS_MS)
        {
            s_key_hold_ms++;
            if ((s_key_hold_ms >= KEY_LONG_PRESS_MS) && (s_key_long_fired == 0U))
            {
                s_key_long_fired = 1U;
                return KEY_EVENT_LONG_PRESS;
            }
            if ((s_key_hold_ms >= KEY_VERY_LONG_PRESS_MS) && (s_key_very_long_fired == 0U))
            {
                s_key_very_long_fired = 1U;
                return KEY_EVENT_VERY_LONG_PRESS;
            }
        }
    }

    return KEY_EVENT_NONE;
}

// 限幅
static float ClampF(float x, float lo, float hi)
{
    if (x > hi)
    {
        return hi;
    }
    if (x < lo)
    {
        return lo;
    }
    return x;
}

// 浮点电流转 int16，四舍五入并限幅
static int16_t FloatToRaw(float x)
{
    x = ClampF(x, -16384.0f, 16384.0f);
    if (x >= 0.0f)
    {
        return (int16_t)(x + 0.5f);
    }
    return (int16_t)(x - 0.5f);
}

// 根据温度计算电流限幅
static float CurrentLimit(uint8_t t1, uint8_t t2)
{
    float t = (t1 > t2) ? (float)t1 : (float)t2;

    if (t <= TEMP_DERATE_C)
    {
        return CURRENT_LIMIT;
    }
    if (t >= TEMP_FAULT_C)
    {
        return 0.0f;
    }
    return CURRENT_LIMIT * (TEMP_FAULT_C - t) / (TEMP_FAULT_C - TEMP_DERATE_C);
}

// 动态计算的 S 曲线参数（自动适配任意 TRAVEL_DISTANCE_M，避免短行程时匀速段为负）
static float s_prof_a;      // 有效最大加速度
static float s_prof_tj;     // 加加速段时间
static float s_prof_th;     // 恒加速度段时间
static float s_prof_ta;     // 整个加速段时间
static float s_prof_tc;     // 匀速段时间
static float s_prof_T;      // 单程总时间
static float s_prof_vmax;   // 实际可达峰值速度
static float s_prof_sa;     // 加速段位移

static void Profile_Init(void)
{
    const float D = TRAVEL_DISTANCE_M;
    const float J = MOVE_MAX_JERK_MPS3;
    float A = MOVE_MAX_ACCEL_MPS2;
    float vmax = MOVE_PEAK_SPEED_MPS;

    if (D <= 0.0f)
    {
        s_prof_a = 0.0f;
        s_prof_tj = 0.0f;
        s_prof_th = 0.0f;
        s_prof_ta = 0.0f;
        s_prof_tc = 0.0f;
        s_prof_T = 0.0f;
        s_prof_vmax = 0.0f;
        s_prof_sa = 0.0f;
        return;
    }

    float tj = A / J;
    float th = vmax / A - tj;
    if (th < 0.0f)
    {
        // 峰值速度较小，未达到最大加速度就完成加速
        tj = sqrtf(vmax / J);
        A = J * tj;
        th = 0.0f;
    }

    float ta = 2.0f * tj + th;
    float sa = 0.5f * vmax * ta;

    if (2.0f * sa <= D)
    {
        // 行程足够长，存在匀速段
        s_prof_a = A;
        s_prof_tj = tj;
        s_prof_th = th;
        s_prof_ta = ta;
        s_prof_vmax = vmax;
        s_prof_sa = sa;
        s_prof_tc = (D - 2.0f * sa) / vmax;
        s_prof_T = 2.0f * ta + s_prof_tc;
    }
    else
    {
        // 行程较短，无匀速段，自动降低峰值速度以精确匹配 TRAVEL_DISTANCE_M
        A = MOVE_MAX_ACCEL_MPS2;
        tj = A / J;
        float min_d_for_A = 2.0f * A * tj * tj;
        if (D >= min_d_for_A)
        {
            vmax = 0.5f * (-A * tj + sqrtf(A * A * tj * tj + 4.0f * A * D));
            th = vmax / A - tj;
            ta = 2.0f * tj + th;
        }
        else
        {
            tj = cbrtf(D / (2.0f * J));
            A = J * tj;
            th = 0.0f;
            ta = 2.0f * tj;
            vmax = J * tj * tj;
        }
        s_prof_a = A;
        s_prof_tj = tj;
        s_prof_th = th;
        s_prof_ta = ta;
        s_prof_vmax = vmax;
        s_prof_sa = 0.5f * D;
        s_prof_tc = 0.0f;
        s_prof_T = 2.0f * ta;
    }
}

// 加速段求值，0 <= t <= s_prof_ta
static void Profile_AccelEval(float t, float *s_out, float *v_out)
{
    const float A = s_prof_a;
    const float J = MOVE_MAX_JERK_MPS3;
    const float tj = s_prof_tj;
    const float th = s_prof_th;

    float s;
    float v;

    if (t <= 0.0f)
    {
        s = 0.0f;
        v = 0.0f;
    }
    else if (t < tj)
    {
        // 加加速度为正，加速度从 0 线性增大
        s = J * t * t * t / 6.0f;
        v = 0.5f * J * t * t;
    }
    else if (t < (tj + th))
    {
        // 恒定最大加速度
        float x = t - tj;
        float v1 = 0.5f * A * tj;
        float s1 = J * tj * tj * tj / 6.0f;
        s = s1 + v1 * x + 0.5f * A * x * x;
        v = v1 + A * x;
    }
    else
    {
        // 加加速度为负，加速度回到 0
        float x = t - (tj + th);
        float v1 = 0.5f * A * tj;
        float s1 = J * tj * tj * tj / 6.0f;
        float v2 = v1 + A * th;
        float s2 = s1 + v1 * th + 0.5f * A * th * th;
        s = s2 + v2 * x + 0.5f * A * x * x - J * x * x * x / 6.0f;
        v = v2 + A * x - 0.5f * J * x * x;
    }

    *s_out = s;
    *v_out = v;
}

// 限加加速度 S 曲线：输出 0~TRAVEL_DISTANCE_M 的位移和速度
static void Profile_Eval(float t, float *s_out, float *v_out)
{
    const float ta = s_prof_ta;
    const float tc = s_prof_tc;
    const float T = s_prof_T;
    const float vmax = s_prof_vmax;
    const float sa = s_prof_sa;
    const float D = TRAVEL_DISTANCE_M;

    float s;
    float v;

    if (t <= 0.0f)
    {
        s = 0.0f;
        v = 0.0f;
    }
    else if (t < ta)
    {
        Profile_AccelEval(t, &s, &v);
    }
    else if (t < (ta + tc))
    {
        // 匀速段
        s = sa + vmax * (t - ta);
        v = vmax;
    }
    else if (t < T)
    {
        // 减速段按剩余时间镜像加速段
        float remaining_s;
        Profile_AccelEval(T - t, &remaining_s, &v);
        s = D - remaining_s;
    }
    else
    {
        // 已到终点
        s = D;
        v = 0.0f;
    }

    *s_out = s;
    *v_out = v;
}

// 进入故障：电流归零并锁存，只能断电重启
static void Control_EnterFault(void)
{
    s_state = CTRL_STATE_FAULT;
    s_state_ms = 0;
    s_speed_integ = 0.0f;
    s_track_err_ms = 0;
    s_sync_fault_ms = 0;
}

// 重置运动过程，进入等待或按键断电状态
static void Control_ResetMotion(CtrlState_t state)
{
    s_state = state;
    s_state_ms = 0;
    s_ok_ms = 0;
    s_dir = 1.0f;
    s_leg_time_s = 0.0f;
    s_pos_ref_m = 0.0f;
    s_vel_ref_m = 0.0f;
    s_speed_integ = 0.0f;
    s_track_err_ms = 0;
    s_sync_fault_ms = 0;
    s_i_common = 0.0f;
    s_raw1 = 0;
    s_raw2 = 0;
}

// 开始新一轮循环，以当前位置为零点
// 注意：按按键启动前机构必须停在起点，否则无法保证 1.5 m 行程
static void Control_StartCycle(void)
{
    MotorSnapshot_t m[MOTOR_NUM];
    Motor_GetSnapshot(m);

    // 清除上电期间可能出现的丢帧标志
    Motor_ClearErrorFlags();

    s_home_counts[0] = m[0].total_angle;
    s_home_counts[1] = m[1].total_angle;
    s_home_valid = 1;

    s_dir = 1.0f;
    s_leg_time_s = 0.0f;

    s_pos_ref_m = 0.0f;
    s_vel_ref_m = 0.0f;
    s_pos_meas_m = 0.0f;
    s_vel_meas_mps = 0.0f;
    s_sync_err_m = 0.0f;
    s_sync_vel_mps = 0.0f;

    s_v1_f = 0.0f;
    s_v2_f = 0.0f;

    s_speed_integ = 0.0f;
    s_track_err_ms = 0;
    s_sync_fault_ms = 0;

    s_state_ms = 0;
    s_state = CTRL_STATE_MOVE;
}

// 1 kHz 控制主函数，在 TIM6 中断里调用
static void Control_Tick(void)
{
    uint32_t now = HAL_GetTick();
    MotorSnapshot_t m[MOTOR_NUM];

    // PA0 按键：
    // - 短按 (<400 ms)：循环切换编码电机目标速度 (0 -> 300 -> 750 -> 1500 -> 2250 -> 3000 -> 0 cnt/s)
    // - 中按 (400~1200 ms)：翻转编码电机正方向（PE11/PE13 极性）
    // - 长按 (>=1200 ms)：切换两个 3508 电机速度挡位 (0%, 25%, 50%, 100%, 150%, 200%)
    // - 超长按 (>=3000 ms)：3508 归为 0 挡
    KeyEvent_t key_evt = Key_UpdateEvent();
    if (key_evt == KEY_EVENT_SHORT_PRESS)
    {
        s_aux_cal_active = 0U;
        s_aux_estop = 0U;
        s_aux_preset_idx = (uint8_t)((s_aux_preset_idx + 1U) % AUX_SPEED_PRESET_COUNT);
        s_aux_target_cps = k_aux_target_presets[s_aux_preset_idx];
        if (s_aux_preset_idx == 0U)
        {
            s_aux_speed_integ = 0.0f;
        }
    }
    else if (key_evt == KEY_EVENT_MEDIUM_PRESS)
    {
        s_dir_out_state ^= 1U;
        if (s_aux_cal_done != 0U)
        {
            s_aux_enc_sign = (int8_t)(-s_aux_enc_sign);
        }
        s_aux_speed_integ = 0.0f;
    }
    else if (key_evt == KEY_EVENT_LONG_PRESS)
    {
        if (s_state != CTRL_STATE_FAULT)
        {
            s_speed_gear = (uint8_t)((s_speed_gear + 1U) % SPEED_GEAR_COUNT);
        }
    }
    else if (key_evt == KEY_EVENT_VERY_LONG_PRESS)
    {
        if (s_state != CTRL_STATE_FAULT)
        {
            s_speed_gear = 0U;
        }
    }

    // 更新 PE9 PWM 输出（含起步脉冲计时与回落）
    Aux_UpdatePwm();

    // 平滑更新当前速度倍率（停机/等待时直接对齐，运动中按斜率平滑过渡避免冲击）
    float target_scale = k_speed_gears[s_speed_gear];
    if ((s_state == CTRL_STATE_DISABLED) || (s_state == CTRL_STATE_WAIT) || (s_state == CTRL_STATE_FAULT))
    {
        s_speed_scale = target_scale;
    }
    else
    {
        float max_step = SPEED_SCALE_SLEW_RATE * CTRL_DT_S;
        float diff = target_scale - s_speed_scale;
        if (diff > max_step)
        {
            s_speed_scale += max_step;
        }
        else if (diff < -max_step)
        {
            s_speed_scale -= max_step;
        }
        else
        {
            s_speed_scale = target_scale;
        }
    }

    Motor_GetSnapshot(m);

    // 反馈超时判断
    uint8_t online1 = (uint8_t)(m[0].online &&
                                ((uint32_t)(now - m[0].last_update_ms) <= FEEDBACK_TIMEOUT_MS));
    uint8_t online2 = (uint8_t)(m[1].online &&
                                ((uint32_t)(now - m[1].last_update_ms) <= FEEDBACK_TIMEOUT_MS));

    // 反馈丢帧或温度过高都算故障条件
    uint8_t feedback_fault = (uint8_t)((!online1) || (!online2) ||
                                       (m[0].gap_error != 0U) || (m[1].gap_error != 0U));
    uint8_t overtemp = (uint8_t)((m[0].temperature >= TEMP_FAULT_C) ||
                                 (m[1].temperature >= TEMP_FAULT_C));

    // 相对循环零点计算位置
    float p1 = 0.0f;
    float p2 = 0.0f;
    if (s_home_valid)
    {
        p1 = MOTOR1_DIR_SIGN * (float)(m[0].total_angle - s_home_counts[0]) * INV_COUNTS_PER_METER;
        p2 = MOTOR2_DIR_SIGN * (float)(m[1].total_angle - s_home_counts[1]) * INV_COUNTS_PER_METER;
    }

    // 按机构正方向换算速度
    float v1 = MOTOR1_DIR_SIGN * (float)m[0].speed_rpm * RPM_TO_MPS;
    float v2 = MOTOR2_DIR_SIGN * (float)m[1].speed_rpm * RPM_TO_MPS;

    // 速度低通
    s_v1_f += VEL_LPF_ALPHA * (v1 - s_v1_f);
    s_v2_f += VEL_LPF_ALPHA * (v2 - s_v2_f);

    // 虚拟单电机状态：两个电机取平均
    s_pos_meas_m = 0.5f * (p1 + p2);
    s_vel_meas_mps = 0.5f * (s_v1_f + s_v2_f);
    s_sync_err_m = p1 - p2;
    s_sync_vel_mps = s_v1_f - s_v2_f;

    // 运行中检查两个电机各自的位置
    // 单侧卡死时平均值可能看起来正常，必须分开判断
    if ((s_state == CTRL_STATE_MOVE) ||
        (s_state == CTRL_STATE_SETTLE) ||
        (s_state == CTRL_STATE_DWELL))
    {
        // 任一电机超出软限位
        if ((p1 > (TRAVEL_DISTANCE_M + SOFT_LIMIT_MARGIN_M)) ||
            (p1 < -SOFT_LIMIT_MARGIN_M) ||
            (p2 > (TRAVEL_DISTANCE_M + SOFT_LIMIT_MARGIN_M)) ||
            (p2 < -SOFT_LIMIT_MARGIN_M))
        {
            Control_EnterFault();
        }

        // 两电机位置差过大，说明单侧打滑或卡死
        if (fabsf(s_sync_err_m) > SYNC_FAULT_M)
        {
            if (s_sync_fault_ms < SYNC_FAULT_MS)
            {
                s_sync_fault_ms++;
            }
            if (s_sync_fault_ms >= SYNC_FAULT_MS)
            {
                Control_EnterFault();
            }
        }
        else
        {
            s_sync_fault_ms = 0;
        }
    }
    else
    {
        s_sync_fault_ms = 0;
    }

    // 运行中出现反馈故障或过温，锁存故障
    if ((feedback_fault || overtemp) &&
        (s_state != CTRL_STATE_FAULT) && (s_state != CTRL_STATE_WAIT) &&
        (s_state != CTRL_STATE_DISABLED))
    {
        Control_EnterFault();
    }

    s_state_ms++;

    float i_common = 0.0f;
    float i_sync = 0.0f;
    float limit = CurrentLimit(m[0].temperature, m[1].temperature);
    uint8_t run = 0;

    // ===== 状态机 =====
    switch (s_state)
    {
    case CTRL_STATE_WAIT:
    {
        // 按键使能后要等反馈稳定、机构静止、温度不过高
        uint8_t still = (uint8_t)((fabsf(s_v1_f) < START_STILL_SPEED_MPS) &&
                                  (fabsf(s_v2_f) < START_STILL_SPEED_MPS));

        if (online1 && online2 && still &&
            m[0].temperature < TEMP_DERATE_C &&
            m[1].temperature < TEMP_DERATE_C)
        {
            if (s_ok_ms < START_DELAY_MS)
            {
                s_ok_ms++;
            }
            if (s_ok_ms >= START_DELAY_MS)
            {
                Control_StartCycle();
            }
        }
        else
        {
            s_ok_ms = 0;
        }
        s_pos_ref_m = 0.0f;
        s_vel_ref_m = 0.0f;
        break;
    }

    case CTRL_STATE_MOVE:
    {
        run = 1;
        // 按当前速度倍率缩放 S 曲线时间进度与目标速度（保证 1.5 m 行程与连续性不变）
        s_leg_time_s += CTRL_DT_S * s_speed_scale;

        float dist_now;
        float v_prof;
        Profile_Eval(s_leg_time_s, &dist_now, &v_prof);

        // 起点：正向从 0 出发，反向从 D 出发
        float leg_start = (s_dir > 0.0f) ? 0.0f : TRAVEL_DISTANCE_M;
        s_pos_ref_m = leg_start + s_dir * dist_now;
        s_vel_ref_m = s_dir * v_prof * s_speed_scale;

        // 跟踪误差长时间超限，说明机构卡住或桥接异常
        if (fabsf(s_pos_ref_m - s_pos_meas_m) > TRACK_ERROR_LIMIT_M)
        {
            if (s_track_err_ms < TRACK_ERROR_MS)
            {
                s_track_err_ms++;
            }
            if (s_track_err_ms >= TRACK_ERROR_MS)
            {
                Control_EnterFault();
                run = 0;
                s_vel_ref_m = 0.0f;
                break;
            }
        }
        else
        {
            s_track_err_ms = 0;
        }

        if (s_leg_time_s >= s_prof_T)
        {
            // 曲线走完，进入到点收敛
            s_pos_ref_m = (s_dir > 0.0f) ? TRAVEL_DISTANCE_M : 0.0f;
            s_vel_ref_m = 0.0f;
            s_state = CTRL_STATE_SETTLE;
            s_state_ms = 0;
            s_track_err_ms = 0;
        }
        break;
    }

    case CTRL_STATE_SETTLE:
        run = 1;
        s_pos_ref_m = (s_dir > 0.0f) ? TRAVEL_DISTANCE_M : 0.0f;
        s_vel_ref_m = 0.0f;

        // 误差过大直接故障
        if (fabsf(s_pos_ref_m - s_pos_meas_m) > TRACK_ERROR_LIMIT_M)
        {
            Control_EnterFault();
            run = 0;
            break;
        }

        // 位置和速度都进入容差才进入停留
        if ((fabsf(s_pos_ref_m - s_pos_meas_m) <= SETTLE_TOLERANCE_M) &&
            (fabsf(s_vel_meas_mps) <= SETTLE_SPEED_MPS))
        {
            // 不重置 s_state_ms，让端点总停留时间仍为 500 ms
            s_state = CTRL_STATE_DWELL;
        }
        else if (s_state_ms >= SETTLE_TIMEOUT_MS)
        {
            // 到不了位，不反向，直接故障
            Control_EnterFault();
            run = 0;
        }
        break;

    case CTRL_STATE_DWELL:
        run = 1;
        s_pos_ref_m = (s_dir > 0.0f) ? TRAVEL_DISTANCE_M : 0.0f;
        s_vel_ref_m = 0.0f;

        // 停留期间被推开太多，故障
        if (fabsf(s_pos_ref_m - s_pos_meas_m) > TRACK_ERROR_LIMIT_M)
        {
            Control_EnterFault();
            run = 0;
            break;
        }

        if (s_state_ms >= DWELL_TIME_MS)
        {
            // 停留结束，换向
            s_dir = -s_dir;
            s_leg_time_s = 0.0f;
            if (s_dir > 0.0f)
            {
                s_cycle_count++;
            }
            s_state = CTRL_STATE_MOVE;
            s_state_ms = 0;
            s_track_err_ms = 0;
        }
        break;

    case CTRL_STATE_DISABLED:
        // 按键断电，输出保持零
        run = 0;
        s_pos_ref_m = s_pos_meas_m;
        s_vel_ref_m = 0.0f;
        break;

    case CTRL_STATE_FAULT:
    default:
        // 故障锁存，输出保持零，必须断电重启
        run = 0;
        s_pos_ref_m = s_pos_meas_m;
        s_vel_ref_m = 0.0f;
        break;
    }

    // ===== 位置环 =====
    float v_cmd = 0.0f;
    if (run)
    {
        float pos_err = s_pos_ref_m - s_pos_meas_m;

        if ((s_state != CTRL_STATE_MOVE) && (fabsf(pos_err) <= POS_DEADBAND_M))
        {
            // 停止保持小死区，避免来回抖
            v_cmd = 0.0f;
        }
        else
        {
            v_cmd = s_vel_ref_m + POS_KP * pos_err;
        }
        v_cmd = ClampF(v_cmd, -SPEED_CMD_LIMIT, SPEED_CMD_LIMIT);
    }

    // ===== 速度环 =====
    if (run)
    {
        float v_err = v_cmd - s_vel_meas_mps;

        s_speed_integ += SPEED_KI * v_err * CTRL_DT_S;

        float i_unsat = SPEED_KP * v_err + s_speed_integ + SPEED_KF * v_cmd;
        i_common = ClampF(i_unsat, -limit, limit);

        // 饱和时回退积分，防止积分饱和
        if (i_common != i_unsat)
        {
            s_speed_integ -= (i_unsat - i_common);
        }
        s_speed_integ = ClampF(s_speed_integ, -SPEED_I_LIMIT, SPEED_I_LIMIT);
    }
    else
    {
        s_speed_integ = 0.0f;
    }

    // ===== 同步环 =====
    if (run)
    {
        // 小误差视为采样误差，不追
        float sync_err = s_sync_err_m;
        if (fabsf(sync_err) < SYNC_DEADBAND_M)
        {
            sync_err = 0.0f;
        }

        // 只用 PD：外部刚性连接时积分会顶死
        float d_unsat = SYNC_KP * sync_err + SYNC_KD * s_sync_vel_mps;
        i_sync = ClampF(d_unsat, -SYNC_OUT_LIMIT, SYNC_OUT_LIMIT);
    }

    // ===== 电流分配 =====
    float i1 = 0.0f;
    float i2 = 0.0f;
    if (run)
    {
        // 先按公共电流的剩余空间限制差动，避免损失公共推力
        float headroom = limit - fabsf(i_common);
        if (headroom < 0.0f)
        {
            headroom = 0.0f;
        }
        i_sync = ClampF(i_sync, -headroom, headroom);

        // 领先的电机减力，落后的电机加力
        i1 = i_common - i_sync;
        i2 = i_common + i_sync;
    }

    // 按各自安装方向换成原始电流指令
    s_raw1 = FloatToRaw(MOTOR1_DIR_SIGN * i1);
    s_raw2 = FloatToRaw(MOTOR2_DIR_SIGN * i2);
    s_i_common = i_common;

    // 每毫秒发送一次 0x200，电调不会超时
    Motor_SendCurrent(s_raw1, s_raw2);

    // 更新 RGB LED 状态指示
    Led_Update(now);

    // ===== 遥测 =====
    s_telem.pos_ref_m = s_pos_ref_m;
    s_telem.pos_meas_m = s_pos_meas_m;
    s_telem.vel_ref_mps = s_vel_ref_m;
    s_telem.vel_meas_mps = s_vel_meas_mps;
    s_telem.current_common = s_i_common;
    s_telem.current_cmd1 = s_raw1;
    s_telem.current_cmd2 = s_raw2;
    s_telem.sync_err_mm = s_sync_err_m * 1000.0f;
    s_telem.temp1_c = (float)m[0].temperature;
    s_telem.temp2_c = (float)m[1].temperature;
    s_telem.output_rpm = s_vel_meas_mps / WHEEL_CIRCUMFERENCE_M * 60.0f;
    s_telem.cycle_count = s_cycle_count;
    s_telem.state_ms = s_state_ms;
    s_telem.state = s_state;
    s_telem.online1 = online1;
    s_telem.online2 = online2;
    s_telem.speed_gear = s_speed_gear;
    s_telem.speed_scale = s_speed_scale;
    s_telem.pwm_duty = s_pwm_duty_now;
    s_telem.aux_target_cps = s_aux_target_cps;
    s_telem.aux_speed_cps = s_aux_speed_cps;
    s_telem.dir_out_state = s_dir_out_state;
    s_telem.aux_estop = s_aux_estop;
    s_telem.aux_enc_sign = s_aux_enc_sign;
}

// TIM6 1 kHz 中断
void TIM6_DAC_IRQHandler(void)
{
    if ((TIM6->SR & TIM_SR_UIF) != 0U)
    {
        // 写 0 清除更新标志
        TIM6->SR = 0U;
        Control_Tick();
    }
}

void Control_Init(void)
{
    memset(&s_telem, 0, sizeof(s_telem));

    // 开机直接进入等待反馈状态，反馈稳定后自动运行 3508（长按可切 0% 停转或切换速度挡位）
    s_state = CTRL_STATE_WAIT;
    s_state_ms = 0;
    s_ok_ms = 0;
    s_cycle_count = 0;
    s_track_err_ms = 0;
    s_sync_fault_ms = 0;
    s_home_valid = 0;
    s_dir = 1.0f;
    s_leg_time_s = 0.0f;
    s_speed_integ = 0.0f;
    s_i_common = 0.0f;
    s_raw1 = 0;
    s_raw2 = 0;
    Profile_Init();
    Aux_OutputInit();

    s_speed_gear = SPEED_GEAR_DEFAULT;
    s_speed_scale = k_speed_gears[s_speed_gear];
    s_telem.state = s_state;
    s_telem.speed_gear = s_speed_gear;
    s_telem.speed_scale = s_speed_scale;
    s_telem.pwm_duty = s_pwm_duty_now;
    s_telem.aux_target_cps = s_aux_target_cps;
    s_telem.aux_speed_cps = s_aux_speed_cps;
    s_telem.dir_out_state = s_dir_out_state;
    s_telem.aux_estop = s_aux_estop;
    s_telem.aux_enc_sign = s_aux_enc_sign;

    // 上电时若按键已按下，先要求松开后再响应下一次按下
    s_key_raw = (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
    s_key_stable = s_key_raw;
    s_key_stable_ms = KEY_RELEASE_DEBOUNCE_MS;
    s_key_cooldown_ms = 0U;
    s_key_hold_ms = 0U;
    s_key_long_fired = s_key_raw;
    s_key_very_long_fired = s_key_raw;

    // 打开 TIM6 时钟
    __HAL_RCC_TIM6_CLK_ENABLE();

    // APB1 定时器时钟 84 MHz，84 分频后 1 MHz
    TIM6->PSC = 84U - 1U;
    // 1000 计数 = 1 kHz
    TIM6->ARR = 1000U - 1U;
    TIM6->CNT = 0;
    // 产生一次更新事件，立即装载分频
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0;
    TIM6->DIER = TIM_DIER_UIE;
    TIM6->CR1 = TIM_CR1_CEN;

    // 控制环优先级低于 CAN 接收，高于串口
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
}

void Control_GetTelemetry(ControlTelemetry_t *out)
{
    // 拷贝期间关中断，避免拿到半新半旧的数据
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = s_telem;
    __set_PRIMASK(primask);
}

void Control_AuxSetTargetSpeed(float target_cps)
{
    if (target_cps > AUX_MAX_SPEED_CPS)
    {
        target_cps = AUX_MAX_SPEED_CPS;
    }
    else if (target_cps < -AUX_MAX_SPEED_CPS)
    {
        target_cps = -AUX_MAX_SPEED_CPS;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_aux_cal_active = 0U;
    s_aux_estop = 0U;
    s_aux_target_cps = target_cps;
    if (fabsf(target_cps) < 1.0f)
    {
        s_aux_preset_idx = 0U;
        s_aux_speed_integ = 0.0f;
    }
    __set_PRIMASK(primask);
}

void Control_AuxSetPid(float kp, float ki, float kd)
{
    if (kp < 0.0f) kp = 0.0f;
    if (ki < 0.0f) ki = 0.0f;
    if (kd < 0.0f) kd = 0.0f;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_aux_kp = kp;
    s_aux_ki = ki;
    s_aux_kd = kd;
    __set_PRIMASK(primask);
}

void Control_AuxGetPid(float *kp, float *ki, float *kd)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (kp != NULL) *kp = s_aux_kp;
    if (ki != NULL) *ki = s_aux_ki;
    if (kd != NULL) *kd = s_aux_kd;
    __set_PRIMASK(primask);
}

void Control_AuxEmergencyStop(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_aux_cal_active = 0U;
    s_aux_estop = 1U;
    s_aux_preset_idx = 0U;
    s_aux_target_cps = 0.0f;
    s_aux_speed_integ = 0.0f;
    Aux_WriteSignedDuty(0.0f);
    __set_PRIMASK(primask);
}

void Control_AuxStartCalib(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_aux_estop = 0U;
    s_aux_target_cps = 0.0f;
    s_aux_speed_integ = 0.0f;
    s_aux_cal_ms = 0U;
    s_aux_cal_accum = 0;
    s_aux_cal_result = 0U;
    s_aux_cal_active = 1U;
    __set_PRIMASK(primask);
}

void Control_AuxSetDirInvert(uint8_t inv)
{
    uint8_t new_state = (inv != 0U) ? 1U : 0U;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (s_dir_out_state != new_state)
    {
        s_dir_out_state = new_state;
        if (s_aux_cal_done != 0U)
        {
            s_aux_enc_sign = (int8_t)(-s_aux_enc_sign);
        }
        s_aux_speed_integ = 0.0f;
    }
    __set_PRIMASK(primask);
}

uint8_t Control_AuxToggleDirInvert(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_dir_out_state ^= 1U;
    if (s_aux_cal_done != 0U)
    {
        s_aux_enc_sign = (int8_t)(-s_aux_enc_sign);
    }
    s_aux_speed_integ = 0.0f;
    uint8_t res = s_dir_out_state;
    __set_PRIMASK(primask);
    return res;
}

uint8_t Control_AuxPollCalibResult(int8_t *enc_sign_out, int32_t *delta_out)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t res = s_aux_cal_result;
    if (res != 0U)
    {
        s_aux_cal_result = 0U;
        if (enc_sign_out != NULL) *enc_sign_out = s_aux_enc_sign;
        if (delta_out != NULL) *delta_out = s_aux_cal_last_delta;
    }
    __set_PRIMASK(primask);
    return res;
}
