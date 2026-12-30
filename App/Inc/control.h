#ifndef __CONTROL_H
#define __CONTROL_H

#include <stdint.h>

// ===== 运动参数 =====
// 单程往返直线距离（单位：米 m，往前走该距离再往回走相等距离，直接改这个参数即可调幅度）
#define TRAVEL_DISTANCE_M        0.5f
// 匀速段峰值速度（原默认 1.65 m/s 的 25%）
#define MOVE_PEAK_SPEED_MPS      (1.65f * 0.25f)
// 加减速过程中的最大加速度
#define MOVE_MAX_ACCEL_MPS2      3.50f
// 加速度变化率上限，越小起停越柔和
#define MOVE_MAX_JERK_MPS3       40.0f
// 端点停留时间（从曲线结束开始计）
#define DWELL_TIME_MS            300U
// 按键使能后等待反馈稳定、机构静止的时间
#define START_DELAY_MS           200U
// PA0 按键按下消抖 / 松手消抖 / 松手后冷却时间（防长按抖动连触发、防松手误触短按）
#define KEY_DEBOUNCE_MS          30U
#define KEY_RELEASE_DEBOUNCE_MS  80U
#define KEY_COOLDOWN_MS          150U
// PA0 中按判定时间（400 ms ~ 1200 ms 松手为中按，切换 PE11/PE13 电平）
#define KEY_MEDIUM_PRESS_MS      400U
// PA0 长按判定时间（按住满 1200 ms 立即触发一次长按，切换 3508 速度挡位）
#define KEY_LONG_PRESS_MS        1200U
// PA0 超长按判定时间（按住满 3000 ms 立即将 3508 归为 0 挡）
#define KEY_VERY_LONG_PRESS_MS   3000U
// 3508 速度挡位数量（0%, 25%, 50%, 100%, 150%, 200%）
#define SPEED_GEAR_COUNT         6U
// 默认开机 3508 速度挡位索引（0 对应 0%，开机静止）
#define SPEED_GEAR_DEFAULT       0U
// 换挡时速度倍率平滑过渡速率（倍率/秒）
#define SPEED_SCALE_SLEW_RATE    2.0f
// PE9 (TIM1_CH1) PWM 计数器配置（168 MHz / 16 / 1050 = 10 kHz，符合 TB6612 推荐频率）
#define PE9_PWM_PSC              16U
#define PE9_PWM_PERIOD           1050U
// PC6 (TIM8_CH1) + PI6 (TIM8_CH2) 编码器速度闭环 PID 参数
// 速度归一化基准与目标速度限幅（单位：脉冲/秒 cnt/s，4倍频后）
#define AUX_MAX_SPEED_CPS        3000.0f
// PA0 短按循环切换的预设目标速度数量（0, 300, 750, 1500, 2250, 3000 cnt/s）
#define AUX_SPEED_PRESET_COUNT   6U
// 速度闭环更新周期 (ms)
#define AUX_PID_PERIOD_MS        10U
// 速度闭环 PID 初始参数（可通过串口 1 在线修改，按 AUX_MAX_SPEED_CPS 归一化）
#define AUX_DUTY_FF_BASE         0.00f
#define AUX_SPEED_KP             3.00f
#define AUX_SPEED_KI             6.00f
#define AUX_SPEED_KD             0.00f
#define AUX_SPEED_I_LIMIT        1.00f
#define AUX_VEL_LPF_ALPHA        0.35f
// 方向标定参数：以该占空比正向试转指定时间，自动判定编码器正负号
#define AUX_CALIB_DUTY           0.75f
#define AUX_CALIB_TIME_MS        400U
#define AUX_CALIB_MIN_PULSES     5
// 反馈超时判定
#define FEEDBACK_TIMEOUT_MS      10U
// 到点位置容差
#define SETTLE_TOLERANCE_M       0.003f
// 到点速度容差
#define SETTLE_SPEED_MPS         0.02f
// 到点收敛最长时间，超时视为故障
#define SETTLE_TIMEOUT_MS        300U
// 停止保持时的位置死区
#define POS_DEADBAND_M           0.0005f
// 启动前认定机构静止的速度阈值
#define START_STILL_SPEED_MPS    0.02f

// ===== 安全保护 =====
// 运动中允许的最大跟踪误差，持续超限则故障
#define TRACK_ERROR_LIMIT_M      0.060f
#define TRACK_ERROR_MS           300U
// 位置软限位，任一电机超出 0~150 cm 范围该余量则故障
#define SOFT_LIMIT_MARGIN_M      0.020f
// 两电机位置差超过该值并持续一段时间，说明单侧打滑或卡死
#define SYNC_FAULT_M             0.050f
#define SYNC_FAULT_MS            300U

// 限加加速度 S 曲线：加速度按 jerk 从 0 渐增，保持后再回到 0
#define MOVE_JERK_TIME_S         (MOVE_MAX_ACCEL_MPS2 / MOVE_MAX_JERK_MPS3)
#define MOVE_ACCEL_TIME_S        (MOVE_PEAK_SPEED_MPS / MOVE_MAX_ACCEL_MPS2 + MOVE_JERK_TIME_S)
#define MOVE_ACCEL_HOLD_S        (MOVE_ACCEL_TIME_S - 2.0f * MOVE_JERK_TIME_S)
#define MOVE_ACCEL_DISTANCE_M    (0.5f * MOVE_PEAK_SPEED_MPS * MOVE_ACCEL_TIME_S)
#define MOVE_CRUISE_DISTANCE_M   (TRAVEL_DISTANCE_M - 2.0f * MOVE_ACCEL_DISTANCE_M)
#define MOVE_CRUISE_TIME_S       (MOVE_CRUISE_DISTANCE_M / MOVE_PEAK_SPEED_MPS)
#define LEG_TIME_S               (2.0f * MOVE_ACCEL_TIME_S + MOVE_CRUISE_TIME_S)

// ===== 位置环 =====
// 位置误差 1 mm 输出 0.03 m/s 速度修正
#define POS_KP                   30.0f

// ===== 速度环 =====
#define SPEED_KP                 25000.0f
#define SPEED_KI                 40000.0f
// 速度前馈，减小稳态误差
#define SPEED_KF                 800.0f
#define SPEED_I_LIMIT            6000.0f
// 速度给定限幅（覆盖最高 200% 挡位）
#define SPEED_CMD_LIMIT          (MOVE_PEAK_SPEED_MPS * 2.0f * 1.2f)
// 速度反馈一阶低通系数
#define VEL_LPF_ALPHA            0.5f

// ===== 同步环 =====
// 两个电机外部刚性连接，位置差不可能完全消除
// 只用 PD，不用积分，避免积分顶死产生长期对顶电流
#define SYNC_KP                  100000.0f
#define SYNC_KD                  8000.0f
// 小于该位置差认为在采样误差范围内
#define SYNC_DEADBAND_M          0.001f
#define SYNC_OUT_LIMIT           2000.0f

// ===== 电流与温度保护 =====
// 单电机电流限幅，16384 对应 20 A
#define CURRENT_LIMIT            9000.0f
// 超过该温度开始降额
#define TEMP_DERATE_C            70.0f
// 超过该温度进入故障，故障锁存
#define TEMP_FAULT_C             85.0f

// 控制状态
// 注意：FAULT 是锁存状态，必须断电重启才能清除
typedef enum
{
    CTRL_STATE_WAIT = 0,   // 等待反馈
    CTRL_STATE_MOVE,       // 按 S 形曲线运动
    CTRL_STATE_SETTLE,     // 到点后位置收敛
    CTRL_STATE_DWELL,      // 端点停留
    CTRL_STATE_FAULT,      // 故障，电流归零并锁存
    CTRL_STATE_DISABLED    // 按键断电，电流归零
} CtrlState_t;

// 调试用的遥测数据
typedef struct
{
    float pos_ref_m;          // 位置给定
    float pos_meas_m;         // 实际位置（编码器推算）
    float vel_ref_mps;        // 速度给定
    float vel_meas_mps;       // 实际速度
    float current_common;     // 公共电流指令
    int16_t current_cmd1;     // ID1 最终电流指令
    int16_t current_cmd2;     // ID2 最终电流指令
    float sync_err_mm;        // 两电机位置差，mm
    float temp1_c;            // ID1 温度
    float temp2_c;            // ID2 温度
    float output_rpm;         // 机构折算输出转速
    uint32_t cycle_count;     // 已完成往返次数
    uint32_t state_ms;        // 当前状态计时
    CtrlState_t state;        // 当前状态
    uint8_t online1;          // ID1 在线
    uint8_t online2;          // ID2 在线
    uint8_t speed_gear;       // 当前 3508 速度挡位索引 0~5
    float speed_scale;        // 当前 3508 速度倍率（0.0 ~ 2.0）
    float pwm_duty;           // 当前 PE9 实时输出 PWM 占空比（-1.0 ~ 1.0，符号表示方向）
    float aux_target_cps;     // 编码电机目标转速（cnt/s，4倍频，带符号）
    float aux_speed_cps;      // PC6/PI6 编码器实测转速（cnt/s，4倍频，带符号）
    uint8_t dir_out_state;    // 正方向极性翻转标志：0=正常，1=反向
    uint8_t aux_estop;        // 编码电机急停状态：1=已急停
    int8_t aux_enc_sign;      // 编码器方向符号：+1 或 -1
} ControlTelemetry_t;

// 初始化 1 kHz 控制定时器
void Control_Init(void);

// 拷贝遥测数据，主循环调用
void Control_GetTelemetry(ControlTelemetry_t *out);

// ===== 编码电机上位机控制接口（线程/中断安全） =====
void Control_AuxSetTargetSpeed(float target_cps);
void Control_AuxSetPid(float kp, float ki, float kd);
void Control_AuxGetPid(float *kp, float *ki, float *kd);
void Control_AuxEmergencyStop(void);
void Control_AuxStartCalib(void);
void Control_AuxSetDirInvert(uint8_t inv);
uint8_t Control_AuxToggleDirInvert(void);
// 查询标定结果：0=未完成/空闲，1=成功，2=失败（读取后自动清除状态）
uint8_t Control_AuxPollCalibResult(int8_t *enc_sign_out, int32_t *delta_out);

#endif
