#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdint.h>

// 电机数量
#define MOTOR_NUM 2

// ===== 机械参数（根据实际标定修改）=====
// M3508 P19 减速比
#define M3508_REDUCTION_RATIO   19.0f
// 转子每圈编码器计数（13 位）
#define M3508_ENCODER_CPR       8192.0f
// 摩擦轮直径，10 cm
#define WHEEL_DIAMETER_M        0.100f
// 摩擦轮周长
#define WHEEL_CIRCUMFERENCE_M   (3.14159265f * WHEEL_DIAMETER_M)

// 输出轴每圈编码器计数
#define COUNTS_PER_OUTPUT_REV   (M3508_ENCODER_CPR * M3508_REDUCTION_RATIO)
// 每米直线距离对应的转子编码器计数
#define COUNTS_PER_METER        (COUNTS_PER_OUTPUT_REV / WHEEL_CIRCUMFERENCE_M)
// 每计数的直线距离
#define INV_COUNTS_PER_METER    (1.0f / COUNTS_PER_METER)
// 转子 rpm 换算直线速度 m/s
#define RPM_TO_MPS              (WHEEL_CIRCUMFERENCE_M / (M3508_REDUCTION_RATIO * 60.0f))

// 相邻反馈帧最大允许间隔
// 超过该值说明丢帧太多，多圈角度可能已经无法正确解卷绕
// 4 ms 在 1.6 m/s 上限速度下仍小于半圈 (4096 计数)
#define MOTOR_MAX_FEEDBACK_GAP_MS 4U

// ===== 两个电机的安装方向 =====
// +1 表示该电机转子正转时机构向"正向"运动
// 两个电机镜像安装，所以符号相反
// 若整机运动方向相反，把两个宏同时取反
#define MOTOR1_DIR_SIGN (+1.0f)
#define MOTOR2_DIR_SIGN (-1.0f)

// 电机反馈数据
typedef struct
{
    int64_t  total_angle;      // 累计转子角度（编码器计数，已解卷绕）
    uint16_t last_angle;       // 上一次原始角度 0~8191
    int16_t  speed_rpm;        // 转子转速 rpm
    int16_t  current_raw;      // 实际电流原始值
    uint8_t  temperature;      // 温度 ℃
    uint32_t last_update_ms;   // 最后反馈时间
    uint8_t  online;           // 收到过反馈
    uint8_t  initialized;      // 解卷绕已初始化
    uint8_t  gap_error;        // 反馈间隔过长，多圈计数不可信
} Motor_t;

// 一次性拷贝出来的反馈快照，避免中断撕裂
typedef struct
{
    int64_t  total_angle;
    int16_t  speed_rpm;
    int16_t  current_raw;
    uint8_t  temperature;
    uint32_t last_update_ms;
    uint8_t  online;
    uint8_t  gap_error;
} MotorSnapshot_t;

extern Motor_t g_motor[MOTOR_NUM];

// 初始化 CAN 过滤器、启动 CAN、打开接收中断
void Motor_Init(void);

// 发送 0x200 电流帧，电流范围 -16384 ~ +16384
void Motor_SendCurrent(int16_t current_id1, int16_t current_id2);

// 拷贝两个电机的反馈快照（内部关中断保护）
void Motor_GetSnapshot(MotorSnapshot_t out[MOTOR_NUM]);

// 清除丢帧/多圈错误标志，只在重新建立零点时调用
void Motor_ClearErrorFlags(void);

#endif
