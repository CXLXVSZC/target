#include "motor.h"
#include "can.h"
#include "main.h"

#include <string.h>

// 两个电机的反馈数据
Motor_t g_motor[MOTOR_NUM];

// 配置一个只接收指定标准帧 ID 的过滤器
static HAL_StatusTypeDef Motor_ConfigFilter(uint32_t bank, uint32_t std_id)
{
    CAN_FilterTypeDef filter = {0};

    filter.FilterBank = bank;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    // 标准帧 ID 在 32 位过滤器的高 16 位 bit15:5
    filter.FilterIdHigh = (uint16_t)((std_id << 5) & 0xFFFFU);
    filter.FilterIdLow = 0;
    filter.FilterMaskIdHigh = (uint16_t)((0x7FFU << 5) & 0xFFFFU);
    filter.FilterMaskIdLow = 0;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14;

    return HAL_CAN_ConfigFilter(&hcan1, &filter);
}

// 解析一帧 C620 反馈
static void Motor_Parse(Motor_t *m, const uint8_t *data)
{
    // 原始机械角度 0~8191
    uint16_t angle = ((uint16_t)data[0] << 8) | data[1];
    // 转子转速 rpm
    int16_t rpm = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    // 实际电流原始值
    int16_t cur = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
    // 温度
    uint8_t temp = data[6];

    uint32_t now = HAL_GetTick();
    uint32_t gap = now - m->last_update_ms;

    if (!m->initialized)
    {
        // 第一帧只记录角度，不累计
        m->last_angle = angle;
        m->initialized = 1;
    }
    else if (gap > MOTOR_MAX_FEEDBACK_GAP_MS)
    {
        // 丢帧太久，多圈角度可能已经错圈
        // 标记故障，并重新同步角度基准
        m->gap_error = 1;
        m->last_angle = angle;
    }
    else
    {
        int32_t delta = (int32_t)angle - (int32_t)m->last_angle;
        // 处理 0/8191 回绕
        if (delta > 4096)
        {
            delta -= 8192;
        }
        else if (delta < -4096)
        {
            delta += 8192;
        }
        m->last_angle = angle;
        m->total_angle += delta;
    }

    m->speed_rpm = rpm;
    m->current_raw = cur;
    m->temperature = temp;
    m->last_update_ms = now;
    m->online = 1;
}


// HAL 收到 CAN 帧的回调
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) != HAL_OK)
    {
        return;
    }

    // 只处理标准数据帧
    if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA)
    {
        return;
    }
    if (header.DLC < 7)
    {
        return;
    }

    // 0x201 是 ID1，0x202 是 ID2
    if (header.StdId == 0x201)
    {
        Motor_Parse(&g_motor[0], data);
    }
    else if (header.StdId == 0x202)
    {
        Motor_Parse(&g_motor[1], data);
    }
}

void Motor_Init(void)
{
    memset(g_motor, 0, sizeof(g_motor));

    // 过滤器 0：0x201；过滤器 1：0x202
    if (Motor_ConfigFilter(0, 0x201) != HAL_OK)
    {
        Error_Handler();
    }
    if (Motor_ConfigFilter(1, 0x202) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_CAN_Start(&hcan1) != HAL_OK)
    {
        Error_Handler();
    }

    // 打开 RX FIFO0 新消息中断
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    {
        Error_Handler();
    }

}

// 发送 0x200 控制帧：ID1 在前两字节，ID2 在第 3、4 字节
void Motor_SendCurrent(int16_t current_id1, int16_t current_id2)
{
    CAN_TxHeaderTypeDef tx = {0};
    uint8_t data[8] = {0};
    uint32_t mailbox;

    uint16_t c1 = (uint16_t)current_id1;
    uint16_t c2 = (uint16_t)current_id2;

    data[0] = (uint8_t)(c1 >> 8);
    data[1] = (uint8_t)(c1 & 0xFFU);
    data[2] = (uint8_t)(c2 >> 8);
    data[3] = (uint8_t)(c2 & 0xFFU);
    // ID3、ID4 不接电机，保持 0
    data[4] = 0;
    data[5] = 0;
    data[6] = 0;
    data[7] = 0;

    tx.StdId = 0x200;
    tx.ExtId = 0;
    tx.IDE = CAN_ID_STD;
    tx.RTR = CAN_RTR_DATA;
    tx.DLC = 8;
    tx.TransmitGlobalTime = DISABLE;

    // 邮箱满时直接丢弃，下一毫秒会再发
    (void)HAL_CAN_AddTxMessage(&hcan1, &tx, data, &mailbox);
}

void Motor_GetSnapshot(MotorSnapshot_t out[MOTOR_NUM])
{
    // 防止 int64 读取被 CAN 中断打断
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    for (uint8_t i = 0; i < MOTOR_NUM; i++)
    {
        out[i].total_angle = g_motor[i].total_angle;
        out[i].speed_rpm = g_motor[i].speed_rpm;
        out[i].current_raw = g_motor[i].current_raw;
        out[i].temperature = g_motor[i].temperature;
        out[i].last_update_ms = g_motor[i].last_update_ms;
        out[i].online = g_motor[i].online;
        out[i].gap_error = g_motor[i].gap_error;
    }

    __set_PRIMASK(primask);
}

void Motor_ClearErrorFlags(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    for (uint8_t i = 0; i < MOTOR_NUM; i++)
    {
        g_motor[i].gap_error = 0;
    }

    __set_PRIMASK(primask);
}
