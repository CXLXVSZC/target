#include "debug.h"
#include "main.h"
#include "usart.h"
#include "control.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// 发送模式：
// 0：正常 12 通道 3508 遥测，DMA (JustFloat)
// 1：4 通道 JustFloat 测试，阻塞，100 Hz
// 2：12 通道 3508 遥测，阻塞，100 Hz
// 3：编码电机 PID 遥测 + 串口 1 上位机指令接收（默认）
#define DEBUG_JUSTFLOAT_TEST 3

// 模式 3 下 VOFA+ 协议选择：
// 1：FireWater 文本协议（推荐！波形与“收到”文本回复完美共存，VOFA+ 数据引擎选 FireWater）
// 0：JustFloat 二进制协议（VOFA+ 数据引擎选 JustFloat）
#define DEBUG_VOFA_FIREWATER 1

// 遥测周期：50 ms，20 Hz（9600 波特率下约 960 B/s，留足回执带宽不堵串口）
#define DEBUG_PERIOD_MS   50U
#define DEBUG_CHANNELS    12U
#define DEBUG_FRAME_BYTES (DEBUG_CHANNELS * 4U + 4U)

// 4 通道 / FireWater 遥测周期：50 ms，20 Hz（适配 9600 波特率）
#define TEST_PERIOD_MS    50U
#define TEST_CHANNELS     4U
#define TEST_FRAME_BYTES  (TEST_CHANNELS * 4U + 4U)

// 串口 1 接收缓冲区与帧尾超时（即使上位机未勾选“发送新行”也能自动解析）
#define RX_RING_SIZE      128U
#define CMD_LINE_MAX      64U
#define CMD_IDLE_TIMEOUT  50U

// JustFloat 帧尾 0x7F800000 小端
static const uint8_t s_frame_tail[4] = {0x00, 0x00, 0x80, 0x7F};

static uint8_t s_tx_buf[DEBUG_FRAME_BYTES];
static uint32_t s_last_ms;

// ===== 串口 1 指令接收（中断环形缓冲 + 主循环解析） =====
static uint8_t s_rx_inited = 0U;
static uint8_t s_rx_byte = 0U;
static volatile uint8_t s_rx_ring[RX_RING_SIZE];
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;
static char s_cmd_line[CMD_LINE_MAX];
static uint16_t s_cmd_len = 0U;
static uint32_t s_cmd_last_rx_ms = 0U;

static void Debug_StartRxIT(void)
{
    if (s_rx_inited == 0U)
    {
        s_rx_inited = 1U;
        (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1U);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        uint16_t next = (uint16_t)((s_rx_head + 1U) % RX_RING_SIZE);
        if (next != s_rx_tail)
        {
            s_rx_ring[s_rx_head] = s_rx_byte;
            s_rx_head = next;
        }
        (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1U);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1U);
    }
}

// 不依赖 _printf_float 的轻量浮点格式化（保留 2 位小数）
static void FmtFloat2(float val, char *out, size_t out_size)
{
    if (out_size == 0U)
    {
        return;
    }
    int neg = 0;
    if (val < 0.0f)
    {
        neg = 1;
        val = -val;
    }
    int32_t scaled = (int32_t)(val * 100.0f + 0.5f);
    int32_t ipart = scaled / 100;
    int32_t fpart = scaled % 100;
    if (neg && (scaled != 0))
    {
        (void)snprintf(out, out_size, "-%ld.%02ld", (long)ipart, (long)fpart);
    }
    else
    {
        (void)snprintf(out, out_size, "%ld.%02ld", (long)ipart, (long)fpart);
    }
}

static void Debug_SendText(const char *msg)
{
    if (msg == NULL)
    {
        return;
    }
    size_t len = strlen(msg);
    if (len > 0U)
    {
        (void)HAL_UART_Transmit(&huart1, (uint8_t *)msg, (uint16_t)len, 150U);
    }
}

// 跳过前导空格/冒号/等号/逗号，解析浮点数
static uint8_t ParseFloatAfter(const char *s, float *out_val, const char **next_ptr)
{
    while ((*s == ' ') || (*s == '\t') || (*s == '=') || (*s == ':') || (*s == ','))
    {
        s++;
    }
    char *end = NULL;
    float v = strtof(s, &end);
    if ((end == s) || !isfinite(v))
    {
        return 0U;
    }
    *out_val = v;
    if (next_ptr != NULL)
    {
        *next_ptr = end;
    }
    return 1U;
}

static void Debug_HandleCommand(char *line)
{
    // 去首尾空白
    while ((*line == ' ') || (*line == '\t'))
    {
        line++;
    }
    size_t len = strlen(line);
    while ((len > 0U) && ((line[len - 1U] == ' ') || (line[len - 1U] == '\t')))
    {
        line[--len] = '\0';
    }
    if (len == 0U)
    {
        return;
    }

    // 统一转大写便于匹配
    char up[CMD_LINE_MAX];
    size_t i = 0U;
    for (; (i < len) && (i < (CMD_LINE_MAX - 1U)); i++)
    {
        up[i] = (char)toupper((unsigned char)line[i]);
    }
    up[i] = '\0';

    char reply[128];
    char f1[20], f2[20], f3[20];

    // 1. 急停指令：STOP / ESTOP / S
    if ((strcmp(up, "STOP") == 0) || (strcmp(up, "ESTOP") == 0) || (strcmp(up, "S") == 0))
    {
        Control_AuxEmergencyStop();
        Debug_SendText("收到: 急停\r\n");
        return;
    }

    // 2. 自动标定方向指令：CAL / CALIB
    if ((strcmp(up, "CAL") == 0) || (strcmp(up, "CALIB") == 0))
    {
        Control_AuxStartCalib();
        Debug_SendText("收到: 开始标定方向\r\n");
        return;
    }

    // 3. 方向极性设置/翻转：DIR / DIR=0 / DIR=1
    if (strncmp(up, "DIR", 3U) == 0)
    {
        float dv = 0.0f;
        uint8_t dir_state = 0U;
        if (ParseFloatAfter(up + 3U, &dv, NULL) != 0U)
        {
            dir_state = (dv != 0.0f) ? 1U : 0U;
            Control_AuxSetDirInvert(dir_state);
        }
        else
        {
            dir_state = Control_AuxToggleDirInvert();
        }
        (void)snprintf(reply, sizeof(reply), "收到: 方向=%u\r\n", (unsigned)dir_state);
        Debug_SendText(reply);
        return;
    }

    // 4. 目标速度指令：SPD=<v> / SPEED=<v> / V=<v>
    if ((strncmp(up, "SPEED", 5U) == 0) || (strncmp(up, "SPD", 3U) == 0) ||
        ((up[0] == 'V') && ((up[1] == '=') || (up[1] == ':') || (up[1] == ' ') ||
                            (up[1] == '-') || (up[1] == '+') || isdigit((unsigned char)up[1]))))
    {
        const char *arg = (strncmp(up, "SPEED", 5U) == 0) ? (up + 5U)
                        : ((strncmp(up, "SPD", 3U) == 0) ? (up + 3U) : (up + 1U));
        float target = 0.0f;
        if (ParseFloatAfter(arg, &target, NULL) != 0U)
        {
            Control_AuxSetTargetSpeed(target);
            ControlTelemetry_t t;
            Control_GetTelemetry(&t);
            FmtFloat2(target, f1, sizeof(f1));
            (void)snprintf(reply, sizeof(reply), "收到: 目标速度=%s cnt/s\r\n", f1);
            Debug_SendText(reply);
        }
        else
        {
            Debug_SendText("收到: 速度参数格式错误\r\n");
        }
        return;
    }

    // 5. 一次调三个 PID：PID=<kp>,<ki>,<kd>
    if (strncmp(up, "PID", 3U) == 0)
    {
        float kp = 0.0f, ki = 0.0f, kd = 0.0f;
        const char *p = up + 3U;
        if ((ParseFloatAfter(p, &kp, &p) != 0U) &&
            (ParseFloatAfter(p, &ki, &p) != 0U) &&
            (ParseFloatAfter(p, &kd, &p) != 0U))
        {
            Control_AuxSetPid(kp, ki, kd);
            FmtFloat2(kp, f1, sizeof(f1));
            FmtFloat2(ki, f2, sizeof(f2));
            FmtFloat2(kd, f3, sizeof(f3));
            (void)snprintf(reply, sizeof(reply), "收到: KP=%s KI=%s KD=%s\r\n", f1, f2, f3);
            Debug_SendText(reply);
        }
        else
        {
            Debug_SendText("收到: PID格式应为 PID=kp,ki,kd\r\n");
        }
        return;
    }

    // 6. 单独调 KP / KI / KD（也支持 P= / I= / D=）
    if ((strncmp(up, "KP", 2U) == 0) || (strncmp(up, "KI", 2U) == 0) || (strncmp(up, "KD", 2U) == 0) ||
        (((up[0] == 'P') || (up[0] == 'I') || (up[0] == 'D')) &&
         ((up[1] == '=') || (up[1] == ':') || (up[1] == ' '))))
    {
        float kp = 0.0f, ki = 0.0f, kd = 0.0f;
        Control_AuxGetPid(&kp, &ki, &kd);
        const char *arg = ((up[0] == 'K') ? (up + 2U) : (up + 1U));
        char which = (up[0] == 'K') ? up[1] : up[0];
        float val = 0.0f;
        if (ParseFloatAfter(arg, &val, NULL) != 0U)
        {
            if (which == 'P') kp = val;
            else if (which == 'I') ki = val;
            else if (which == 'D') kd = val;
            Control_AuxSetPid(kp, ki, kd);
            FmtFloat2(kp, f1, sizeof(f1));
            FmtFloat2(ki, f2, sizeof(f2));
            FmtFloat2(kd, f3, sizeof(f3));
            (void)snprintf(reply, sizeof(reply), "收到: KP=%s KI=%s KD=%s\r\n", f1, f2, f3);
            Debug_SendText(reply);
        }
        else
        {
            Debug_SendText("收到: PID参数格式错误\r\n");
        }
        return;
    }

    // 7. 查询当前参数：GET / ?
    if ((strcmp(up, "GET") == 0) || (strcmp(up, "?") == 0))
    {
        float kp = 0.0f, ki = 0.0f, kd = 0.0f;
        Control_AuxGetPid(&kp, &ki, &kd);
        FmtFloat2(kp, f1, sizeof(f1));
        FmtFloat2(ki, f2, sizeof(f2));
        FmtFloat2(kd, f3, sizeof(f3));
        (void)snprintf(reply, sizeof(reply), "收到: KP=%s KI=%s KD=%s\r\n", f1, f2, f3);
        Debug_SendText(reply);
        return;
    }

    // 未知指令也给回执，方便确认串口收到
    Debug_SendText("收到: 未知指令(支持 SPD/PID/KP/KI/KD/CAL/DIR/STOP/GET)\r\n");
}

static void Debug_ProcessRx(uint32_t now_ms)
{
    Debug_StartRxIT();

    // 检查是否有标定完成事件，主动回报
    int8_t enc_sign = 1;
    int32_t cal_delta = 0;
    uint8_t cal_res = Control_AuxPollCalibResult(&enc_sign, &cal_delta);
    if (cal_res == 1U)
    {
        char msg[96];
        (void)snprintf(msg, sizeof(msg), "收到: 标定完成, 编码器符号=%+d (脉冲=%ld)\r\n",
                       (int)enc_sign, (long)cal_delta);
        Debug_SendText(msg);
    }
    else if (cal_res == 2U)
    {
        Debug_SendText("收到: 标定失败, 未检测到编码器脉冲\r\n");
    }

    while (s_rx_tail != s_rx_head)
    {
        uint8_t c = s_rx_ring[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1U) % RX_RING_SIZE);
        s_cmd_last_rx_ms = now_ms;

        if ((c == '\r') || (c == '\n') || (c == ';'))
        {
            if (s_cmd_len > 0U)
            {
                s_cmd_line[s_cmd_len] = '\0';
                Debug_HandleCommand(s_cmd_line);
                s_cmd_len = 0U;
            }
        }
        else if (s_cmd_len < (CMD_LINE_MAX - 1U))
        {
            s_cmd_line[s_cmd_len++] = (char)c;
        }
    }

    // 若上位机未发送换行符，超过 CMD_IDLE_TIMEOUT (50 ms) 无新字节则自动提交解析
    if ((s_cmd_len > 0U) && ((uint32_t)(now_ms - s_cmd_last_rx_ms) >= CMD_IDLE_TIMEOUT))
    {
        s_cmd_line[s_cmd_len] = '\0';
        Debug_HandleCommand(s_cmd_line);
        s_cmd_len = 0U;
    }
}

#if DEBUG_JUSTFLOAT_TEST == 1
// 4 通道 JustFloat 测试
void Debug_Task(void)
{
    uint32_t now = HAL_GetTick();
    Debug_ProcessRx(now);

    if ((uint32_t)(now - s_last_ms) < TEST_PERIOD_MS)
    {
        return;
    }
    s_last_ms = now;

    float t = (float)now * 0.001f;

    float ch[TEST_CHANNELS];
    ch[0] = t;
    ch[1] = 10.0f * sinf(6.2831853f * t);
    ch[2] = 10.0f * cosf(6.2831853f * t);
    ch[3] = (float)((now / TEST_PERIOD_MS) % 100U);

    uint8_t *p = s_tx_buf;
    for (uint32_t i = 0; i < TEST_CHANNELS; i++)
    {
        memcpy(p, &ch[i], 4);
        p += 4;
    }
    memcpy(p, s_frame_tail, 4);

    (void)HAL_UART_Transmit(&huart1, s_tx_buf, (uint16_t)TEST_FRAME_BYTES, 10U);
}
#elif DEBUG_JUSTFLOAT_TEST == 3
// 编码电机 PID 遥测（100 Hz）+ 串口 1 指令控制
// 通道 0：目标速度 (cnt/s)
// 通道 1：当前实测速度 (cnt/s)
// 通道 2：当前 PWM 输出占空比 (%，带符号)
void Debug_Task(void)
{
    uint32_t now = HAL_GetTick();
    Debug_ProcessRx(now);

    if ((uint32_t)(now - s_last_ms) < TEST_PERIOD_MS)
    {
        return;
    }
    s_last_ms = now;

    ControlTelemetry_t t;
    Control_GetTelemetry(&t);

#if DEBUG_VOFA_FIREWATER == 1
    // FireWater 格式：target,actual,duty\r\n
    char s0[20], s1[20], s2[20];
    char line[72];
    FmtFloat2(t.aux_target_cps, s0, sizeof(s0));
    FmtFloat2(t.aux_speed_cps, s1, sizeof(s1));
    FmtFloat2(t.pwm_duty * 100.0f, s2, sizeof(s2));
    int n = snprintf(line, sizeof(line), "%s,%s,%s\r\n", s0, s1, s2);
    if (n > 0)
    {
        (void)HAL_UART_Transmit(&huart1, (uint8_t *)line, (uint16_t)n, 80U);
    }
#else
    float ch[TEST_CHANNELS];
    ch[0] = t.aux_target_cps;
    ch[1] = t.aux_speed_cps;
    ch[2] = t.pwm_duty * 100.0f;
    ch[3] = (float)t.aux_estop;

    uint8_t *p = s_tx_buf;
    for (uint32_t i = 0; i < TEST_CHANNELS; i++)
    {
        memcpy(p, &ch[i], 4);
        p += 4;
    }
    memcpy(p, s_frame_tail, 4);

    (void)HAL_UART_Transmit(&huart1, s_tx_buf, (uint16_t)TEST_FRAME_BYTES, 10U);
#endif
}
#else
// 12 通道 3508 遥测
void Debug_Task(void)
{
    uint32_t now = HAL_GetTick();
    Debug_ProcessRx(now);

    if ((uint32_t)(now - s_last_ms) < DEBUG_PERIOD_MS)
    {
        return;
    }

#if DEBUG_JUSTFLOAT_TEST == 0
    // DMA 发送，上一帧还没发完就跳过
    if (huart1.gState != HAL_UART_STATE_READY)
    {
        return;
    }
#endif

    s_last_ms = now;

    ControlTelemetry_t t;
    Control_GetTelemetry(&t);

    float ch[DEBUG_CHANNELS];

    // 顺序与 VOFA+ 通道配置一致
    ch[0] = t.pos_ref_m;                 // 位置给定 m
    ch[1] = t.pos_meas_m;                // 实际位置（编码器推算）
    ch[2] = t.vel_ref_mps;               // 速度给定 m/s
    ch[3] = t.vel_meas_mps;              // 实际速度 m/s
    ch[4] = t.current_common;            // 公共电流
    ch[5] = (float)t.current_cmd1;       // ID1 电流指令
    ch[6] = (float)t.current_cmd2;       // ID2 电流指令
    ch[7] = t.sync_err_mm;               // 同步误差 mm
    ch[8] = (float)t.state;              // 状态机
    ch[9] = t.temp1_c;                   // ID1 温度
    ch[10] = t.temp2_c;                  // ID2 温度
    ch[11] = t.output_rpm;               // 输出转速 rpm

    uint8_t *p = s_tx_buf;
    for (uint32_t i = 0; i < DEBUG_CHANNELS; i++)
    {
        memcpy(p, &ch[i], 4);
        p += 4;
    }

    memcpy(p, s_frame_tail, 4);

#if DEBUG_JUSTFLOAT_TEST == 2
    // 12 通道阻塞发送，绕开 DMA
    (void)HAL_UART_Transmit(&huart1, s_tx_buf, (uint16_t)DEBUG_FRAME_BYTES, 20U);
#else
    // 正常路径：DMA 发送
    (void)HAL_UART_Transmit_DMA(&huart1, s_tx_buf, DEBUG_FRAME_BYTES);
#endif
}
#endif
