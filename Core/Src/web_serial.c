/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    web_serial.c
  * @brief   网页上位机串口(USART2)通信模块实现
  *          下行 JSON Lines：遥测 / 参数 / 日志镜像 / ack，发送到 USART2
  *          上行文本命令由 USART2 Shell 命令表处理
  ******************************************************************************
  */
/* USER CODE END Header */

#include "web_serial.h"
#include "usart.h"
#include "system_control.h"
#include "drone_door_fsm.h"
#include "center_fsm.h"
#include "motion_alg.h"
#include "sensor_detect.h"
#include "motor_control.h"
#include "led_control.h"
#include "param_storage.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>

/* ==================== TX 环形缓冲（中断发送，发到 USART2 网页串口） ==================== */
#define WS_TX_BUF_SIZE  2048
static uint8_t  ws_tx_buf[WS_TX_BUF_SIZE];
static volatile uint16_t ws_tx_head = 0;   /* 生产者写 */
static volatile uint16_t ws_tx_tail = 0;   /* 消费者(中断)读 */

static uint32_t s_boot_tick = 0;
static uint32_t s_frame_cnt = 0;

static void WebSerial_SendLine(const char* line);
static void WebSerial_SendAck(const char* cmd, bool ok, const char* msg);

/* ==================== 发送基础 ==================== */
static void ws_tx_kick(void)
{
    __disable_irq();
    /* 判断发送空闲必须用 gState（仅反映 TX 状态）：HAL_UART_GetState 返回
     * gState|RxState 组合值，而 USART2 常驻接收中断(RxState=BUSY_RX=0x21)，
     * 导致 GetState 恒为 0x21：
     *   - ==READY(0x20)  → false（第一次错误修复）
     *   - & BUSY_TX(0x22) → 0x21&0x22=0x20≠0 → false（第二次错误修复）
     * 故必须直接判 huart2.gState == READY，与 HAL_UART_Transmit_IT 内部一致。 */
    if ((huart2.gState == HAL_UART_STATE_READY) &&
        (ws_tx_head != ws_tx_tail)) {
        HAL_UART_Transmit_IT(&huart2, &ws_tx_buf[ws_tx_tail], 1);
    }
    __enable_irq();
}

/* 公开：printf 重定向(fputc)、遥测、日志镜像、命令响应共用此 TX 环 */
void WebSerial_Send(const char* data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        uint16_t next = (uint16_t)((ws_tx_head + 1) % WS_TX_BUF_SIZE);
        if (next == ws_tx_tail) 
            return;   /* 缓冲满：丢弃后续字节 */
        ws_tx_buf[ws_tx_head] = (uint8_t)data[i];
        ws_tx_head = next;
    }
    ws_tx_kick();
}

static void WebSerial_SendLine(const char* line)
{
    WebSerial_Send(line, (uint16_t)strlen(line));
    WebSerial_Send("\n", 1);
}

void WebSerial_OnTxDone(void)
{
    ws_tx_tail = (uint16_t)((ws_tx_tail + 1) % WS_TX_BUF_SIZE);
    if (ws_tx_head != ws_tx_tail) {
        HAL_UART_Transmit_IT(&huart2, &ws_tx_buf[ws_tx_tail], 1);
    }
}

/* ==================== 上行命令接收（USART2 → 文本命令） ====================
 * 重要：WebSerial_OnRxByte() 运行在 UART 中断上下文，只做「字节入环形缓冲」
 *      这一件极短的事；命令的解析与执行（含 Flash 擦写、printf）统一由主循环
 *      调用 WebSerial_ProcessRx() 完成。
 *      若在中断里直接执行命令，Flash 擦写(数 ms~数十 ms)期间到达的后续字节
 *      会造成 USART2 溢出(ORE)，而 HAL 将 ORE 视为"阻塞错误"会中止接收且
 *      不再自动重启，导致网页上行命令永久失效。
 */
#define WS_RX_RING_SIZE  512
static volatile uint8_t  ws_rx_ring[WS_RX_RING_SIZE];
static volatile uint16_t ws_rx_r_head = 0;   /* 中断写 */
static volatile uint16_t ws_rx_r_tail = 0;   /* 主循环读 */

#define WS_RX_LINE_MAX   128
static char     ws_rx_line[WS_RX_LINE_MAX];
static uint16_t ws_rx_len = 0;

/* 中断上下文调用：仅缓存字节 */
void WebSerial_OnRxByte(uint8_t ch)
{
    uint16_t next = (uint16_t)((ws_rx_r_head + 1) % WS_RX_RING_SIZE);
    if (next == ws_rx_r_tail) {
        return;   /* 环形缓冲满：丢弃（主循环未及时处理） */
    }
    ws_rx_ring[ws_rx_r_head] = ch;
    ws_rx_r_head = next;
}

/* 主循环调用：取出完整行并交给命令处理器（与 Shell 相同） */
void WebSerial_ProcessRx(void)
{
    while (ws_rx_r_tail != ws_rx_r_head) {
        uint8_t ch = ws_rx_ring[ws_rx_r_tail];
        ws_rx_r_tail = (uint16_t)((ws_rx_r_tail + 1) % WS_RX_RING_SIZE);

        if (ch == '\n' || ch == '\r') {
            if (ws_rx_len > 0) {
                ws_rx_line[ws_rx_len] = '\0';
                ProcessSystemCommand(ws_rx_line);
                ws_rx_len = 0;
            }
            continue;
        }
        if (ws_rx_len < (WS_RX_LINE_MAX - 1)) {
            ws_rx_line[ws_rx_len++] = (char)ch;
        } else {
            ws_rx_len = 0;   /* 超长行丢弃 */
        }
    }
}

/* ==================== 单位换算（脉冲/速度 → mm） ==================== */
static int64_t ws_pulse_to_mm(int64_t pulse)
{
    int64_t subdiv = (int64_t)SUBDIV_AXIS1;   /* 三轴一致 2000 */
    int64_t lead   = (int64_t)LEAD_MM;        /* 丝杆导程 5mm */
    if (pulse >= 0) return (pulse * lead + subdiv / 2) / subdiv;
    return (pulse * lead - subdiv / 2) / subdiv;
}

static uint32_t ws_pps_to_mms(uint32_t pps)
{
    uint32_t subdiv = SUBDIV_AXIS1;
    return (uint32_t)(((uint64_t)pps * LEAD_MM + subdiv / 2) / subdiv);
}

/* 安全追加（带边界保护，*n 记录实际写入长度） */
static void ws_append(char* buf, size_t size, size_t* n, const char* fmt, ...)
{
    if (*n >= size) return;
    va_list args;
    va_start(args, fmt);
    int w = vsnprintf(buf + *n, size - *n, fmt, args);
    va_end(args);
    if (w > 0) {
        *n += ((size_t)w < (size - *n)) ? (size_t)w : (size - *n - 1);
    } else {
        *n = size;   /* 错误保护 */
    }
}

/* ==================== 遥测帧 ==================== */
void WebSerial_PushTelemetry(void)
{
    SystemState_t st = DroneDoorFSM_GetCurrentState();
    bool estop = DroneDoorFSM_CheckEmergencyStop();
    uint16_t fault = DroneDoorFSM_GetFaultCode();
    FSM_Context_t* fsm = FSM_GetContext();
    bool all_homed = Alg_CalibIsOriginValid(1) && Alg_CalibIsOriginValid(2) && Alg_CalibIsOriginValid(3);
    uint32_t uptime = (HAL_GetTick() - s_boot_tick) / 1000;

    char buf[768];
    size_t n = 0;
    ws_append(buf, sizeof(buf), &n, "{\"t\":\"telemetry\",\"state\":%d,\"state_name\":\"%s\",\"estop\":%s,\"fault\":\"0x%04X\",\"uptime\":%lu,\"flow\":%d,\"homed\":%s,\"axes\":[",
              (int)st, DroneDoorFSM_GetStateDescription(st), estop ? "true" : "false",
              fault, (unsigned long)uptime, (int)fsm->flow_type, all_homed ? "true" : "false");

    for (int i = 0; i < 3; i++) {
        int64_t pulse = Alg_GetCurrentPulse(i);
        uint32_t pps = Alg_GetCurrentSpeed(i);
        AxisHomeState_t hs = Alg_GetAxisHomeState(i + 1);
        ws_append(buf, sizeof(buf), &n, "%s{\"mm\":%ld,\"pulse\":%ld,\"mms\":%lu,\"pps\":%lu,\"home\":%d}",
                  i == 0 ? "" : ",",
                  (long)ws_pulse_to_mm(pulse), (long)pulse,
                  (unsigned long)ws_pps_to_mms(pps), (unsigned long)pps, (int)hs);
    }

    ws_append(buf, sizeof(buf), &n, "],\"doors\":[");
    for (int i = 0; i < 2; i++) {
        ws_append(buf, sizeof(buf), &n, "%s{\"clamped\":%s,\"open\":%s}",
                  i == 0 ? "" : ",",
                  SensorDetect_IsDoorClamped(i + 1) ? "true" : "false",
                  SensorDetect_IsDoorOpen(i + 1) ? "true" : "false");
    }

    ws_append(buf, sizeof(buf), &n, "],\"gpio_in\":{");
    ws_append(buf, sizeof(buf), &n,
              "\"D1C\":%s,\"D1O\":%s,\"D2C\":%s,\"D2O\":%s,\"HML\":%s,\"M1A\":%s,\"M2A\":%s,\"M3A\":%s,\"HMR\":%s,\"EST\":%s",
              SensorDetect_IsDoorClamped(1) ? "true" : "false",
              SensorDetect_IsDoorOpen(1) ? "true" : "false",
              SensorDetect_IsDoorClamped(2) ? "true" : "false",
              SensorDetect_IsDoorOpen(2) ? "true" : "false",
              SensorDetect_IsHomeFound() ? "true" : "false",
              SensorDetect_IsMotorAlarm(1) ? "true" : "false",
              SensorDetect_IsMotorAlarm(2) ? "true" : "false",
              SensorDetect_IsMotorAlarm(3) ? "true" : "false",
              SensorDetect_IsHomeRightLimit() ? "true" : "false",
              estop ? "true" : "false");

    ws_append(buf, sizeof(buf), &n, "},\"gpio_out\":{");
    for (int m = 0; m < 3; m++) {
        MotorHwHandle_t* hw = MC_GetHwStatus(m + 1);
        bool dir = hw ? hw->direction : false;
        bool run = hw ? (hw->state == MOTOR_HW_RUN) : false;
        ws_append(buf, sizeof(buf), &n, "%s\"M%d_DIR\":%s,\"M%d_RUN\":%s",
                  m == 0 ? "" : ",", m + 1, dir ? "true" : "false",
                  m + 1, run ? "true" : "false");
    }
    for (int i = 0; i < 4; i++) {
        ws_append(buf, sizeof(buf), &n, ",\"L%d\":%s", i, LED_GetState(i) ? "true" : "false");
    }
    ws_append(buf, sizeof(buf), &n, "}}");
    WebSerial_SendLine(buf);

    /* 每 10 帧(1s)顺带推送一次参数 */
    if ((++s_frame_cnt % 10) == 0) {
        WebSerial_PushParams();
    }
}

/* ==================== 参数帧（11 项运动参数，短名 key） ==================== */
void WebSerial_PushParams(void)
{
    uint16_t cd, ds, dcs, acc, dop, cps, hss, m1, m2, m3;
    uint8_t cdir;
    DroneDoorFSM_GetMotionParams(&cd, &ds, &dcs, &acc, &dop, &cps, &hss);
    DroneDoorFSM_GetAxisMaxSpeeds(&m1, &m2, &m3);
    cdir = DroneDoorFSM_GetCenterDirection();

    char buf[256];
    snprintf(buf, sizeof(buf),
             "{\"t\":\"params\",\"cd\":%u,\"ds\":%u,\"dcs\":%u,\"acc\":%u,\"dop\":%u,\"cps\":%u,\"hss\":%u,\"m1\":%u,\"m2\":%u,\"m3\":%u,\"cdir\":%u}",
             cd, ds, dcs, acc, dop, cps, hss, m1, m2, m3, cdir);
    WebSerial_SendLine(buf);
}

/* ==================== 全部参数枚举（list_params 命令） ==================== */
void WebSerial_ListParams(void)
{
    char buf[1400];
    size_t n = 0;
    ws_append(buf, sizeof(buf), &n, "{\"t\":\"params_all\",\"p\":{");
    bool first = true;
    for (uint16_t id = 0x0001; id <= PARAM_ID_LAST; id++) {
        Parameter_t p;
        if (ParamStorage_GetInfo(id, &p) != STORAGE_OK) continue;
        uint8_t data[8] = {0};
        if (ParamStorage_Read(id, data, p.data_size) != STORAGE_OK) continue;
        uint32_t v = 0;
        switch (p.param_type) {
            case PARAM_TYPE_UINT8:  v = data[0]; break;
            case PARAM_TYPE_UINT16: v = *(uint16_t*)data; break;
            case PARAM_TYPE_UINT32: v = *(uint32_t*)data; break;
            default: continue;
        }
        ws_append(buf, sizeof(buf), &n, "%s\"0x%04X\":%lu", first ? "" : ",", id, (unsigned long)v);
        first = false;
    }
    ws_append(buf, sizeof(buf), &n, "}}");
    WebSerial_SendLine(buf);
}

/* ==================== 日志镜像 ==================== */
void Log_WebMirror(const char* line)
{
    char level[8] = "";
    char module[8] = "";
    const char* msg = line;

    /* 解析 [LEVEL][MODULE][sec.ms] message */
    if (line[0] == '[') {
        const char* p = line + 1;
        int i = 0;
        while (*p && *p != ']' && i < 7) level[i++] = *p++;
        level[i] = '\0';
        if (*p == ']') {
            p++;
            if (*p == '[') {
                p++;
                i = 0;
                while (*p && *p != ']' && i < 7) module[i++] = *p++;
                module[i] = '\0';
                if (*p == ']') {
                    p++;
                    if (*p == '[') {
                        while (*p && *p != ']') p++;
                        if (*p == ']') p++;
                        while (*p == ' ') p++;
                        msg = p;
                    }
                }
            }
        }
    }

    size_t mlen = strlen(msg);
    while (mlen > 0 && (msg[mlen - 1] == '\r' || msg[mlen - 1] == '\n')) mlen--;

    char buf[384];
    size_t n = 0;
    ws_append(buf, sizeof(buf), &n, "{\"t\":\"log\",\"level\":\"%s\",\"module\":\"%s\",\"msg\":\"", level, module);
    for (size_t i = 0; i < mlen && n < sizeof(buf) - 8; i++) {
        char c = msg[i];
        if (c == '\\' || c == '"') {
            if (n < sizeof(buf) - 3) { buf[n++] = '\\'; buf[n++] = c; }
        } else if (c == '\t') {
            if (n < sizeof(buf) - 3) { buf[n++] = '\\'; buf[n++] = 't'; }
        } else if (c >= 0x20) {
            buf[n++] = c;
        }
    }
    ws_append(buf, sizeof(buf), &n, "\"}");
    WebSerial_SendLine(buf);
}

/* ==================== ack 帧 ==================== */
static void WebSerial_SendAck(const char* cmd, bool ok, const char* msg)
{
    char buf[160];
    snprintf(buf, sizeof(buf), "{\"t\":\"ack\",\"cmd\":\"%s\",\"ok\":%s,\"msg\":\"%s\"}",
             cmd, ok ? "true" : "false", msg);
    WebSerial_SendLine(buf);
}

/* ==================== save_params 命令 ==================== */
/* save_params <cd> <ds> <dcs> <acc> <dop> <cps> <hss> <m1> <m2> <m3> <cdir> */
void WebSerial_SaveParams(int argc, char** argv)
{
    if (argc < 12) {
        WebSerial_SendAck("save_params", false, "need 11 values");
        return;
    }

    uint16_t v[11];
    for (int i = 0; i < 11; i++) {
        v[i] = (uint16_t)strtoul(argv[i + 1], NULL, 10);
    }

    /* 范围校验（与屏幕 UI 一致） */
    static const uint16_t minv[11] = {10, 200, 200, 100, 10, 200, 200, 200, 200, 200, 0};
    static const uint16_t maxv[11] = {1000, 50000, 50000, 5000, 1000, 50000, 50000, 50000, 50000, 50000, 1};
    for (int i = 0; i < 11; i++) {
        if (v[i] < minv[i] || v[i] > maxv[i]) {
            WebSerial_SendAck("save_params", false, "value out of range");
            return;
        }
    }

    DroneDoorFSM_SetMotionParams(v[0], v[1], v[2], v[3], v[4], v[5], v[6]);
    DroneDoorFSM_SetCenterDirection((uint8_t)v[10]);
    /* M2/M3 为并联驱动同一套门机构，最大速度必须一致：取两者较小值同时写入两轴 */
    uint16_t m23 = (v[8] < v[9]) ? v[8] : v[9];
    DroneDoorFSM_SetAxisMaxSpeeds(v[7], m23, m23);

    /* 写 EEPROM（与 UI Save 一致） */
    StorageResult_t ok = STORAGE_OK;
    uint16_t val;
    val = v[0];  if (ParamStorage_Write(PARAM_ID_CENTER_DISTANCE, &val, sizeof(val)) != STORAGE_OK) ok = STORAGE_ERROR;
    val = v[1];  if (ParamStorage_Write(PARAM_ID_DOOR_SPEED, &val, sizeof(val)) != STORAGE_OK) ok = STORAGE_ERROR;
    val = v[2];  if (ParamStorage_Write(PARAM_ID_DOOR_CLOSE_SPEED, &val, sizeof(val)) != STORAGE_OK) ok = STORAGE_ERROR;
    val = v[3];  if (ParamStorage_Write(PARAM_ID_ACCELERATION, &val, sizeof(val)) != STORAGE_OK) ok = STORAGE_ERROR;
    val = v[4];  if (ParamStorage_Write(PARAM_ID_DOOR_OPEN_POS, &val, sizeof(val)) != STORAGE_OK) ok = STORAGE_ERROR;
    val = v[5];  if (ParamStorage_Write(PARAM_ID_CENTER_PUSH_SPEED, &val, sizeof(val)) != STORAGE_OK) ok = STORAGE_ERROR;
    val = v[6];  if (ParamStorage_Write(PARAM_ID_HOME_SEARCH_SPEED, &val, sizeof(val)) != STORAGE_OK) ok = STORAGE_ERROR;
    val = v[10]; if (ParamStorage_Write(PARAM_ID_CENTER_DIR, &val, sizeof(val)) != STORAGE_OK) ok = STORAGE_ERROR;
    uint32_t mval;
    mval = v[7]; if (ParamStorage_Write(PARAM_ID_MOTOR1_MAX_SPEED, &mval, sizeof(mval)) != STORAGE_OK) ok = STORAGE_ERROR;
    mval = m23;  if (ParamStorage_Write(PARAM_ID_MOTOR2_MAX_SPEED, &mval, sizeof(mval)) != STORAGE_OK) ok = STORAGE_ERROR;
    mval = m23;  if (ParamStorage_Write(PARAM_ID_MOTOR3_MAX_SPEED, &mval, sizeof(mval)) != STORAGE_OK) ok = STORAGE_ERROR;

    WebSerial_SendAck("save_params", ok == STORAGE_OK, ok == STORAGE_OK ? "saved" : "save failed");
    WebSerial_PushParams();
}

/* ==================== 初始化 ==================== */
void WebSerial_Init(void)
{
    ws_tx_head = ws_tx_tail = 0;
    s_boot_tick = HAL_GetTick();
    s_frame_cnt = 0;
    WebSerial_SendLine("{\"t\":\"hello\",\"name\":\"drone-nest\",\"version\":\"1.0\"}");
}
