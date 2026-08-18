#include "system_control.h"
#include "cmd_defs.h"
#include "drone_door_fsm.h"
#include "sensor_detect.h"
#include "motor_control.h"
#include "can_comm.h"
#include "led_control.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "usart.h"
#include "ui.h"
#include "param_storage.h"
#include "tftlcd.h"
#include "lvgl.h"
#include "lv_port_disp.h"
#include "ui.h"
// ========== 打印当前提示符 ==========
static void PrintCurrentPrompt(void)
{
    SystemState_t state = DroneDoorFSM_GetCurrentState();
    switch (state) {
        case SYS_STATE_IDLE:        printf("IDLE> ");  break;
        case SYS_STATE_DEBUG:       printf("DEBUG> "); break;
        case SYS_STATE_FAULT:       printf("FAULT> "); break;
        case SYS_STATE_DOOR_OPEN:
        case SYS_STATE_HOME_RETURN:
        case SYS_STATE_DOOR_CLOSE:  printf("FSM> ");   break;
        default:                    printf("> ");
    }
}

// ========== 串口命令入口 ==========
void ProcessSystemCommand(const char* cmd)
{
    char clean_cmd[100];
    strncpy(clean_cmd, cmd, sizeof(clean_cmd) - 1);
    clean_cmd[sizeof(clean_cmd) - 1] = '\0';

    if (strcmp(cmd, "refresh") == 0) {
        lv_obj_invalidate(lv_scr_act());
        lv_timer_handler();
        printf("LVGL refresh forced\n");
        return;
    }

    if (strcmp(cmd, "reset_lcd") == 0) {
        TFTLCD_Init();
        printf("LCD reinitialized\n");
        return;
    }

    char *argv[8];
    int argc;
    if (!Cmd_ParseLine(clean_cmd, &argc, argv, 8)) {
        PrintCurrentPrompt();
        return;
    }

    printf("\nCommand: %s\r\n", clean_cmd);
    Cmd_Execute(argc, argv);
    PrintCurrentPrompt();
}

// ========== 串口缓冲区轮询 ==========
void ProcessSystemCommands(void)
{
    if (USART_HasData()) {
        uint16_t rxLen = USART_GetDataLength();
        if (rxLen > 0 && rxLen < 100) {
            char command_buffer[100] = {0};
            memcpy(command_buffer, USART1_RX_BUF, rxLen);
            command_buffer[rxLen] = '\0';
            USART_ClearDataLength();
            ProcessSystemCommand(command_buffer);
        } else {
            USART_ClearDataLength();
            printf("Command too long or empty, buffer cleared\r\n");
            PrintCurrentPrompt();
        }
    }
}

// ========== CAN 命令入口 ==========
void CAN_ProcessIncomingMessages(void)
{
    CAN_Comm_Process();
    CAN_Message_t message;
    while (CAN_Comm_ReceiveMessage(&message))
    {
        if (message.id == 0) continue;

        // 仅处理命令类型消息
        if (message.type == CAN_MSG_TYPE_COMMAND)
        {
            // 组合命令码（高8位 + 低8位）
            uint16_t can_cmd_code = (message.data[0] << 8) | message.data[1];
            const char* cmd_str = CAN_CodeToStr(can_cmd_code);

            if (cmd_str == NULL)
            {
                printf("CAN unknown cmd code: 0x%04X\r\n", can_cmd_code);
                continue;
            }

            // 判断是否为内部流程命令
            bool is_internal_cmd = (strcmp(cmd_str, "home_ack") == 0) ||
                                   (strcmp(cmd_str, "takeoff_ack") == 0);

            if (is_internal_cmd)
            {
                // 内部命令直接发给状态机
                DroneDoorFSM_HandleCommand(cmd_str);
                printf("CAN internal cmd: %s\r\n", cmd_str);
            }
            else
            {
                // 普通顶层命令走统一命令解析执行路径
                ProcessSystemCommand(cmd_str);
            }
        }
        else if (message.type == CAN_MSG_TYPE_QUERY)
        {
            CAN_Comm_ProcessQuery(message.data);
        }
        else
        {
            // 其他类型消息可忽略或处理
        }
    }
}

static uint16_t test_pps = 200;
static bool motor_is_running = false;
static bool motor_direction = false;
static uint8_t motor_idx = 1;
#define FONT_SIZE       24
#define LCD_DISP_X1     80    // 第一行 X（根据字符串长度估算居中）
#define LCD_DISP_Y1     100   // 第一行 Y（上下居中）
#define LCD_DISP_X2     80    // 第二行 X
#define LCD_DISP_Y2     140   // 第二行 Y（第一行 + 40 间距）

void KEY_EventHandler(uint8_t key_id, KeyEvent_t event)
{
    // if (test_pps == 65535 || test_pps == 0) {
    //     test_pps = 200;
    // }

    // if (motor_idx > 3 || motor_idx < 1) {
    //     motor_idx = 1;
    // }

    // if (event == KEY_EVENT_PRESS) {
    //     // 清屏并设置颜色
    //     LCD_Clear(WHITE);
    //     FRONT_COLOR = BLACK;
    //     BACK_COLOR = WHITE;

    //     char buf[32];
    //     char status_str[32];
    //     if (key_id == 0) {
    //         MC_StartPulse(motor_idx, motor_direction, test_pps);
    //         printf("StartPulse!\r\n");
    //         motor_is_running = true;
    //     }
    //     else if (key_id == 1) {
    //         MC_StopPulse(motor_idx);
    //         printf("StopPulse!\r\n");
    //         motor_is_running = false;
    //     }
    //     else if (key_id == 2) {
    //         test_pps += 100;
    //         if (test_pps > MOTOR_MAX_PPS) test_pps = MOTOR_MAX_PPS;
    //         printf("test_pps=%u!\r\n", test_pps);
    //     }
    //     else if (key_id == 3) {
    //         MC_StopPulse(motor_idx);
    //         motor_is_running = false;
    //         motor_idx += 1;
    //         if (motor_idx > 3) motor_idx = 1;
    //         printf("Motor index changed to %d!\r\n", motor_idx);
    //     }
    //     else if(key_id == 4){
    //         motor_direction = !motor_direction;
    //         printf("Direction toggled: %s\n", motor_direction ? "REV" : "FWD");
    //     }

    //     const char *dir_str = motor_direction ? "REV" : "FWD";
    //     sprintf(status_str, "Motor %d: %s  %s", motor_idx, motor_is_running ? "RUN" : "STOP", dir_str);
    //     LCD_ShowString(LCD_DISP_X1, LCD_DISP_Y1, 300, FONT_SIZE, FONT_SIZE, (uint8_t*)status_str);
    //     // 显示 PPS
    //     sprintf(buf, "PPS: %u", test_pps);
    //     LCD_ShowString(LCD_DISP_X2, LCD_DISP_Y2, 300, FONT_SIZE, FONT_SIZE, (uint8_t*)buf);
    // }
    if (event == KEY_EVENT_PRESS) {
        ui_key_event(key_id, true);
    } else if (event == KEY_EVENT_RELEASE) {
        ui_key_event(key_id, false);
    }
}

// ========== 系统初始化 ==========
void InitializeModularSystem(void)
{
    printf("Initializing system...\r\n");
    ParamStorage_Init();            // 初始化EEPROM参数存储
    SensorDetect_Init();
    MC_Init();
    CAN_Comm_Init(CAN_ROLE_SLAVE);
    Alg_MotionInit();
    DroneDoorFSM_Init();            // FSM init 会自动从EEPROM加载运动参数
    KEY_Init();
    LED_SetAll(0);
    printf("All modules initialized\r\n");
    PrintCurrentPrompt();
    TFTLCD_Init();
    LCD_Clear(WHITE);
    printf("LCD initialized\r\n");
    HAL_TIM_Base_Start_IT(&htim6);
    lv_init();
    lv_port_disp_init();
    printf("LVGL ready\r\n");
    ui_init();
    ui_switch_page(PAGE_MAIN);
    System_LoadUIParams();          // 从FSM/EEPROM加载保存的参数到UI
    ui_update_data();               // 刷新UI显示
    printf("ui initialized\r\n");
}

/**
 * @brief 从FSM读取运动参数并同步到UI上下文（开机加载EEPROM后调用）
 */
void System_LoadUIParams(void)
{
    uint16_t dist, open_spd, close_spd, accel, open_pos, push_spd, home_spd;
    uint16_t m1max, m2max, m3max;
    DroneDoorFSM_GetMotionParams(&dist, &open_spd, &close_spd, &accel, &open_pos, &push_spd, &home_spd);
    DroneDoorFSM_GetAxisMaxSpeeds(&m1max, &m2max, &m3max);
    ui_ctx.params.center_distance = dist;
    ui_ctx.params.door_speed = open_spd;
    ui_ctx.params.door_close_speed = close_spd;
    ui_ctx.params.acceleration = accel;
    ui_ctx.params.door_open_pos = open_pos;
    ui_ctx.params.center_push_speed = push_spd;
    ui_ctx.params.home_search_speed = home_spd;
    ui_ctx.params.center_direction = DroneDoorFSM_GetCenterDirection();
    ui_ctx.params.motor1_max_speed = m1max;
    ui_ctx.params.motor2_max_speed = m2max;
    ui_ctx.params.motor3_max_speed = m3max;
    printf("UI params loaded from FSM: dist=%d, open=%d, close=%d, accel=%d, openpos=%d, push=%d, home=%d, m1max=%d, m2max=%d, m3max=%d\r\n",
           dist, open_spd, close_spd, accel, open_pos, push_spd, home_spd, m1max, m2max, m3max);
}

// ========== 其他系统函数 ==========
void ProcessMotionControl(void)
{
    Alg_MotionTask();
}

void HandleSystemFaults(void)
{
    static uint32_t last_tick = 0;
    uint32_t now = HAL_GetTick();
    if (now - last_tick > 500) {
        last_tick = now;
        AlarmStatus_t* alarm = SensorDetect_GetAlarmStatus();
        if (alarm->motor1_alarm || alarm->motor2_alarm || alarm->motor3_alarm) {
            EmergencyStopAllMotors();
        }
    }
}

void SendSystemStatusReport(void)
{
    DroneDoorFSM_SendStatusReport();
}

void DebugPrintLoop(void)
{
    static uint32_t last = 0;
    uint32_t now = HAL_GetTick();
    if (now - last > 5000) {
        last = now;
        SendSystemStatusReport();
    }
}

// ========== 对外状态打印（兼容旧调用） ==========
void PrintSystemStatus(void)
{
    SendSystemStatusReport();
}

/* ==================== 急停轮询（软件消抖） ==================== */
#define ESTOP_ENABLED       0   // 1=启用急停按钮检测；0=禁用（调试阶段临时禁用）
#define ESTOP_DEBOUNCE_MS   100  // 电平稳定确认时间(ms)，滤除按钮机械抖动与线缆干扰

static bool estop_last_confirmed = false;  // 上次确认状态：true=按下, false=释放
static bool estop_debounce_active = false; // 消抖进行中
static bool estop_debounce_target = false; // 待确认的目标状态
static uint32_t estop_debounce_start = 0;  // 消抖起始时刻

/**
 * @brief  急停轮询处理（主循环周期调用）
 * @note   急停采用轮询模式（不使用中断），引脚电平稳定 ESTOP_DEBOUNCE_MS 后才确认状态翻转并执行
 */
void EStop_Process(void)
{
#if ESTOP_ENABLED
    bool pressed = (HAL_GPIO_ReadPin(EMERGENCY_STOP_GPIO_Port, EMERGENCY_STOP_Pin) == GPIO_PIN_RESET);

    // 状态未变化：清消抖标志并返回
    if (pressed == estop_last_confirmed) {
        estop_debounce_active = false;
        return;
    }

    // 状态变化：启动/重启消抖计时
    if (!estop_debounce_active || pressed != estop_debounce_target) {
        estop_debounce_active = true;
        estop_debounce_target = pressed;
        estop_debounce_start = HAL_GetTick();
        return;
    }

    // 消抖计时中且目标一致：检查稳定时间
    if (HAL_GetTick() - estop_debounce_start >= ESTOP_DEBOUNCE_MS) {
        estop_debounce_active = false;
        estop_last_confirmed = pressed;

        if (pressed) {
            printf("EMERGENCY STOP PRESSED!\r\n");
            EmergencyStop_Activate();
        } else {
            printf("EMERGENCY STOP RELEASED, auto-reset...\r\n");
            EmergencyStop_Release();
        }
    }
#else
    /* 急停按钮检测已禁用（调试阶段）。如需恢复：将上方 ESTOP_ENABLED 改为 1 */
#endif
}

/**
 * @brief  GPIO外部中断回调（已无中断传感器，保留空实现）
 * @note   所有输入（含急停）均已改为轮询，不再产生 EXTI
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    (void)GPIO_Pin;
}

// ========== 以下函数保留空实现（如被外部引用） ==========
void HandleMotorCommand(const char* cmd) { ProcessSystemCommand(cmd); }
void HandleSensorCommand(const char* cmd) { ProcessSystemCommand(cmd); }
void HandleCANCommand(const char* cmd) { ProcessSystemCommand(cmd); }
void HandleMotionCommand(const char* cmd) { ProcessSystemCommand(cmd); }
void HandleParameterCommand(const char* cmd) { ProcessSystemCommand(cmd); }
void HandleKeyCommand(const char* cmd) { ProcessSystemCommand(cmd); }
void HandleDroneDoorCommand(const char* cmd) { ProcessSystemCommand(cmd); }
void PrintMotorStatus(void) { /* 保留，如需可调用 DroneDoorFSM_SendStatusReport */ }
void PrintSensorStatus(void) { /* 保留 */ }
void PrintCANStatus(void) { /* 保留 */ }
void PrintMotionStatus(void) { /* 保留 */ }
void PrintParameterStatus(void) { /* 保留 */ }