#include "system_control.h"
#include "cmd_defs.h"
#include "drone_door_fsm.h"
#include "center_fsm.h"
#include "sensor_detect.h"
#include "motor_control.h"
#include "can_comm.h"
#include "led_control.h"
#include "log_system.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "usart.h"
#include "ui/app.h"
#include "ui/input.h"
#include "ui/ui_popup.h"
#include "param_storage.h"
#include "tftlcd.h"
#include "lvgl.h"
#include "lv_port_disp.h"
// ========== 打印当前提示符 ==========
static void PrintCurrentPrompt(void)
{
    SystemState_t state = DroneDoorFSM_GetCurrentState();
    switch (state) {
        case SYS_STATE_IDLE:        printf("IDLE> ");  break;
        case SYS_STATE_HOMING:      printf("HOMING> "); break;
        case SYS_STATE_DEBUG:       printf("DEBUG> "); break;
        case SYS_STATE_FAULT:       printf("FAULT> "); break;
        case SYS_STATE_DOOR_OPENING:
        case SYS_STATE_DOOR_OPEN_WAIT:
        case SYS_STATE_HOME_CENTERING:
        case SYS_STATE_HOME_ACK_WAIT:
        case SYS_STATE_HOME_FAILED_WAIT:
        case SYS_STATE_DOOR_CLOSING: printf("FSM> "); break;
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
            if (rxLen >= 100) {
                printf("Command too long (%u bytes), buffer cleared\r\n", rxLen);
                PrintCurrentPrompt();
            }
            /* rxLen == 0：空帧静默忽略 */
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

        if (message.type == CAN_MSG_TYPE_COMMAND)
        {
            /* 命令+事件分离：CAN 命令统一由状态机门面分发为事件（含 flow 参数），
               不再转字符串走命令表，消除两套解析路径 */
            DroneDoorFSM_HandleCANMessage(&message);
        }
        else if (message.type == CAN_MSG_TYPE_QUERY)
        {
            CAN_Comm_ProcessQuery(message.data);
        }
        else
        {
            /* 其他类型消息可忽略或处理 */
        }
    }
}

#if SYS_DEBUG_ENABLE
static uint16_t test_pps = 200;
static bool motor_is_running = false;
static bool motor_direction = false;
static uint8_t motor_idx = 1;
#endif
#define FONT_SIZE       24
#define LCD_DISP_X1     80    // 第一行 X（根据字符串长度估算居中）
#define LCD_DISP_Y1     100   // 第一行 Y（上下居中）
#define LCD_DISP_X2     80    // 第二行 X
#define LCD_DISP_Y2     140   // 第二行 Y（第一行 + 40 间距）

void KEY_EventHandler(uint8_t key_id, KeyEvent_t event)
{

#if SYS_DEBUG_ENABLE
    if (test_pps == 65535 || test_pps == 0) {
        test_pps = 200;
    }

    if (motor_idx > 3 || motor_idx < 1) {
        motor_idx = 1;
    }

    if (event == KEY_EVENT_PRESS) {
        // 清屏并设置颜色
        LCD_Clear(WHITE);
        FRONT_COLOR = BLACK;
        BACK_COLOR = WHITE;

        char buf[32];
        char status_str[32];
        if (key_id == 0) {
            MC_StartPulse(motor_idx, motor_direction, test_pps);
            printf("StartPulse!\r\n");
            motor_is_running = true;
        }
        else if (key_id == 1) {
            MC_StopPulse(motor_idx);
            printf("StopPulse!\r\n");
            motor_is_running = false;
        }
        else if (key_id == 2) {
            test_pps += 100;
            if (test_pps > MOTOR_MAX_PPS) test_pps = MOTOR_MAX_PPS;
            printf("test_pps=%u!\r\n", test_pps);
        }
        else if (key_id == 3) {
            MC_StopPulse(motor_idx);
            motor_is_running = false;
            motor_idx += 1;
            if (motor_idx > 3) motor_idx = 1;
            printf("Motor index changed to %d!\r\n", motor_idx);
        }
        else if(key_id == 4){
            motor_direction = !motor_direction;
            printf("Direction toggled: %s\n", motor_direction ? "REV" : "FWD");
        }

        const char *dir_str = motor_direction ? "REV" : "FWD";
        sprintf(status_str, "Motor %d: %s  %s", motor_idx, motor_is_running ? "RUN" : "STOP", dir_str);
        LCD_ShowString(LCD_DISP_X1, LCD_DISP_Y1, 300, FONT_SIZE, FONT_SIZE, (uint8_t*)status_str);
        // 显示 PPS
        sprintf(buf, "PPS: %u", test_pps);
        LCD_ShowString(LCD_DISP_X2, LCD_DISP_Y2, 300, FONT_SIZE, FONT_SIZE, (uint8_t*)buf);
    }
#else
    if (event == KEY_EVENT_PRESS) {
        Input_OnKeyEvent(key_id, KEY_EVENT_PRESS);
    } else if (event == KEY_EVENT_RELEASE) {
        Input_OnKeyEvent(key_id, KEY_EVENT_RELEASE);
    }
#endif
}

// ========== 复位原因检测（上电恢复判定用） ==========
uint32_t System_GetResetReason(void)
{
    uint32_t reason = RST_REASON_NONE;
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) reason |= RST_REASON_IWDG;
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST)) reason |= RST_REASON_WWDG;
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST))  reason |= RST_REASON_POR;
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST))  reason |= RST_REASON_PIN;
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST))  reason |= RST_REASON_SOFT;
    __HAL_RCC_CLEAR_RESET_FLAGS();
    return reason;
}

/* 正常上电后待显示的手动回零弹窗标志（UI初始化完成后显示） */
static bool s_manual_homing_popup_pending = false;

/**
 * @brief  UI初始化完成后调用：若正常上电需要手动回零，显示弹窗提示
 * @note   必须在 lv_init / App_Init 之后调用
 */
void System_CheckStartupPopup(void)
{
    if (s_manual_homing_popup_pending) {
        s_manual_homing_popup_pending = false;
        UI_Popup_Show(POPUP_TYPE_MANUAL_HOMING);
    }
}

/**
 * @brief  判定复位是否为真正的异常复位（保留看门狗检测功能）
 * @param  reason 复位原因位掩码
 * @retval true=异常复位（看门狗/纯软件复位）, false=正常复位（上电/引脚/烧写器复位）
 * @note   烧写器下载程序后复位为 SOFT+PIN 组合，视为正常，避免误进 FAULT
 */
static bool IsAbnormalReset(uint32_t reason)
{
    /* 看门狗复位：程序跑飞/死机，确认为异常 */
    if (reason & (RST_REASON_IWDG | RST_REASON_WWDG)) return true;
    /* 纯软件复位（无引脚复位）：程序主动软复位，确认为异常 */
    if ((reason & RST_REASON_SOFT) && !(reason & RST_REASON_PIN)) return true;
    /* 其余：上电(POR)、引脚复位(PIN)、烧写复位(SOFT+PIN) → 正常 */
    return false;
}

/**
 * @brief  上电安全恢复调度（在 DroneDoorFSM_Init 之后调用一次）
 * @note   开环步进电机断电后绝对位置不可知，故任何上电都必须强制回零；
 *         若检测到异常复位（看门狗/软件），先进入 FAULT 提示异常。
 */
void System_StartupRecovery(void)
{
    uint32_t reason = System_GetResetReason();
    FSM_Context_t* c = FSM_GetContext();

    if (IsAbnormalReset(reason))
    {
        /* 异常复位：记录看门狗故障码，进 FAULT 等待人工清除 */
        c->fault_code = FAULT_CODE_WATCHDOG_RESET;
        c->fault_cleared = false;
        c->fault_occur_tick = HAL_GetTick();
        FSM_ChangeState(SYS_STATE_FAULT);
        LOG_FSM("Abnormal reset detected (0x%02X), enter FAULT (watchdog reset)", reason);
    }
    else
    {
        /* 正常上电：不自动回零，进入 IDLE 并标记待显示手动回零弹窗（UI初始化后显示） */
        FSM_ChangeState(SYS_STATE_IDLE);
        s_manual_homing_popup_pending = true;
        LOG_FSM("Normal power-on, manual homing required (user action)");
    }
}

// ========== 系统初始化 ==========
void InitializeModularSystem(void)
{
    printf("Initializing system...\r\n");
    Log_Init();                     // 初始化统一日志系统
    ParamStorage_Init();            // 初始化EEPROM参数存储
    SensorDetect_Init();
    MC_Init();
    CAN_Comm_Init(CAN_ROLE_SLAVE);
    Alg_MotionInit();
    CenterFSM_Init();               // 归中状态机初始化（加载参数/原点/方向）
    DroneDoorFSM_Init();            // FSM init 会自动从EEPROM加载运动参数
    System_StartupRecovery();       // 上电安全恢复：异常复位进FAULT / 正常上电强制回零
    KEY_Init();
    LED_SetAll(0);
    LOG_SYS("All modules initialized");
    PrintCurrentPrompt();
    TFTLCD_Init();
    LCD_Clear(WHITE);
    printf("LCD initialized\r\n");
    HAL_TIM_Base_Start_IT(&htim6);
    lv_init();
    lv_port_disp_init();
    printf("LVGL ready\r\n");
    App_Init();                     // 构建全部页面并显示首页
    App_LoadParams();               // 从FSM/EEPROM加载保存的参数到参数模型
    App_RequestRefresh();           // 首屏刷新
    System_CheckStartupPopup();     // UI就绪后显示上电手动回零提示弹窗
    printf("ui initialized\r\n");
}

/**
 * @brief 从FSM读取运动参数并同步到UI（兼容旧接口，内部委托 App_LoadParams）
 */
void System_LoadUIParams(void)
{
    App_LoadParams();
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
#define ESTOP_ENABLED       1   // 1=启用急停按钮检测；0=禁用（调试阶段临时禁用）
#define ESTOP_DEBOUNCE_MS   20  // 电平稳定确认时间(ms)，滤除按钮机械抖动与线缆干扰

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