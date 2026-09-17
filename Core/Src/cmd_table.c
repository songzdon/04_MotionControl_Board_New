/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    cmd_table.c
  * @brief   命令表与命令处理函数（域前缀分组）
  *
  *          分组：
  *          - 业务命令（open/close/center/stop）→ 事件投递状态机
  *          - 系统命令（status/clear_fault/debug/log）→ 旁路
  *          - 标定命令（calib_* <axis>）→ 旁路算法层（参数化轴号）
  *          - 测试命令（motor/move/rel）→ 旁路算法层
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "cmd_defs.h"
#include "fsm_core.h"
#include "drone_door_fsm.h"
#include "center_fsm.h"
#include "motion_alg.h"
#include "log_system.h"
#include "param_storage.h"
#include "web_serial.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* USER CODE BEGIN 0 */

#define CMD_AXIS_MIN    1
#define CMD_AXIS_MAX    3
#define HW_TO_ALG(hw)   ((hw) - 1)

/* 解析硬件轴号（1-3），成功返回 true */
static bool cmd_parse_axis(const char* str, uint8_t* axis)
{
    if (!str) return false;
    long v = strtol(str, NULL, 10);
    if (v < CMD_AXIS_MIN || v > CMD_AXIS_MAX) return false;
    *axis = (uint8_t)v;
    return true;
}

/* USER CODE END 0 */

/* ===================== 业务命令（→ 状态机事件） ===================== */
static void cmd_open(int argc, char **argv)
{
    // 回零检查：如果系统未回零，拒绝操作（无屏模式：仅串口/网页文本提示）
    bool all_homed = Alg_CalibIsOriginValid(1) && Alg_CalibIsOriginValid(2) && Alg_CalibIsOriginValid(3);
    if (!all_homed) {
        printf("Manual homing required before opening doors\r\n");
        return;
    }
    
    if (argc < 2) {
        printf("Usage: open <landing|takeoff>\r\n");
        return;
    }
    if (strcmp(argv[1], "landing") == 0) {
        FSM_DispatchEvent(EVT_OPEN_LANDING, (FsmEventParam_t){0});
        printf("Open sequence started (LANDING)\r\n");
    } else if (strcmp(argv[1], "takeoff") == 0) {
        FSM_DispatchEvent(EVT_OPEN_TAKEOFF, (FsmEventParam_t){0});
        printf("Open sequence started (TAKEOFF)\r\n");
    } else {
        printf("Usage: open <landing|takeoff>\r\n");
    }
}

static void cmd_close(int argc, char **argv)
{
    // 回零检查：如果系统未回零，拒绝操作（无屏模式：仅串口/网页文本提示）
    bool all_homed = Alg_CalibIsOriginValid(1) && Alg_CalibIsOriginValid(2) && Alg_CalibIsOriginValid(3);
    if (!all_homed) {
        printf("Manual homing required before closing doors\r\n");
        return;
    }
    
    (void)argc; (void)argv;
    FSM_DispatchEvent(EVT_CLOSE, (FsmEventParam_t){0});
    printf("Close sequence started\r\n");
}

static void cmd_center(int argc, char **argv)
{
    /* 原点门禁：未回零拒绝归中（认标定系统 calib_home） */
    if (!CenterFSM_IsHomeValid()) {
        printf("Center rejected: M1 not homed, run calib_home 1 first\r\n");
        return;
    }
    /* 可选行程参数（mm）仅作安全上限软限位，不参与停机判据 */
    uint32_t soft = 0;
    if (argc >= 2) {
        uint16_t mm = (uint16_t)strtoul(argv[1], NULL, 10);
        if (mm == 0 || mm > 200) {
            printf("Optional distance range (safety cap): 1~200 mm\r\n");
            return;
        }
        soft = (uint32_t)Alg_MmToPulse(1, mm);
    }
    CenterFSM_SetSoftLimitPulses(soft);
    if (CenterFSM_Start(false)) {
        printf("Center started (sensor-driven, soft limit=%lu pulses)\r\n", (unsigned long)soft);
    }
}

static void cmd_center_demo(int argc, char **argv)
{
    (void)argc; (void)argv;
    printf("Center demo requested (virtual sensors, ensure nest is EMPTY)\r\n");
    CenterFSM_DemoAutoHome();
}

static void cmd_flow_demo(int argc, char **argv)
{
    (void)argc; (void)argv;
    /* 流程演示模式：归中阶段用虚拟传感器(Demo_*)跑完整 LANDING 闭环 */
    if (!CenterFSM_IsHomeValid()) {
        printf("Flow demo rejected: M1 not homed, run calib_home 1 first\r\n");
        return;
    }
    FSM_GetContext()->flow_demo_mode = true;
    FSM_DispatchEvent(EVT_OPEN_LANDING, (FsmEventParam_t){0});
    printf("Flow demo started (LANDING, center uses virtual sensors)\r\n");
}

static void cmd_stop(int argc, char **argv)
{
    (void)argc; (void)argv;
    Alg_StopAll(false);
    /* 停止电机后回 IDLE 并清除流程类型（取消/停止统一入口） */
    FSM_DispatchEvent(EVT_STOP, (FsmEventParam_t){0});
    printf("All axes stopped, flow -> IDLE\r\n");
}

/* ===================== 系统命令（旁路） ===================== */
static void cmd_status(int argc, char **argv)
{
    (void)argc; (void)argv;
    DroneDoorFSM_SendStatusReport();
}

static void cmd_clear_fault(int argc, char **argv)
{
    (void)argc; (void)argv;
    DroneDoorFSM_ClearFault();
    printf("Fault cleared\r\n");
}

static void cmd_debug(int argc, char **argv)
{
    (void)argc; (void)argv;
    FSM_DispatchEvent(EVT_ENTER_DEBUG, (FsmEventParam_t){0});
    printf("Entered DEBUG mode\r\n");
}

static void cmd_exit_debug(int argc, char **argv)
{
    (void)argc; (void)argv;
    FSM_DispatchEvent(EVT_EXIT_DEBUG, (FsmEventParam_t){0});
    printf("Exited DEBUG mode\r\n");
}

/**
 * @brief 日志控制命令
 *   log                     -> 显示当前级别与各模块开关
 *   log level <名|数字>      -> 设置全局级别
 *   log module <名> <on|off> -> 开关某模块日志
 */
static void cmd_log(int argc, char **argv)
{
    if (argc < 2) {
        printf("Log Level: %s (%d)\r\n", Log_LevelToString(Log_GetLevel()), (int)Log_GetLevel());
        printf("Module INI:%s FSM:%s SEN:%s MOT:%s CAN:%s UI:%s SYS:%s CMD:%s\r\n",
               Log_IsModuleEnabled(LOG_MODULE_INIT) ? "ON" : "OFF",
               Log_IsModuleEnabled(LOG_MODULE_FSM) ? "ON" : "OFF",
               Log_IsModuleEnabled(LOG_MODULE_SENSOR) ? "ON" : "OFF",
               Log_IsModuleEnabled(LOG_MODULE_MOTOR) ? "ON" : "OFF",
               Log_IsModuleEnabled(LOG_MODULE_CAN) ? "ON" : "OFF",
               Log_IsModuleEnabled(LOG_MODULE_UI) ? "ON" : "OFF",
               Log_IsModuleEnabled(LOG_MODULE_SYSTEM) ? "ON" : "OFF",
               Log_IsModuleEnabled(LOG_MODULE_CMD) ? "ON" : "OFF");
        printf("Usage:\r\n");
        printf("  log level <none|err|wrn|info|dbg|vrb|0-5>\r\n");
        printf("  log module <ini|fsm|sen|mot|can|ui|sys|cmd|all> <on|off>\r\n");
        return;
    }

    if (strcmp(argv[1], "level") == 0) {
        if (argc < 3) {
            printf("Usage: log level <none|err|wrn|info|dbg|vrb|0-5>\r\n");
            return;
        }
        LogLevel_t lv = Log_StringToLevel(argv[2]);
        if (lv == (LogLevel_t)-1) {
            printf("Invalid level: %s\r\n", argv[2]);
            return;
        }
        Log_SetLevel(lv);
        printf("Log level -> %s\r\n", Log_LevelToString(lv));
        return;
    }

    if (strcmp(argv[1], "module") == 0) {
        if (argc < 4) {
            printf("Usage: log module <ini|fsm|sen|mot|can|ui|sys|cmd|all> <on|off>\r\n");
            return;
        }
        LogModule_t mod = Log_StringToModule(argv[2]);
        if (mod == (LogModule_t)-1) {
            printf("Invalid module: %s\r\n", argv[2]);
            return;
        }
        bool enable;
        if (strcmp(argv[3], "on") == 0)       enable = true;
        else if (strcmp(argv[3], "off") == 0) enable = false;
        else { printf("Invalid arg: %s (use on/off)\r\n", argv[3]); return; }

        if (mod == LOG_MODULE_ALL) {
            for (LogModule_t m = LOG_MODULE_INIT; m <= LOG_MODULE_CMD; m++) {
                Log_SetModuleEnable(m, enable);
            }
            printf("All modules -> %s\r\n", enable ? "ON" : "OFF");
        } else {
            Log_SetModuleEnable(mod, enable);
            printf("Module %s -> %s\r\n", Log_ModuleToString(mod), enable ? "ON" : "OFF");
        }
        return;
    }

    printf("Unknown log subcommand: %s\r\n", argv[1]);
}

/* ===================== 流程事件触发命令（投递状态机事件） ===================== */
static void cmd_home_cmd(int argc, char **argv)
{
    (void)argc; (void)argv;
    FSM_DispatchEvent(EVT_HOME_CMD, (FsmEventParam_t){0});
    printf("Home command event sent (LANDING only)\r\n");
}

static void cmd_home_ack(int argc, char **argv)
{
    (void)argc; (void)argv;
    FSM_DispatchEvent(EVT_HOME_ACK, (FsmEventParam_t){0});
    printf("Home ACK event sent\r\n");
}

static void cmd_takeoff_ack(int argc, char **argv)
{
    (void)argc; (void)argv;
    FSM_DispatchEvent(EVT_TAKEOFF_ACK, (FsmEventParam_t){0});
    printf("Takeoff ACK event sent (TAKEOFF only)\r\n");
}

/* ===================== 标定命令（旁路，参数化轴号） ===================== */
static void cmd_calib_home(int argc, char **argv)
{
    uint8_t axis;
    if (argc < 2 || !cmd_parse_axis(argv[1], &axis)) {
        printf("Usage: calib_home <axis 1-3>\r\n");
        return;
    }
    Alg_CalibHome(axis);
}

static void cmd_calib_end(int argc, char **argv)
{
    uint8_t axis;
    if (argc < 2 || !cmd_parse_axis(argv[1], &axis)) {
        printf("Usage: calib_end <axis 1-3>\r\n");
        return;
    }
    Alg_CalibCalibrateEnd(axis);
}

static void cmd_calib_to_end(int argc, char **argv)
{
    uint8_t axis;
    if (argc < 2 || !cmd_parse_axis(argv[1], &axis)) {
        printf("Usage: calib_to_end <axis 1-3>\r\n");
        return;
    }
    Alg_CalibMoveToEnd(axis);
}

static void cmd_calib_save(int argc, char **argv)
{
    uint8_t axis;
    if (argc < 2 || !cmd_parse_axis(argv[1], &axis)) {
        printf("Usage: calib_save <axis 1-3>\r\n");
        return;
    }
    Alg_CalibSavePosition(axis);
}

static void cmd_calib_param(int argc, char **argv)
{
    uint8_t axis;
    bool is_home;
    if (argc < 5 || !cmd_parse_axis(argv[1], &axis)) {
        printf("Usage: calib_param <axis 1-3> <home|end> <speed> <accel>\r\n");
        return;
    }
    if (strcmp(argv[2], "home") == 0)       is_home = true;
    else if (strcmp(argv[2], "end") == 0)   is_home = false;
    else {
        printf("Usage: calib_param <axis> <home|end> <speed> <accel>\r\n");
        return;
    }
    unsigned long speed = strtoul(argv[3], NULL, 10);
    unsigned long accel = strtoul(argv[4], NULL, 10);
    if (speed < 200 || speed > 50000 || accel < 100 || accel > 5000) {
        printf("Parameter range: speed 200~50000, accel 100~5000\r\n");
        return;
    }
    Alg_CalibSetParam(axis, is_home, (uint16_t)speed, (uint16_t)accel);
}

static void cmd_calib_params(int argc, char **argv)
{
    uint8_t axis;
    if (argc < 2 || !cmd_parse_axis(argv[1], &axis)) {
        printf("Usage: calib_params <axis 1-3>\r\n");
        return;
    }
    Alg_CalibPrintParams(axis);
}

/* ===================== 参数通用读写命令 ===================== */
/* 按ID(十进制/0x十六进制)或名称解析参数ID */
static bool param_parse_id(const char* str, uint16_t* out_id)
{
    if (!str || !*str) return false;

    char* end = NULL;
    long v;
    if (strncmp(str, "0x", 2) == 0 || strncmp(str, "0X", 2) == 0)
        v = strtol(str, &end, 16);
    else
        v = strtol(str, &end, 10);

    if (end && *end == '\0' && v >= 0x0001 && v <= PARAM_ID_LAST)
    {
        *out_id = (uint16_t)v;
        return true;
    }

    /* 按参数名查找 */
    for (uint16_t id = 0x0001; id <= PARAM_ID_LAST; id++)
    {
        Parameter_t p;
        if (ParamStorage_GetInfo(id, &p) == STORAGE_OK &&
            strcmp(p.param_name, str) == 0)
        {
            *out_id = id;
            return true;
        }
    }
    return false;
}

/* 解析数值（0x前缀按16进制，否则10进制） */
static unsigned long param_parse_value(const char* str)
{
    if (strncmp(str, "0x", 2) == 0 || strncmp(str, "0X", 2) == 0)
        return strtoul(str, NULL, 16);
    return strtoul(str, NULL, 10);
}

/* 打印单个参数值 */
static void param_print_value(uint16_t id, const Parameter_t* p)
{
    uint8_t buf[8] = {0};
    if (ParamStorage_Read(id, buf, p->data_size) != STORAGE_OK)
    {
        printf("0x%04X %-20s = <unavailable>\r\n", id, p->param_name);
        return;
    }
    printf("0x%04X %-20s = ", id, p->param_name);
    switch (p->param_type)
    {
        case PARAM_TYPE_UINT8:  printf("%u\r\n", buf[0]); break;
        case PARAM_TYPE_UINT16: printf("%u\r\n", *(uint16_t*)buf); break;
        case PARAM_TYPE_UINT32: printf("%lu\r\n", (unsigned long)*(uint32_t*)buf); break;
        case PARAM_TYPE_FLOAT:  printf("%f\r\n", (double)*(float*)buf); break;
        case PARAM_TYPE_BOOL:   printf("%s\r\n", buf[0] ? "true" : "false"); break;
        case PARAM_TYPE_STRING: printf("%s\r\n", (char*)buf); break;
        default:                printf("?\r\n"); break;
    }
}

static void cmd_param_get(int argc, char **argv)
{
    /* 无参数：列出全部参数 */
    if (argc < 2)
    {
        printf("=== Parameter List ===\r\n");
        for (uint16_t id = 0x0001; id <= PARAM_ID_LAST; id++)
        {
            Parameter_t p;
            if (ParamStorage_GetInfo(id, &p) != STORAGE_OK) continue;
            param_print_value(id, &p);
        }
        return;
    }

    /* 指定参数 */
    uint16_t id;
    if (!param_parse_id(argv[1], &id))
    {
        printf("Unknown parameter: %s\r\n", argv[1]);
        return;
    }
    Parameter_t p;
    if (ParamStorage_GetInfo(id, &p) != STORAGE_OK)
    {
        printf("Parameter 0x%04X not found\r\n", id);
        return;
    }
    param_print_value(id, &p);
}

/* M2/M3 为并联驱动同一套门机构（硬连接），以下参数必须两轴完全一致。
 * 传入其中一个 ID，返回需要同步写入的另一轴 ID；无配对返回 0。
 * 说明：
 *  - 标定块 8 项：M2 0x0026~0x002D <-> M3 0x002E~0x0035（步长 8）
 *  - 逐轴公共参数：默认速度/默认方向/最大速度/加速度
 *    （默认方向不一致会导致同一条指令下两轴反向转，直接扭矩对撞）
 *  - M1 为单轴，不参与同步 */
static uint16_t door_group_mirror_id(uint16_t id)
{
    const uint16_t stride = (uint16_t)(PARAM_ID_M3_HOME_SPEED - PARAM_ID_M2_HOME_SPEED);

    if (id >= PARAM_ID_M2_HOME_SPEED && id <= PARAM_ID_M2_CALIB_FLAGS)
        return (uint16_t)(id + stride);
    if (id >= PARAM_ID_M3_HOME_SPEED && id <= PARAM_ID_M3_CALIB_FLAGS)
        return (uint16_t)(id - stride);

    switch (id)
    {
        case PARAM_ID_DEFAULT_MOTOR2_SPEED: return PARAM_ID_DEFAULT_MOTOR3_SPEED;
        case PARAM_ID_DEFAULT_MOTOR3_SPEED: return PARAM_ID_DEFAULT_MOTOR2_SPEED;
        case PARAM_ID_DEFAULT_MOTOR2_DIR:   return PARAM_ID_DEFAULT_MOTOR3_DIR;
        case PARAM_ID_DEFAULT_MOTOR3_DIR:   return PARAM_ID_DEFAULT_MOTOR2_DIR;
        case PARAM_ID_MOTOR2_MAX_SPEED:     return PARAM_ID_MOTOR3_MAX_SPEED;
        case PARAM_ID_MOTOR3_MAX_SPEED:     return PARAM_ID_MOTOR2_MAX_SPEED;
        case PARAM_ID_MOTOR2_ACCEL:         return PARAM_ID_MOTOR3_ACCEL;
        case PARAM_ID_MOTOR3_ACCEL:         return PARAM_ID_MOTOR2_ACCEL;
        default:                            return 0;
    }
}

static void cmd_param_set(int argc, char **argv)
{
    if (argc < 3)
    {
        printf("Usage: param_set <id|name> <value>\r\n");
        return;
    }
    uint16_t id;
    if (!param_parse_id(argv[1], &id))
    {
        printf("Unknown parameter: %s\r\n", argv[1]);
        return;
    }
    Parameter_t p;
    if (ParamStorage_GetInfo(id, &p) != STORAGE_OK)
    {
        printf("Parameter 0x%04X not found\r\n", id);
        return;
    }
    if (p.access_mode == PARAM_ACCESS_READ_ONLY)
    {
        printf("Parameter 0x%04X is read-only\r\n", id);
        return;
    }

    uint8_t buf[8] = {0};
    bool ok = true;
    switch (p.param_type)
    {
        case PARAM_TYPE_UINT8:
        {
            unsigned long v = param_parse_value(argv[2]);
            if (v > 0xFF) ok = false;
            else buf[0] = (uint8_t)v;
            break;
        }
        case PARAM_TYPE_UINT16:
        {
            unsigned long v = param_parse_value(argv[2]);
            if (v > 0xFFFF) ok = false;
            else *(uint16_t*)buf = (uint16_t)v;
            break;
        }
        case PARAM_TYPE_UINT32:
            *(uint32_t*)buf = (uint32_t)param_parse_value(argv[2]);
            break;
        case PARAM_TYPE_FLOAT:
            *(float*)buf = strtof(argv[2], NULL);
            break;
        case PARAM_TYPE_BOOL:
            if (strcmp(argv[2], "true") == 0 || strcmp(argv[2], "1") == 0) buf[0] = 1;
            else if (strcmp(argv[2], "false") == 0 || strcmp(argv[2], "0") == 0) buf[0] = 0;
            else ok = false;
            break;
        case PARAM_TYPE_STRING:
            if (strlen(argv[2]) >= p.data_size) ok = false;
            else memcpy(buf, argv[2], strlen(argv[2]) + 1);
            break;
        default:
            ok = false;
            break;
    }
    if (!ok)
    {
        printf("Invalid value for parameter: %s\r\n", p.param_name);
        return;
    }

    StorageResult_t r = ParamStorage_Write(id, buf, p.data_size);
    if (r == STORAGE_OK) {
        printf("Parameter 0x%04X %-20s set OK\r\n", id, p.param_name);

        /* M2/M3 门轴组：同一参数镜像到另一轴，保证两轴完全一致 */
        {
            uint16_t id_mirror = door_group_mirror_id(id);
            if (id_mirror != 0) {
                if (ParamStorage_Write(id_mirror, buf, p.data_size) == STORAGE_OK) {
                    printf("Door group sync: 0x%04X -> 0x%04X (M2/M3 kept identical)\r\n",
                           id, id_mirror);
                } else {
                    printf("Door group sync FAILED: 0x%04X\r\n", id_mirror);
                }
            }
        }

        /* 归中参数被修改时立即重载，使新值马上生效（无需重启） */
        CenterFSM_ReloadParams();
        /* 三轴标定参数（0x001E~0x0035）只写 Flash 不会刷新算法 RAM 缓存，
         * 会导致 calib_params 显示与实际运行仍是旧值，故此处同步重载 */
        if (id >= PARAM_ID_M1_HOME_SPEED && id <= PARAM_ID_M3_CALIB_FLAGS) {
            Alg_CalibReloadParams(0);
        }
    } else {
        printf("Parameter set failed: %d\r\n", (int)r);
    }
}

static void cmd_param_reset(int argc, char **argv)
{
    (void)argc; (void)argv;
    StorageResult_t r = ParamStorage_ResetToDefaults();
    if (r == STORAGE_OK) {
        printf("Parameters reset to defaults OK\r\n");
        /* 恢复默认后同步重载归中参数（含清空 Home_Valid）与三轴标定参数 */
        CenterFSM_ReloadParams();
        Alg_CalibReloadParams(0);
    } else {
        printf("Parameter reset failed: %d\r\n", (int)r);
    }
}

/* ===================== 测试命令（旁路） ===================== */
static void cmd_motor(int argc, char **argv)
{
    uint8_t motor  = (uint8_t)strtoul(argv[1], NULL, 10);
    uint16_t speed = (uint16_t)strtoul(argv[2], NULL, 10);
    uint16_t dist_mm = (uint16_t)strtoul(argv[3], NULL, 10);
    uint16_t accel = (uint16_t)strtoul(argv[4], NULL, 10);

    if (motor < 1 || motor > 3) { printf("Motor must be 1 (M1), 2 (M2), or 3 (M3)\r\n"); return; }
    if (speed < 100 || speed > 50000) { printf("Speed range: 100~50000 PPS\r\n"); return; }
    if (dist_mm < 1 || dist_mm > 200) { printf("Distance range: 1~200 mm\r\n"); return; }
    if (accel < 50 || accel > 50000)   { printf("Accel range: 50~50000 PPS/s\r\n"); return; }

    int64_t pulse = Alg_MmToPulse(motor, dist_mm);
    Alg_MoveRel(HW_TO_ALG(motor), pulse, speed, accel, accel);
    printf("M%d moving %dmm (%ld pulses) at %d PPS, accel %d\r\n",
           motor, dist_mm, (long)pulse, speed, accel);
}

static void cmd_move(int argc, char **argv)
{
    uint8_t axis;
    if (argc < 3 || !cmd_parse_axis(argv[1], &axis)) {
        printf("Usage: move <axis 1-3> <pulse>\r\n");
        return;
    }
    int64_t target = atoll(argv[2]);
    Alg_MoveAbs(HW_TO_ALG(axis), target, 2000, 500, 1000);
    printf("Axis %d moving to %ld pulses\r\n", axis, (long)target);
}

static void cmd_rel(int argc, char **argv)
{
    uint8_t axis;
    if (argc < 3 || !cmd_parse_axis(argv[1], &axis)) {
        printf("Usage: rel <axis 1-3> <pulse>\r\n");
        return;
    }
    int64_t offset = atoll(argv[2]);
    Alg_MoveRel(HW_TO_ALG(axis), offset, 2000, 500, 1000);
    printf("Axis %d moving relative %ld pulses\r\n", axis, (long)offset);
}

/* ===================== 网页上位机命令（输出 JSON 到 USART2） ===================== */
static void cmd_get_params(int argc, char **argv)
{
    (void)argc; (void)argv;
    WebSerial_PushParams();
}

static void cmd_list_params(int argc, char **argv)
{
    (void)argc; (void)argv;
    WebSerial_ListParams();
}

static void cmd_save_params(int argc, char **argv)
{
    WebSerial_SaveParams(argc, argv);
}

/* ===================== 命令表 ===================== */
const CmdEntry_t g_cmd_table[] = {
    /* ---- 业务命令（→ 状态机事件） ---- */
    { CMD_OPEN,         "open",      CMD_STATE_IDLE,   1, cmd_open      },
    { CMD_CLOSE,        "close",     CMD_STATE_DOOR_OPENING | CMD_STATE_DOOR_OPEN_WAIT |
                                     CMD_STATE_HOME_CENTERING | CMD_STATE_HOME_ACK_WAIT |
                                     CMD_STATE_HOME_FAILED_WAIT,
                                     0, cmd_close },
    { CMD_CENTER,       "center",      CMD_STATE_IDLE_DEBUG, 0, cmd_center },
    { CMD_CENTER_DEMO,  "center_demo", CMD_STATE_IDLE_DEBUG, 0, cmd_center_demo },
    { CMD_FLOW_DEMO,    "flow_demo",   CMD_STATE_IDLE,      0, cmd_flow_demo },
    { CMD_STOP,         "stop",      CMD_STATE_ALL,    0, cmd_stop      },

    /* ---- 系统命令（旁路） ---- */
    { CMD_STATUS,       "status",    CMD_STATE_ALL,    0, cmd_status       },
    { CMD_CLEAR_FAULT,  "clear_fault", CMD_STATE_FAULT, 0, cmd_clear_fault },
    { CMD_DEBUG,        "debug",     CMD_STATE_IDLE,   0, cmd_debug        },
    { CMD_EXIT_DEBUG,   "exit_debug",CMD_STATE_DEBUG,  0, cmd_exit_debug   },
    { CMD_LOG,          "log",       CMD_STATE_ALL,    0, cmd_log          },

    /* ---- 流程事件触发命令（串口测试/调试） ---- */
    { CMD_HOME_CMD,     "home",       CMD_STATE_DOOR_OPEN_WAIT | CMD_STATE_HOME_FAILED_WAIT | CMD_STATE_FAULT, 0, cmd_home_cmd   },
    { CMD_HOME_ACK,     "home_ack",   CMD_STATE_HOME_ACK_WAIT,  0, cmd_home_ack   },
    { CMD_TAKEOFF_ACK,  "takeoff_ack",CMD_STATE_DOOR_OPEN_WAIT, 0, cmd_takeoff_ack},

    /* ---- 标定命令（旁路，参数化轴号） ---- */
    { CMD_CALIB_HOME,    "calib_home",    CMD_STATE_IDLE_DEBUG_FAULT, 1, cmd_calib_home    },
    { CMD_CALIB_END,     "calib_end",     CMD_STATE_IDLE_DEBUG_FAULT, 1, cmd_calib_end     },
    { CMD_CALIB_TO_END,  "calib_to_end",  CMD_STATE_IDLE_DEBUG_FAULT, 1, cmd_calib_to_end  },
    { CMD_CALIB_SAVE,    "calib_save",    CMD_STATE_IDLE_DEBUG_FAULT, 1, cmd_calib_save    },
    { CMD_CALIB_PARAM,   "calib_param",   CMD_STATE_IDLE_DEBUG_FAULT, 4, cmd_calib_param   },
    { CMD_CALIB_PARAMS,  "calib_params",  CMD_STATE_ALL,        1, cmd_calib_params  },

    /* ---- 参数通用读写命令 ---- */
    { CMD_PARAM_GET,     "param_get",     CMD_STATE_ALL,        0, cmd_param_get     },
    { CMD_PARAM_SET,     "param_set",     CMD_STATE_ALL,        2, cmd_param_set     },
    { CMD_PARAM_RESET,   "param_reset",   CMD_STATE_ALL,        0, cmd_param_reset   },

    /* ---- 测试命令（旁路） ---- */
    { CMD_MOTOR,        "motor",     CMD_STATE_IDLE_DEBUG, 4, cmd_motor },
    { CMD_MOVE,         "move",      CMD_STATE_IDLE_DEBUG, 2, cmd_move  },
    { CMD_REL,          "rel",       CMD_STATE_IDLE_DEBUG, 2, cmd_rel   },

    /* ---- 网页上位机专用命令（输出 JSON） ---- */
    { CMD_GET_PARAMS,   "get_params",  CMD_STATE_ALL, 0,  cmd_get_params  },
    { CMD_LIST_PARAMS,  "list_params", CMD_STATE_ALL, 0,  cmd_list_params },
    { CMD_SAVE_PARAMS,  "save_params", CMD_STATE_ALL, 11, cmd_save_params },
};

const uint16_t g_cmd_table_size = (uint16_t)(sizeof(g_cmd_table) / sizeof(g_cmd_table[0]));
