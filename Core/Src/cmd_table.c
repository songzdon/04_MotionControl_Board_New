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
#include "motion_alg.h"
#include "log_system.h"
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
    (void)argc; (void)argv;
    FSM_DispatchEvent(EVT_CLOSE, (FsmEventParam_t){0});
    printf("Close sequence started\r\n");
}

static void cmd_center(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: center <mm>\r\n");
        return;
    }
    uint16_t dist = (uint16_t)strtoul(argv[1], NULL, 10);
    if (dist == 0 || dist > 200) {
        printf("Distance range: 1~200 mm\r\n");
        return;
    }
    Alg_Action_Center(dist);
    printf("Center push %d mm started\r\n", dist);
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
    if (speed < 100 || speed > 5000 || accel < 100 || accel > 5000) {
        printf("Parameter range: speed 100~5000, accel 100~5000\r\n");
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

/* ===================== 命令表 ===================== */
const CmdEntry_t g_cmd_table[] = {
    /* ---- 业务命令（→ 状态机事件） ---- */
    { CMD_OPEN,         "open",      CMD_STATE_IDLE,   1, cmd_open      },
    { CMD_CLOSE,        "close",     CMD_STATE_DOOR_OPENING | CMD_STATE_DOOR_OPEN_WAIT |
                                     CMD_STATE_HOME_CENTERING | CMD_STATE_HOME_ACK_WAIT |
                                     CMD_STATE_HOME_FAILED_WAIT,
                                     0, cmd_close },
    { CMD_CENTER,       "center",    CMD_STATE_IDLE_DEBUG, 1, cmd_center },
    { CMD_STOP,         "stop",      CMD_STATE_ALL,    0, cmd_stop      },

    /* ---- 系统命令（旁路） ---- */
    { CMD_STATUS,       "status",    CMD_STATE_ALL,    0, cmd_status       },
    { CMD_CLEAR_FAULT,  "clear_fault", CMD_STATE_FAULT, 0, cmd_clear_fault },
    { CMD_DEBUG,        "debug",     CMD_STATE_IDLE,   0, cmd_debug        },
    { CMD_EXIT_DEBUG,   "exit_debug",CMD_STATE_DEBUG,  0, cmd_exit_debug   },
    { CMD_LOG,          "log",       CMD_STATE_ALL,    0, cmd_log          },

    /* ---- 流程事件触发命令（串口测试/调试） ---- */
    { CMD_HOME_CMD,     "home",       CMD_STATE_DOOR_OPEN_WAIT | CMD_STATE_HOME_FAILED_WAIT, 0, cmd_home_cmd   },
    { CMD_HOME_ACK,     "home_ack",   CMD_STATE_HOME_ACK_WAIT,  0, cmd_home_ack   },
    { CMD_TAKEOFF_ACK,  "takeoff_ack",CMD_STATE_DOOR_OPEN_WAIT, 0, cmd_takeoff_ack},

    /* ---- 标定命令（旁路，参数化轴号） ---- */
    { CMD_CALIB_HOME,    "calib_home",    CMD_STATE_IDLE_DEBUG, 1, cmd_calib_home    },
    { CMD_CALIB_END,     "calib_end",     CMD_STATE_IDLE_DEBUG, 1, cmd_calib_end     },
    { CMD_CALIB_TO_END,  "calib_to_end",  CMD_STATE_IDLE_DEBUG, 1, cmd_calib_to_end  },
    { CMD_CALIB_SAVE,    "calib_save",    CMD_STATE_IDLE_DEBUG, 1, cmd_calib_save    },
    { CMD_CALIB_PARAM,   "calib_param",   CMD_STATE_IDLE_DEBUG, 4, cmd_calib_param   },
    { CMD_CALIB_PARAMS,  "calib_params",  CMD_STATE_ALL,        1, cmd_calib_params  },

    /* ---- 测试命令（旁路） ---- */
    { CMD_MOTOR,        "motor",     CMD_STATE_IDLE_DEBUG, 4, cmd_motor },
    { CMD_MOVE,         "move",      CMD_STATE_IDLE_DEBUG, 2, cmd_move  },
    { CMD_REL,          "rel",       CMD_STATE_IDLE_DEBUG, 2, cmd_rel   },
};

const uint16_t g_cmd_table_size = (uint16_t)(sizeof(g_cmd_table) / sizeof(g_cmd_table[0]));
