#include "cmd_defs.h"
#include "motion_alg.h"
#include "drone_door_fsm.h"
#include "log_system.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// ========== 命令处理函数 ==========

// -------- 运动命令 --------
static void cmd_move(int argc, char **argv)
{
    uint8_t axis = (uint8_t)atoi(argv[1]);
    int64_t target = atoll(argv[2]);
    if (axis <= 2) {
        Alg_MoveAbs(axis, target, 2000, 500, 1000);
        printf("Axis %d moving to %ld pulses\r\n", axis, (long)target);
    }
}

static void cmd_rel(int argc, char **argv)
{
    uint8_t axis = (uint8_t)atoi(argv[1]);
    int64_t offset = atoll(argv[2]);
    if (axis <= 2) {
        Alg_MoveRel(axis, offset, 2000, 500, 1000);
        printf("Axis %d moving relative %ld pulses\r\n", axis, (long)offset);
    }
}

static void cmd_home(int argc, char **argv)
{
    Alg_M1DebugHome();
}

static bool cmd_parse_m1_param(int argc, char **argv, uint16_t *speed, uint16_t *accel)
{
    unsigned long speed_value;
    unsigned long accel_value;
    if (argc < 3) return false;
    speed_value = strtoul(argv[1], NULL, 10);
    accel_value = strtoul(argv[2], NULL, 10);
    if (speed_value < 100 || speed_value > 5000 || accel_value < 100 || accel_value > 5000) {
        printf("M1 parameter range: speed 100~5000, accel 100~5000\r\n");
        return false;
    }
    *speed = (uint16_t)speed_value;
    *accel = (uint16_t)accel_value;
    return true;
}

static void cmd_m1_home(int argc, char **argv)
{
    Alg_M1DebugHome();
}

static void cmd_m1_calibrate_end(int argc, char **argv)
{
    Alg_M1DebugCalibrateEnd();
}

static void cmd_m1_to_end(int argc, char **argv)
{
    Alg_M1DebugMoveToEnd();
}

static void cmd_m1_save_pos(int argc, char **argv)
{
    Alg_M1DebugSavePosition();
}

static void cmd_m1_home_param(int argc, char **argv)
{
    uint16_t speed;
    uint16_t accel;
    if (cmd_parse_m1_param(argc, argv, &speed, &accel)) {
        Alg_M1DebugSetHomeParam(speed, accel);
        printf("M1 home parameters saved: speed=%u accel=%u\r\n", speed, accel);
    }
}

static void cmd_m1_end_param(int argc, char **argv)
{
    uint16_t speed;
    uint16_t accel;
    if (cmd_parse_m1_param(argc, argv, &speed, &accel)) {
        Alg_M1DebugSetEndParam(speed, accel);
        printf("M1 end parameters saved: speed=%u accel=%u\r\n", speed, accel);
    }
}

static void cmd_m1_params(int argc, char **argv)
{
    Alg_M1DebugPrintParams();
}

// -------- 单电机测试命令 --------
static void cmd_motor(int argc, char **argv)
{
    uint8_t motor = (uint8_t)atoi(argv[1]);      // 硬件电机号 1-3
    uint16_t speed = (uint16_t)atoi(argv[2]);     // 速度 PPS
    uint16_t dist_mm = (uint16_t)atoi(argv[3]);   // 距离 mm
    uint16_t accel = (uint16_t)atoi(argv[4]);     // 加速度 PPS/s

    if (motor < 1 || motor > 3) {
        printf("Motor must be 1 (M1), 2 (M2), or 3 (M3)\r\n");
        return;
    }
    if (speed < 100 || speed > 50000) {
        printf("Speed range: 100~50000 PPS\r\n");
        return;
    }
    if (dist_mm < 1 || dist_mm > 200) {
        printf("Distance range: 1~200 mm\r\n");
        return;
    }

    int64_t pulse = Alg_MmToPulse(motor, dist_mm);
    uint8_t alg_axis = motor - 1;
    Alg_MoveRel(alg_axis, pulse, speed, accel, accel);
    printf("M%d moving %dmm (%ld pulses) at %d PPS, accel %d\r\n",
           motor, dist_mm, (long)pulse, speed, accel);
}

static void cmd_stop(int argc, char **argv)
{
    Alg_StopAll(false);
    printf("All axes stopped\r\n");
}

// -------- 舱门归位命令 --------
static void cmd_door_home(int argc, char **argv)
{
    uint8_t door = (uint8_t)atoi(argv[1]);
    if (door < 1 || door > 2) {
        printf("Door must be 1 (M2, left) or 2 (M3, right)\r\n");
        return;
    }
    // 读取开门到位位置参数（方案X：归位后坐标=开门目标位置）
    uint16_t center_dist, open_speed, close_speed, accel, open_pos_mm, push_speed, home_search;
    DroneDoorFSM_GetMotionParams(&center_dist, &open_speed, &close_speed, &accel,
                                 &open_pos_mm, &push_speed, &home_search);
    int64_t home_pos_pulse = Alg_MmToPulse(door, open_pos_mm);
    Alg_DoorHomeSearch(door, home_pos_pulse, 3000, 300, 2000, 2000);
    printf("Door %d homing started, home pos = %dmm (%ld pulses)\r\n",
           door, open_pos_mm, (long)home_pos_pulse);
}

// -------- 舱门命令 --------
static void cmd_open(int argc, char **argv)
{
    DroneDoorFSM_HandleCommand("open_land");
    printf("Door open sequence started\r\n");
}

static void cmd_close(int argc, char **argv)
{
    DroneDoorFSM_HandleCommand("close_door");
    printf("Door close sequence started\r\n");
}

static void cmd_fsm_home(int argc, char **argv)
{
    Alg_M1DebugHome();
}

static void cmd_center(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: center <mm>\r\n");
        return;
    }
    uint16_t dist = (uint16_t)atoi(argv[1]);
    Alg_Action_Center(dist);
    printf("Center push %d mm started\r\n", dist);
}

// -------- 状态/调试命令 --------
static void cmd_status(int argc, char **argv)
{
    DroneDoorFSM_SendStatusReport();
}

static void cmd_fault_clear(int argc, char **argv)
{
    DroneDoorFSM_ClearFault();
    printf("Fault cleared\r\n");
}

static void cmd_debug(int argc, char **argv)
{
    DroneDoorFSM_HandleCommand("start_debug");
    printf("Entered DEBUG mode\r\n");
}

static void cmd_exit_debug(int argc, char **argv)
{
    DroneDoorFSM_HandleCommand("exit_debug");
    printf("Exited DEBUG mode\r\n");
}

// -------- 日志命令 --------
/**
 * @brief 日志控制命令
 *   log                     -> 显示当前级别与各模块开关
 *   log level <名|数字>      -> 设置全局级别（none/err/wrn/info/dbg/vrb 或 0-5）
 *   log module <名> <on|off> -> 开关某模块日志（ini/fsm/sen/mot/can/ui/sys/cmd/all）
 */
static void cmd_log(int argc, char **argv)
{
    // 无参数：显示当前状态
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

    // log level <名|数字>
    if (strcmp(argv[1], "level") == 0) {
        if (argc < 3) {
            printf("Usage: log level <none|err|wrn|info|dbg|vrb|0-5>\r\n");
            return;
        }
        LogLevel_t lv = Log_StringToLevel(argv[2]);
        if (lv == (LogLevel_t)-1) {
            printf("Invalid level: %s (use none/err/wrn/info/dbg/vrb or 0-5)\r\n", argv[2]);
            return;
        }
        Log_SetLevel(lv);
        printf("Log level -> %s\r\n", Log_LevelToString(lv));
        return;
    }

    // log module <名> <on|off>
    if (strcmp(argv[1], "module") == 0) {
        if (argc < 4) {
            printf("Usage: log module <ini|fsm|sen|mot|can|ui|sys|cmd|all> <on|off>\r\n");
            return;
        }
        LogModule_t mod = Log_StringToModule(argv[2]);
        if (mod == (LogModule_t)-1) {
            printf("Invalid module: %s (use ini/fsm/sen/mot/can/ui/sys/cmd/all)\r\n", argv[2]);
            return;
        }
        bool enable;
        if (strcmp(argv[3], "on") == 0) {
            enable = true;
        } else if (strcmp(argv[3], "off") == 0) {
            enable = false;
        } else {
            printf("Invalid arg: %s (use on/off)\r\n", argv[3]);
            return;
        }
        if (mod == LOG_MODULE_ALL) {
            // 一键全开/全关所有模块（排除 NONE）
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

// ========== 命令表 ==========
const CmdEntry_t g_cmd_table[] = {
    // 运动命令（IDLE 或 DEBUG）
    { "move",       PERM_IDLE_OR_DEBUG, 2, cmd_move      },
    { "rel",        PERM_IDLE_OR_DEBUG, 2, cmd_rel       },
    { "home",       PERM_IDLE_OR_DEBUG, 0, cmd_home      },
    { "m1_home",    PERM_IDLE_OR_DEBUG, 0, cmd_m1_home   },
    { "m1_calibrate_end", PERM_IDLE_OR_DEBUG, 0, cmd_m1_calibrate_end },
    { "m1_to_end",  PERM_IDLE_OR_DEBUG, 0, cmd_m1_to_end },
    { "m1_save_pos",PERM_IDLE_OR_DEBUG, 0, cmd_m1_save_pos },
    { "m1_home_param", PERM_IDLE_OR_DEBUG, 2, cmd_m1_home_param },
    { "m1_end_param", PERM_IDLE_OR_DEBUG, 2, cmd_m1_end_param },
    { "m1_params", PERM_ALWAYS, 0, cmd_m1_params },
    { "door_home",  PERM_IDLE_OR_DEBUG, 1, cmd_door_home },
    { "motor",      PERM_IDLE_OR_DEBUG, 4, cmd_motor     },
    { "stop",       PERM_ALWAYS,        0, cmd_stop      },

    // 舱门命令（FSM 状态）
    { "open",       PERM_IDLE_OR_DEBUG, 0, cmd_open      },
    { "close",      PERM_FSM_ONLY,      0, cmd_close     },
    { "fsm_home",   PERM_IDLE_OR_DEBUG, 0, cmd_fsm_home  },
    { "center",     PERM_IDLE_OR_DEBUG, 1, cmd_center    },

    // 状态/调试命令
    { "status",     PERM_ALWAYS,        0, cmd_status       },
    { "clear_fault",PERM_FAULT_ONLY,    0, cmd_fault_clear  },
    { "debug",     PERM_IDLE_ONLY,     0, cmd_debug        },
    { "exit_debug",PERM_DEBUG_ONLY,    0, cmd_exit_debug   },
    { "log",        PERM_ALWAYS,        0, cmd_log          },

    // 结束标记
    { NULL, PERM_ALWAYS, 0, NULL }
};
const uint8_t g_cmd_table_size = (sizeof(g_cmd_table) / sizeof(g_cmd_table[0])) - 1;