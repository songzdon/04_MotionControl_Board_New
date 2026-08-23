/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    cmd_executor.c
  * @brief   命令执行器：权限（状态位图）校验 + 统一分发
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "cmd_defs.h"
#include "drone_door_fsm.h"
#include <stdio.h>

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* ====================== 权限校验 ====================== */
/**
 * @brief 校验命令在当前状态下是否允许执行（状态位图）
 */
bool Cmd_IsPermitted(const CmdEntry_t* entry)
{
    if (!entry) return false;
    if (entry->allowed_states == CMD_STATE_ALL) return true;

    SystemState_t state = DroneDoorFSM_GetCurrentState();
    if (state >= SYS_STATE_COUNT) return false;

    return (entry->allowed_states & (1U << (uint16_t)state)) != 0;
}

/* 业务命令需在位置基准建立（上电回零完成）后才能执行 */
static bool Cmd_RequiresHomed(uint16_t code)
{
    return (code == CMD_OPEN_LANDING || code == CMD_OPEN_TAKEOFF ||
            code == CMD_CLOSE || code == CMD_CENTER);
}

/* 业务命令前置检查：未回零则拒绝 */
static bool Cmd_CheckHomed(const CmdEntry_t* entry)
{
    if (!Cmd_RequiresHomed(entry->cmd_code)) return true;
    if (FSM_GetContext()->homed) return true;
    printf("Command '%s' rejected: power-on homing required first (HOMING state)\r\n",
           entry->name);
    return false;
}

/* ====================== 字符串命令分发（串口入口） ====================== */
void Cmd_Execute(int argc, char **argv)
{
    if (argc == 0) return;

    const CmdEntry_t *entry = Cmd_FindEntry(argv[0]);
    if (!entry) {
        printf("Unknown command: %s\r\n", argv[0]);
        return;
    }

    if (argc - 1 < entry->min_args) {
        printf("Usage: %s requires at least %d argument(s)\r\n",
               entry->name, entry->min_args);
        return;
    }

    if (!Cmd_IsPermitted(entry)) {
        printf("Command '%s' not permitted in current state\r\n", entry->name);
        return;
    }

    /* 业务命令需先完成上电回零 */
    if (!Cmd_CheckHomed(entry)) return;

    entry->handler(argc, argv);
}

/* ====================== 命令码分发（CAN/按键/UI 入口） ====================== */
bool Cmd_ExecuteByCode(uint16_t code, int argc, char **argv)
{
    const CmdEntry_t *entry = Cmd_FindEntryByCode(code);
    if (!entry) return false;

    if (argc - 1 < entry->min_args) return false;
    if (!Cmd_IsPermitted(entry)) return false;

    /* 业务命令需先完成上电回零 */
    if (!Cmd_CheckHomed(entry)) return false;

    entry->handler(argc, argv);
    return true;
}
