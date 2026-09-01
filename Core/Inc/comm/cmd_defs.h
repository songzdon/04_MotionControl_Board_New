/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    cmd_defs.h
  * @brief   命令系统定义：统一命令码、状态位图权限、命令表结构
  *
  *          设计要点：
  *          - 命令与事件分离：业务命令(open/close/center)在命令层解析后
  *            转为事件投递状态机；标定/测试/系统命令旁路直接执行
  *          - 权限用"状态位图"表达，每条命令声明允许执行的状态集合
  *          - CAN/串口/按键/UI 统一映射到 CmdCode_t，单一命令表分发
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef CMD_DEFS_H
#define CMD_DEFS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* 状态机核心（状态枚举，用于权限位图） */
#include "fsm_core.h"

/* ====================== 状态位图 ====================== */
typedef uint16_t CmdStateMask_t;

#define CMD_STATE_IDLE            (1U << SYS_STATE_IDLE)
#define CMD_STATE_HOMING          (1U << SYS_STATE_HOMING)
#define CMD_STATE_DOOR_OPENING    (1U << SYS_STATE_DOOR_OPENING)
#define CMD_STATE_DOOR_OPEN_WAIT  (1U << SYS_STATE_DOOR_OPEN_WAIT)
#define CMD_STATE_HOME_CENTERING  (1U << SYS_STATE_HOME_CENTERING)
#define CMD_STATE_HOME_ACK_WAIT   (1U << SYS_STATE_HOME_ACK_WAIT)
#define CMD_STATE_HOME_FAILED_WAIT (1U << SYS_STATE_HOME_FAILED_WAIT)
#define CMD_STATE_DOOR_CLOSING    (1U << SYS_STATE_DOOR_CLOSING)
#define CMD_STATE_FAULT           (1U << SYS_STATE_FAULT)
#define CMD_STATE_DEBUG           (1U << SYS_STATE_DEBUG)
#define CMD_STATE_ALL             (0xFFFFU)

/* 常用组合 */
#define CMD_STATE_IDLE_DEBUG      (CMD_STATE_IDLE | CMD_STATE_DEBUG)
/* 标定/手动回零命令：允许在 FAULT 态执行，作为清障后手动回零恢复手段 */
#define CMD_STATE_IDLE_DEBUG_FAULT (CMD_STATE_IDLE_DEBUG | CMD_STATE_FAULT)

/* ====================== 统一命令码 ====================== */
typedef enum {
    CMD_NONE = 0,

    /* ---- 业务命令（转事件进状态机） ---- */
    CMD_OPEN,                     /* open <landing|takeoff> */
    CMD_CLOSE,                    /* close */
    CMD_CENTER,                   /* center [mm]：归中启动（mm 仅作安全上限软限位） */
    CMD_CENTER_DEMO,              /* center_demo：演示模式归中（虚拟传感器，机巢须空载） */
    CMD_FLOW_DEMO,                /* flow_demo：降落流程演示（开门→演示归中→等确认→关门） */
    CMD_STOP,                     /* stop */

    /* ---- 系统命令（旁路） ---- */
    CMD_STATUS,                   /* status */
    CMD_CLEAR_FAULT,              /* clear_fault */
    CMD_DEBUG,                    /* debug */
    CMD_EXIT_DEBUG,               /* exit_debug */
    CMD_LOG,                      /* log ... */

    /* ---- 流程事件触发命令（串口测试/调试用，投递状态机事件） ---- */
    CMD_HOME_CMD,                 /* home：上位归中指令(仅 LANDING 流程生效) */
    CMD_HOME_ACK,                 /* home_ack：归中完成确认 */
    CMD_TAKEOFF_ACK,              /* takeoff_ack：起飞出舱确认 */

    /* ---- 标定命令（旁路，参数化轴号） ---- */
    CMD_CALIB_HOME,               /* calib_home <axis> */
    CMD_CALIB_END,                /* calib_end <axis> */
    CMD_CALIB_TO_END,             /* calib_to_end <axis> */
    CMD_CALIB_SAVE,               /* calib_save <axis> */
    CMD_CALIB_PARAM,              /* calib_param <axis> <home|end> <speed> <accel> */
    CMD_CALIB_PARAMS,             /* calib_params <axis> */

    /* ---- 参数通用读写命令（直接访问参数存储） ---- */
    CMD_PARAM_GET,                /* param_get [id|name]：不指定则列出全部 */
    CMD_PARAM_SET,                /* param_set <id|name> <value> */
    CMD_PARAM_RESET,              /* param_reset：恢复系统/用户参数为默认值 */

    /* ---- 测试命令（旁路） ---- */
    CMD_MOTOR,                    /* motor <m> <speed> <dist> <accel> */
    CMD_MOVE,                     /* move <axis> <pulse> */
    CMD_REL,                      /* rel <axis> <pulse> */

    /* ---- 网页上位机专用命令（Web Serial，输出 JSON） ---- */
    CMD_GET_PARAMS,               /* get_params：读取 11 项运动参数 */
    CMD_LIST_PARAMS,              /* list_params：枚举全部参数 */
    CMD_SAVE_PARAMS,              /* save_params <11值>：保存运动参数 */

    CMD_COUNT
} CmdCode_t;

/* ====================== 命令处理函数原型 ====================== */
typedef void (*CmdHandler_t)(int argc, char **argv);

/* ====================== 单条命令表项 ====================== */
typedef struct {
    uint16_t       cmd_code;         /* 统一命令码 */
    const char*    name;             /* 命令名 */
    CmdStateMask_t allowed_states;   /* 允许执行的状态位图 */
    uint8_t        min_args;         /* 最少参数个数 */
    CmdHandler_t   handler;          /* 执行函数 */
} CmdEntry_t;

/* ====================== 外部引用 ====================== */
extern const CmdEntry_t g_cmd_table[];
extern const uint16_t   g_cmd_table_size;

/* ====================== 公共函数 ====================== */
bool Cmd_ParseLine(char *line, int *argc, char *argv[], int max_args);
const CmdEntry_t* Cmd_FindEntry(const char *name);
const CmdEntry_t* Cmd_FindEntryByCode(uint16_t code);
bool Cmd_IsPermitted(const CmdEntry_t* entry);
void Cmd_Execute(int argc, char **argv);
bool Cmd_ExecuteByCode(uint16_t code, int argc, char **argv);

#ifdef __cplusplus
}
#endif

#endif /* CMD_DEFS_H */
