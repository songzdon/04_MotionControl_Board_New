#ifndef __CMD_DEFS_H
#define __CMD_DEFS_H

#include <stdint.h>
#include <stdbool.h>

// ========== 权限级别 ==========
typedef enum {
    PERM_ALWAYS = 0,          // 任何状态都可执行
    PERM_IDLE_OR_DEBUG,       // IDLE 或 DEBUG
    PERM_DEBUG_ONLY,          // 仅 DEBUG
    PERM_FSM_ONLY,            // 仅 FSM 状态（DOOR_OPEN/HOME_RETURN/DOOR_CLOSE）
    PERM_IDLE_ONLY,           // 仅 IDLE
    PERM_FAULT_ONLY,          // 仅 FAULT
} CmdPerm_t;

// ========== 命令处理函数原型 ==========
typedef void (*CmdHandler_t)(int argc, char **argv);

// ========== 单条命令表项 ==========
typedef struct {
    const char *name;          // 命令名
    CmdPerm_t perm;            // 所需权限
    uint8_t min_args;          // 最少参数个数
    CmdHandler_t handler;      // 执行函数
} CmdEntry_t;

// ========== 外部引用 ==========
extern const CmdEntry_t g_cmd_table[];
extern const uint8_t g_cmd_table_size;

// ========== 公共函数 ==========
bool Cmd_ParseLine(char *line, int *argc, char *argv[], int max_args);
const CmdEntry_t* Cmd_FindEntry(const char *name);
bool Cmd_IsPermitted(CmdPerm_t perm);
void Cmd_Execute(int argc, char **argv);

#endif