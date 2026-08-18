#include "cmd_defs.h"
#include "drone_door_fsm.h"
#include <stdio.h>

bool Cmd_IsPermitted(CmdPerm_t perm)
{
    SystemState_t state = DroneDoorFSM_GetCurrentState();
    
    switch (perm) {
        case PERM_ALWAYS:       return true;
        case PERM_IDLE_OR_DEBUG:return (state == SYS_STATE_IDLE || state == SYS_STATE_DEBUG);
        case PERM_DEBUG_ONLY:   return (state == SYS_STATE_DEBUG);
        case PERM_FSM_ONLY:     return (state == SYS_STATE_DOOR_OPEN || 
                                        state == SYS_STATE_HOME_RETURN || 
                                        state == SYS_STATE_DOOR_CLOSE);
        case PERM_IDLE_ONLY:    return (state == SYS_STATE_IDLE);
        case PERM_FAULT_ONLY:   return (state == SYS_STATE_FAULT);
        default:                return false;
    }
}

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

    if (!Cmd_IsPermitted(entry->perm)) {
        printf("Command '%s' not permitted in current state\r\n", entry->name);
        return;
    }

    entry->handler(argc, argv);
}