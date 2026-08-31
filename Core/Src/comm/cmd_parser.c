#include "cmd_defs.h"
#include <string.h>
#include <stdlib.h>

bool Cmd_ParseLine(char *line, int *argc, char *argv[], int max_args)
{
    int len = strlen(line);
    while (len > 0 && (line[len-1] == '\r' || line[len-1] == '\n'))
        line[--len] = '\0';
    if (len == 0) return false;

    *argc = 0;
    char *token = strtok(line, " ");
    while (token != NULL && *argc < max_args) {
        argv[(*argc)++] = token;
        token = strtok(NULL, " ");
    }
    return true;
}

const CmdEntry_t* Cmd_FindEntry(const char *name)
{
    for (int i = 0; i < g_cmd_table_size; i++) {
        if (strcmp(g_cmd_table[i].name, name) == 0)
            return &g_cmd_table[i];
    }
    return NULL;
}

const CmdEntry_t* Cmd_FindEntryByCode(uint16_t code)
{
    for (int i = 0; i < g_cmd_table_size; i++) {
        if (g_cmd_table[i].cmd_code == code)
            return &g_cmd_table[i];
    }
    return NULL;
}