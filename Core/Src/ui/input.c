#include "ui/input.h"
#include "ui/app.h"
#include "key.h"

void Input_Init(void)
{
    /* 预留 */
}

/* 由 system_control.c 的 KEY_EventHandler 调用，将 KeyEvent_t 映射为统一输入 */
void Input_OnKeyEvent(uint8_t key_id, uint8_t key_event)
{
    InputEvent_t evt;
    evt.src    = INPUT_SRC_KEY;
    evt.key_id = key_id;

    switch ((KeyEvent_t)key_event) {
        case KEY_EVENT_PRESS:   evt.type = INPUT_EVT_KEY_PRESS;  break;
        case KEY_EVENT_RELEASE: evt.type = INPUT_EVT_KEY_RELEASE; break;
        default: return;
    }
    App_DispatchInput(&evt);
}
