#include "ui.h"
#include "drone_door_fsm.h"
#include "sensor_detect.h"
#include "motion_alg.h"
#include "motor_control.h"
#include "led_control.h"
#include <stdio.h>

// ==================== 辅助函数：状态颜色 ====================
static lv_color_t get_state_color(SystemState_t state)
{
    switch (state) {
        case SYS_STATE_IDLE:      return COLOR_GREEN;
        case SYS_STATE_HOMING:
        case SYS_STATE_DOOR_OPENING:
        case SYS_STATE_DOOR_OPEN_WAIT:
        case SYS_STATE_HOME_CENTERING:
        case SYS_STATE_HOME_ACK_WAIT:
        case SYS_STATE_HOME_FAILED_WAIT:
        case SYS_STATE_DOOR_CLOSING:
        case SYS_STATE_DEBUG:     return COLOR_YELLOW;
        case SYS_STATE_FAULT:     return COLOR_RED;
        default:                  return lv_color_hex(0x9E9E9E);
    }
}

// ==================== 速度颜色辅助（去重） ====================
static lv_color_t speed_color(uint32_t pps)
{
    if (pps < 1000) return COLOR_GREEN;
    if (pps < 3000) return COLOR_YELLOW;
    return COLOR_RED;
}

// ==================== 故障描述 ====================
static const char* fault_description(uint16_t code)
{
    switch (code) {
        case 0x0000: return "No Fault";
        case 0x0010: return "E-Stop Triggered";
        case 0x0011: return "Timeout";
        case 0x0012: return "Sensor Error";
        case 0x0015: return "Motor Alarm";
        case 0x0101: return "Door1 Collision";
        case 0x0102: return "Door2 Collision";
        default: return "Unknown Fault";
    }
}

// ==================== LED 颜色辅助 ====================
static void set_led_color(lv_obj_t *led, lv_color_t color)
{
    if (!led) return;
    lv_led_set_color(led, color);
    lv_led_set_brightness(led, 255);
}

// ==================== mm 换算辅助 ====================
// 换算关系：1mm = SUBDIV / LEAD_MM 脉冲（当前 LEAD_MM=5, SUBDIV=2000 → 1mm=400脉冲）
// 说明：Alg_PulseToMm 会对负脉冲取绝对值且向下取整，无法满足"带符号+四舍五入"，
//       故在此自行换算（系数与 motion_alg.c 一致）。

// 位置脉冲 → 带符号毫米（四舍五入）
static int64_t pos_to_mm(uint8_t hw_axis, int64_t pulse)
{
    uint32_t subdiv = 2000;
    switch (hw_axis) {
        case 1: subdiv = SUBDIV_AXIS1; break;
        case 2: subdiv = SUBDIV_AXIS2; break;
        case 3: subdiv = SUBDIV_AXIS3; break;
        default: break;
    }
    if (subdiv == 0) return 0;
    int64_t half = (int64_t)subdiv / 2;
    if (pulse >= 0) {
        return (pulse * (int64_t)LEAD_MM + half) / subdiv;
    } else {
        return (pulse * (int64_t)LEAD_MM - half) / subdiv;
    }
}

// 速度 PPS → mm/s（四舍五入，速度无符号）
static uint32_t pps_to_mms(uint8_t hw_axis, uint32_t pps)
{
    uint32_t subdiv = 2000;
    switch (hw_axis) {
        case 1: subdiv = SUBDIV_AXIS1; break;
        case 2: subdiv = SUBDIV_AXIS2; break;
        case 3: subdiv = SUBDIV_AXIS3; break;
        default: break;
    }
    if (subdiv == 0) return 0;
    return (uint32_t)(((uint64_t)pps * LEAD_MM + subdiv / 2) / subdiv);
}

// ==================== 主更新函数 ====================
void ui_update_data(void)
{
    char buf[80];

    // ===== 获取系统状态 =====
    SystemState_t state = DroneDoorFSM_GetCurrentState();
    bool estop = DroneDoorFSM_CheckEmergencyStop();
    uint16_t fault_code = DroneDoorFSM_GetFaultCode();

    // ===== 获取电机数据 =====
    int64_t pos[3] = {
        Alg_GetCurrentPulse(0),
        Alg_GetCurrentPulse(1),
        Alg_GetCurrentPulse(2)
    };
    uint32_t speed[3] = {
        Alg_GetCurrentSpeed(0),
        Alg_GetCurrentSpeed(1),
        Alg_GetCurrentSpeed(2)
    };

    // ===== 获取门状态 =====
    bool door1_clamped = SensorDetect_IsDoorClamped(1);
    bool door2_clamped = SensorDetect_IsDoorClamped(2);
    bool door1_open = SensorDetect_IsDoorOpen(1);
    bool door2_open = SensorDetect_IsDoorOpen(2);

    // ===== 系统运行时长 =====
    static uint32_t boot_tick = 0;
    if (boot_tick == 0) boot_tick = HAL_GetTick();
    uint32_t elapsed = (HAL_GetTick() - boot_tick) / 1000;  // 秒
    uint32_t hh = elapsed / 3600;
    uint32_t mm = (elapsed % 3600) / 60;
    uint32_t ss = elapsed % 60;

    // ================================================================
    // 系统运行时长（变化检测：秒数变化才更新）
    // ================================================================
    static uint32_t last_uptime_sec = 0xFFFFFFFF;
    if (ui_ctx.main_uptime_label) {
        if (elapsed != last_uptime_sec) {
            last_uptime_sec = elapsed;
            sprintf(buf, "UP %02lu:%02lu:%02lu", hh, mm, ss);
            lv_label_set_text(ui_ctx.main_uptime_label, buf);
        }
    }

    // ================================================================
    // 页面1：主监控
    // ================================================================
    if (ui_ctx.current_page == PAGE_MAIN)
    {
        // 状态标签 + LED（变化检测）
        static SystemState_t last_state = (SystemState_t)0xFF;
        if (state != last_state) {
            last_state = state;
            if (ui_ctx.main_state_label) {
                lv_label_set_text(ui_ctx.main_state_label, DroneDoorFSM_GetStateDescription(state));
                lv_obj_set_style_text_color(ui_ctx.main_state_label, get_state_color(state), 0);
            }
            if (ui_ctx.main_state_led) {
                set_led_color(ui_ctx.main_state_led, get_state_color(state));
            }
        }

        // 急停（变化检测）
        static bool last_estop = false;
        if (estop != last_estop) {
            last_estop = estop;
            if (ui_ctx.main_estop_label) {
                lv_label_set_text(ui_ctx.main_estop_label, estop ? "E-Stop: ON" : "E-Stop: OFF");
                lv_obj_set_style_text_color(ui_ctx.main_estop_label, estop ? COLOR_RED : COLOR_GREEN, 0);
            }
            if (ui_ctx.main_estop_led) {
                set_led_color(ui_ctx.main_estop_led, estop ? COLOR_RED : lv_color_hex(0x888888));
            }
        }

        // 故障（变化检测）
        static uint16_t last_fault = 0xFFFF;
        if (fault_code != last_fault) {
            last_fault = fault_code;
            if (ui_ctx.main_fault_label) {
                if (fault_code == 0) {
                    lv_label_set_text(ui_ctx.main_fault_label, "Fault: 0x0000 (None)");
                } else {
                    sprintf(buf, "Fault: 0x%04X", fault_code);
                    lv_label_set_text(ui_ctx.main_fault_label, buf);
                }
            }
            if (ui_ctx.main_fault_led) {
                set_led_color(ui_ctx.main_fault_led, fault_code == 0 ? COLOR_GREEN : COLOR_RED);
            }
        }

        // 位置数字：只有内容变化时才改写 LVGL 标签，避免每次刷新都触发LCD重绘
        static int64_t last_pos[3] = {INT64_MIN, INT64_MIN, INT64_MIN};
        lv_obj_t *pos_lbls[3] = { ui_ctx.main_pos1_label, ui_ctx.main_pos2_label, ui_ctx.main_pos3_label };
        for (int i = 0; i < 3; i++) {
            if (pos_lbls[i] && pos[i] != last_pos[i]) {
                last_pos[i] = pos[i];
                int64_t mm = pos_to_mm(i + 1, pos[i]);
                sprintf(buf, "M%d:%ldmm,%ldpulse", i + 1, (long)mm, (long)pos[i]);
                lv_label_set_text(pos_lbls[i], buf);
            }
        }
        // 速度：只有PPS变化时才改写标签和颜色
        static uint32_t last_speed[3] = {UINT32_MAX, UINT32_MAX, UINT32_MAX};
        for (int i = 0; i < 3; i++) {
            lv_obj_t *lbl = (i == 0) ? ui_ctx.main_speed1_label :
                            (i == 1) ? ui_ctx.main_speed2_label : ui_ctx.main_speed3_label;
            if (lbl && speed[i] != last_speed[i]) {
                last_speed[i] = speed[i];
                uint32_t mms = pps_to_mms(i + 1, speed[i]);
                sprintf(buf, "M%d:%lumm/s,%lupps", i + 1, (unsigned long)mms, (unsigned long)speed[i]);
                lv_label_set_text(lbl, buf);
                lv_obj_set_style_text_color(lbl, speed_color(speed[i]), 0);
            }
        }

        // 门状态（夹紧→红色，变化检测）
        static bool last_door_clamped[2] = {false, false};
        static bool last_door_open[2] = {false, false};
        for (int i = 0; i < 2; i++) {
            bool clamped = (i == 0) ? door1_clamped : door2_clamped;
            bool open = (i == 0) ? door1_open : door2_open;
            if (clamped != last_door_clamped[i] || open != last_door_open[i]) {
                last_door_clamped[i] = clamped;
                last_door_open[i] = open;
                lv_obj_t *lbl = (i == 0) ? ui_ctx.main_door1_label : ui_ctx.main_door2_label;
                lv_obj_t *led = (i == 0) ? ui_ctx.main_door1_led : ui_ctx.main_door2_led;

                const char *desc = clamped ? "CLAMPED!" : (open ? "Open" : "Closed");
                lv_color_t c = clamped ? COLOR_RED : (open ? COLOR_YELLOW : COLOR_GREEN);
                if (lbl) {
                    sprintf(buf, "Door%d: %s", i + 1, desc);
                    lv_label_set_text(lbl, buf);
                    lv_obj_set_style_text_color(lbl, c, 0);
                }
                if (led) set_led_color(led, c);
            }
        }
    }

    // ================================================================
    // 页面2：参数调整
    // ================================================================
    if (ui_ctx.current_page == PAGE_PARAM)
    {
        const char *ranges[] = {"[10~1000]", "[100~5000]", "[100~5000]", "[100~5000]",
                                "[10~1000]", "[500~5000]", "[500~5000]",
                                "[200~5000]", "[200~5000]", "[200~5000]", "[0~1]"};
        uint16_t vals[] = {
            ui_ctx.params.center_distance,
            ui_ctx.params.door_speed,
            ui_ctx.params.door_close_speed,
            ui_ctx.params.acceleration,
            ui_ctx.params.door_open_pos,
            ui_ctx.params.center_push_speed,
            ui_ctx.params.home_search_speed,
            ui_ctx.params.motor1_max_speed,
            ui_ctx.params.motor2_max_speed,
            ui_ctx.params.motor3_max_speed,
            ui_ctx.params.center_direction
        };
        for (int i = 0; i < UI_PARAM_COUNT; i++) {
            if (ui_ctx.param_values[i]) {
                sprintf(buf, "%d  %s", vals[i], ranges[i]);
                lv_label_set_text(ui_ctx.param_values[i], buf);
            }
        }
    }

    // ================================================================
    // 页面4：故障诊断
    // ================================================================
    if (ui_ctx.current_page == PAGE_FAULT)
    {
        if (ui_ctx.fault_current_code) {
            sprintf(buf, "0x%04X", fault_code);
            lv_label_set_text(ui_ctx.fault_current_code, buf);
            lv_obj_set_style_text_color(ui_ctx.fault_current_code,
                fault_code == 0 ? COLOR_GREEN : COLOR_RED, 0);
        }
        if (ui_ctx.fault_current_desc) {
            lv_label_set_text(ui_ctx.fault_current_desc, fault_description(fault_code));
            lv_obj_set_style_text_color(ui_ctx.fault_current_desc,
                fault_code == 0 ? COLOR_GREEN : COLOR_RED, 0);
        }
    }

    // ================================================================
    // 页面5：GPIO输入监控
    // ================================================================
    if (ui_ctx.current_page == PAGE_GPIO_IN)
    {
        // ---- 输入传感器（8个）：D1C/D1O/D2C/D2O/HML(归中左限位)/M1A/M2A/M3A ----
        static bool last_in[8] = {0};
        bool in_states[8] = {
            SensorDetect_IsDoorClamped(1),
            SensorDetect_IsDoorOpen(1),
            SensorDetect_IsDoorClamped(2),
            SensorDetect_IsDoorOpen(2),
            SensorDetect_IsHomeFound(),
            SensorDetect_IsMotorAlarm(1),
            SensorDetect_IsMotorAlarm(2),
            SensorDetect_IsMotorAlarm(3)
        };

        for (int i = 0; i < 8; i++) {
            
            if (ui_ctx.gpio_in_leds[i] && in_states[i] != last_in[i]) {
                last_in[i] = in_states[i];
                lv_led_set_color(ui_ctx.gpio_in_leds[i],
                    in_states[i] ? COLOR_GREEN : lv_color_hex(0x888888));
                lv_led_set_brightness(ui_ctx.gpio_in_leds[i], in_states[i] ? 255 : 64);
            }
        }

        // ---- EXT/扩展传感器：HMR=归中右限位(led8) 始终显示；E2~E7(led10~15) 按宏开关 ----
        // 注意：led9 固定为急停输入（EST），E2 从 led10 开始
#if EXT_SENSORS_ENABLED
        static bool last_ext[7] = {0};
        const uint8_t ext_led_idx[7] = {8, 10, 11, 12, 13, 14, 15}; // HMR, E2..E7
        const int ext_loop = 7;
#else
        static bool last_ext[1] = {0};
        const uint8_t ext_led_idx[1] = {8};                          // 仅 HMR
        const int ext_loop = 1;
#endif
        for (int i = 0; i < ext_loop; i++) {
            uint8_t lidx = ext_led_idx[i];
            if (ui_ctx.gpio_in_leds[lidx]) {
                bool triggered = SensorDetect_IsExtTriggered(i + 1);
                if (triggered != last_ext[i]) {
                    last_ext[i] = triggered;
                    lv_led_set_color(ui_ctx.gpio_in_leds[lidx],
                        triggered ? COLOR_GREEN : lv_color_hex(0x888888));
                    lv_led_set_brightness(ui_ctx.gpio_in_leds[lidx], triggered ? 255 : 64);
                }
            }
        }

        // ---- 急停输入（PE9 光耦，led9）：按下(低电平)=红色 ----
        static bool last_estop_in = false;
        bool estop_in = (HAL_GPIO_ReadPin(EMERGENCY_STOP_GPIO_Port, EMERGENCY_STOP_Pin) == GPIO_PIN_RESET);
        if (ui_ctx.gpio_in_leds[9] && estop_in != last_estop_in) {
            last_estop_in = estop_in;
            lv_led_set_color(ui_ctx.gpio_in_leds[9],
                estop_in ? COLOR_RED : lv_color_hex(0x888888));
            lv_led_set_brightness(ui_ctx.gpio_in_leds[9], estop_in ? 255 : 64);
        }
    }

    // ================================================================
    // 页面6：GPIO输出监控
    // ================================================================
    if (ui_ctx.current_page == PAGE_GPIO_OUT)
    {
        // ---- 电机输出（M1/M2/M3）：方向/启动 ----
        static bool last_dir[3] = {0};
        static bool last_run[3] = {0};
        for (int m = 0; m < 3; m++) {
            MotorHwHandle_t *hw = MC_GetHwStatus(m + 1);
            if (!hw) continue;

            int base = m * 2;

            // 方向（DIR 引脚电平）
            bool dir = hw->direction;
            if (dir != last_dir[m] && ui_ctx.gpio_out_leds[base + 0]) {
                last_dir[m] = dir;
                lv_led_set_color(ui_ctx.gpio_out_leds[base + 0],
                    dir ? COLOR_BLUE : lv_color_hex(0x888888));
                lv_led_set_brightness(ui_ctx.gpio_out_leds[base + 0], dir ? 255 : 64);
            }

            // 启动（PWM 是否在输出脉冲）
            bool run = (hw->state == MOTOR_HW_RUN);
            if (run != last_run[m] && ui_ctx.gpio_out_leds[base + 1]) {
                last_run[m] = run;
                lv_led_set_color(ui_ctx.gpio_out_leds[base + 1],
                    run ? COLOR_YELLOW : lv_color_hex(0x888888));
                lv_led_set_brightness(ui_ctx.gpio_out_leds[base + 1], run ? 255 : 64);
            }
        }

        // ---- LED 指示灯（L0~L3） ----
        static bool last_led[4] = {0};
        for (int i = 0; i < 4; i++) {
            int idx = 6 + i;
            if (ui_ctx.gpio_out_leds[idx]) {
                bool on = LED_GetState(i);
                if (on != last_led[i]) {
                    last_led[i] = on;
                    lv_led_set_color(ui_ctx.gpio_out_leds[idx],
                        on ? COLOR_GREEN : lv_color_hex(0x888888));
                    lv_led_set_brightness(ui_ctx.gpio_out_leds[idx], on ? 255 : 64);
                }
            }
        }
    }
}