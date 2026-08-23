/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    fsm_states.h
  * @brief   状态机 - 各状态 Enter/Exit/Process 处理器声明
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef FSM_STATES_H
#define FSM_STATES_H

#ifdef __cplusplus
extern "C" {
#endif

#include "fsm_core.h"

/* USER CODE BEGIN EFP */

/* ===================== 各状态处理器（Enter/Exit/Process） ===================== */

/* IDLE */
void FSM_Idle_Enter(void);
void FSM_Idle_Exit(void);
void FSM_Idle_Process(void);

/* HOMING（上电强制回零） */
void FSM_Homing_Enter(void);
void FSM_Homing_Exit(void);
void FSM_Homing_Process(void);

/* DOOR_OPENING */
void FSM_DoorOpening_Enter(void);
void FSM_DoorOpening_Exit(void);
void FSM_DoorOpening_Process(void);

/* DOOR_OPEN_WAIT */
void FSM_DoorOpenWait_Enter(void);
void FSM_DoorOpenWait_Exit(void);
void FSM_DoorOpenWait_Process(void);

/* HOME_CENTERING */
void FSM_HomeCentering_Enter(void);
void FSM_HomeCentering_Exit(void);
void FSM_HomeCentering_Process(void);

/* HOME_ACK_WAIT */
void FSM_HomeAckWait_Enter(void);
void FSM_HomeAckWait_Exit(void);
void FSM_HomeAckWait_Process(void);

/* HOME_FAILED_WAIT */
void FSM_HomeFailedWait_Enter(void);
void FSM_HomeFailedWait_Exit(void);
void FSM_HomeFailedWait_Process(void);

/* DOOR_CLOSING */
void FSM_DoorClosing_Enter(void);
void FSM_DoorClosing_Exit(void);
void FSM_DoorClosing_Process(void);

/* FAULT */
void FSM_Fault_Enter(void);
void FSM_Fault_Exit(void);
void FSM_Fault_Process(void);

/* DEBUG */
void FSM_Debug_Enter(void);
void FSM_Debug_Exit(void);
void FSM_Debug_Process(void);

/* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /* FSM_STATES_H */
