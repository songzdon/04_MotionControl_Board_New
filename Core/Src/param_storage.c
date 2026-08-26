/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    param_storage.c
  * @brief   片内EEPROM参数读写存储模块实现
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no software comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "param_storage.h"
#include "spi_flash.h"
#include <string.h>
#include <stdio.h>

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private defines -----------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* SPI Flash 扇区大小（W25Q64 每扇区 4KB） */
#define FLASH_SECTOR_SIZE           4096U

/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* 系统参数实例 */
static SystemParameters_t system_params = {
    .default_motor_speeds = {3000, 3000, 3000},      // 默认3000 PPS（全系统统一）
    .default_motor_directions = {1, 1, 1},      // 默认正方向
    .fault_flags = 0,                            // 无故障
    .z_home_position = 0,                        // Z轴原点位置
    .motor_max_speeds = {50000, 50000, 50000},        // 最大50000 PPS（与MOTOR_MAX_PPS一致）
    .motor_accelerations = {1000, 1000, 1000}, // 加速度 1000 PPS/s²（范围100~5000）
    .system_config = 0,                          // 系统配置
    .reserved = {0}
};

/* 用户参数实例 */
static UserParameters_t user_params = {
    .user_axis_offset = {0, 0, 0},
    .user_scale_factors = {1000, 1000, 1000},   // 比例系数1000 (1.0)
    .user_limit_speeds = {3000, 3000, 3000},    // 限制速度（与默认速度一致）
    .user_reserved = {0}
};

/* 参数表 */
static Parameter_t parameter_table[] = {
    {PARAM_ID_DEFAULT_MOTOR1_SPEED, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_DEFAULT_START + 64, 0, "Motor1_Default_Speed", false},
    {PARAM_ID_DEFAULT_MOTOR2_SPEED, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_DEFAULT_START + 72, 0, "Motor2_Default_Speed", false},
    {PARAM_ID_DEFAULT_MOTOR3_SPEED, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_DEFAULT_START + 80, 0, "Motor3_Default_Speed", false},
    {PARAM_ID_DEFAULT_MOTOR1_DIR, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_DEFAULT_START + 88, 0, "Motor1_Default_Dir", false},
    {PARAM_ID_DEFAULT_MOTOR2_DIR, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_DEFAULT_START + 96, 0, "Motor2_Default_Dir", false},
    {PARAM_ID_DEFAULT_MOTOR3_DIR, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_DEFAULT_START + 104, 0, "Motor3_Default_Dir", false},
    {PARAM_ID_FAULT_FLAGS, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_DEFAULT_START + 112, 0, "Fault_Flags", false},
    {PARAM_ID_Z_HOME_POSITION, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_DEFAULT_START + 120, 0, "Z_Home_Position", false},
    {PARAM_ID_MOTOR1_MAX_SPEED, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_DEFAULT_START + 128, 0, "Motor1_Max_Speed", false},
    {PARAM_ID_MOTOR2_MAX_SPEED, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_DEFAULT_START + 136, 0, "Motor2_Max_Speed", false},
    {PARAM_ID_MOTOR3_MAX_SPEED, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_DEFAULT_START + 144, 0, "Motor3_Max_Speed", false},
    {PARAM_ID_MOTOR1_ACCEL, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_DEFAULT_START + 152, 0, "Motor1_Acceleration", false},
    {PARAM_ID_MOTOR2_ACCEL, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_DEFAULT_START + 160, 0, "Motor2_Acceleration", false},
    {PARAM_ID_MOTOR3_ACCEL, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_DEFAULT_START + 168, 0, "Motor3_Acceleration", false},
    {PARAM_ID_SYSTEM_CONFIG, PARAM_TYPE_UINT8, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint8_t), STORAGE_AREA_DEFAULT_START + 176, 0, "System_Config", false},
    {PARAM_ID_USER_AXIS_OFFSET_X, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_USER_START + 64, 0, "User_Axis_Offset_X", false},
    {PARAM_ID_USER_AXIS_OFFSET_Y, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_USER_START + 72, 0, "User_Axis_Offset_Y", false},
    {PARAM_ID_USER_AXIS_OFFSET_Z, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_USER_START + 80, 0, "User_Axis_Offset_Z", false},
    {PARAM_ID_USER_SCALE_FACTOR_X, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_USER_START + 88, 0, "User_Scale_X", false},
    {PARAM_ID_USER_SCALE_FACTOR_Y, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_USER_START + 96, 0, "User_Scale_Y", false},
    {PARAM_ID_USER_SCALE_FACTOR_Z, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint32_t), STORAGE_AREA_USER_START + 104, 0, "User_Scale_Z", false},
    /* UI可调运动参数 */
    {PARAM_ID_CENTER_DISTANCE, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint16_t), STORAGE_UI_CENTER_DISTANCE, 0, "Center_Distance", false},
    {PARAM_ID_DOOR_SPEED, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint16_t), STORAGE_UI_DOOR_SPEED, 0, "Door_Speed", false},
    {PARAM_ID_DOOR_CLOSE_SPEED, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint16_t), STORAGE_UI_DOOR_CLOSE_SPEED, 0, "Door_Close_Speed", false},
    {PARAM_ID_ACCELERATION, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint16_t), STORAGE_UI_ACCELERATION, 0, "Acceleration", false},
    {PARAM_ID_DOOR_OPEN_POS, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint16_t), STORAGE_UI_DOOR_OPEN_POS, 0, "Door_Open_Pos", false},
    {PARAM_ID_CENTER_PUSH_SPEED, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint16_t), STORAGE_UI_CENTER_PUSH_SPEED, 0, "Center_Push_Speed", false},
    {PARAM_ID_HOME_SEARCH_SPEED, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE, 
     sizeof(uint16_t), STORAGE_UI_HOME_SEARCH_SPEED, 0, "Home_Search_Speed", false},
    {PARAM_ID_CENTER_DIR, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE,
        sizeof(uint16_t), STORAGE_UI_CENTER_DIR, 0, "Center_Dir", false},
        {PARAM_ID_M1_HOME_SPEED, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M1_HOME_SPEED, 0, "M1_Home_Speed", false},
        {PARAM_ID_M1_HOME_ACCEL, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M1_HOME_ACCEL, 0, "M1_Home_Accel", false},
        {PARAM_ID_M1_END_SPEED, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M1_END_SPEED, 0, "M1_End_Speed", false},
        {PARAM_ID_M1_END_ACCEL, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M1_END_ACCEL, 0, "M1_End_Accel", false},
        {PARAM_ID_M1_ORIGIN_PULSE, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M1_ORIGIN_PULSE, 0, "M1_Origin_Pulse", false},
        {PARAM_ID_M1_END_PULSE, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M1_END_PULSE, 0, "M1_End_Pulse", false},
        {PARAM_ID_M1_CURRENT_PULSE, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M1_CURRENT_PULSE, 0, "M1_Current_Pulse", false},
        {PARAM_ID_M1_CALIB_FLAGS, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M1_CALIB_FLAGS, 0, "M1_Calib_Flags", false},
        /* M2 标定参数 */
        {PARAM_ID_M2_HOME_SPEED, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M2_HOME_SPEED, 0, "M2_Home_Speed", false},
        {PARAM_ID_M2_HOME_ACCEL, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M2_HOME_ACCEL, 0, "M2_Home_Accel", false},
        {PARAM_ID_M2_END_SPEED, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M2_END_SPEED, 0, "M2_End_Speed", false},
        {PARAM_ID_M2_END_ACCEL, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M2_END_ACCEL, 0, "M2_End_Accel", false},
        {PARAM_ID_M2_ORIGIN_PULSE, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M2_ORIGIN_PULSE, 0, "M2_Origin_Pulse", false},
        {PARAM_ID_M2_END_PULSE, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M2_END_PULSE, 0, "M2_End_Pulse", false},
        {PARAM_ID_M2_CURRENT_PULSE, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M2_CURRENT_PULSE, 0, "M2_Current_Pulse", false},
        {PARAM_ID_M2_CALIB_FLAGS, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M2_CALIB_FLAGS, 0, "M2_Calib_Flags", false},
        /* M3 标定参数 */
        {PARAM_ID_M3_HOME_SPEED, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M3_HOME_SPEED, 0, "M3_Home_Speed", false},
        {PARAM_ID_M3_HOME_ACCEL, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M3_HOME_ACCEL, 0, "M3_Home_Accel", false},
        {PARAM_ID_M3_END_SPEED, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M3_END_SPEED, 0, "M3_End_Speed", false},
        {PARAM_ID_M3_END_ACCEL, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M3_END_ACCEL, 0, "M3_End_Accel", false},
        {PARAM_ID_M3_ORIGIN_PULSE, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M3_ORIGIN_PULSE, 0, "M3_Origin_Pulse", false},
        {PARAM_ID_M3_END_PULSE, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M3_END_PULSE, 0, "M3_End_Pulse", false},
        {PARAM_ID_M3_CURRENT_PULSE, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M3_CURRENT_PULSE, 0, "M3_Current_Pulse", false},
        {PARAM_ID_M3_CALIB_FLAGS, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_M3_CALIB_FLAGS, 0, "M3_Calib_Flags", false},

        /* 归中自适应运行参数 */
        {PARAM_ID_CENTER_FREQ_HIGH, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE,
        sizeof(uint16_t), STORAGE_UI_CENTER_FREQ_HIGH, 0, "Center_Freq_High", false},
        {PARAM_ID_CENTER_FREQ_MID, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE,
        sizeof(uint16_t), STORAGE_UI_CENTER_FREQ_MID, 0, "Center_Freq_Mid", false},
        {PARAM_ID_CENTER_FREQ_LOW, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE,
        sizeof(uint16_t), STORAGE_UI_CENTER_FREQ_LOW, 0, "Center_Freq_Low", false},
        {PARAM_ID_CENTER_MAX_ACCEL, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE,
        sizeof(uint16_t), STORAGE_UI_CENTER_MAX_ACCEL, 0, "Center_Max_Accel", false},
        {PARAM_ID_CENTER_TIMEOUT, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE,
        sizeof(uint16_t), STORAGE_UI_CENTER_TIMEOUT, 0, "Center_Timeout", false},
        {PARAM_ID_CENTER_HIGH_TIMEOUT, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE,
        sizeof(uint16_t), STORAGE_UI_CENTER_HIGH_TIMEOUT, 0, "Center_High_Timeout", false},
        {PARAM_ID_CENTER_MID_TIMEOUT, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE,
        sizeof(uint16_t), STORAGE_UI_CENTER_MID_TIMEOUT, 0, "Center_Mid_Timeout", false},
        {PARAM_ID_CENTER_MAX_SAFE_PULSES, PARAM_TYPE_UINT32, PARAM_ACCESS_READ_WRITE,
        sizeof(uint32_t), STORAGE_UI_CENTER_MAX_SAFE_PULSES, 0, "Center_Max_Safe_Pulses", false},
        {PARAM_ID_DEMO_PHOTO_L, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE,
        sizeof(uint16_t), STORAGE_UI_DEMO_PHOTO_L, 0, "Demo_Photo_L", false},
        {PARAM_ID_DEMO_PHOTO_R, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE,
        sizeof(uint16_t), STORAGE_UI_DEMO_PHOTO_R, 0, "Demo_Photo_R", false},
        {PARAM_ID_DEMO_FSR_L, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE,
        sizeof(uint16_t), STORAGE_UI_DEMO_FSR_L, 0, "Demo_FSR_L", false},
        {PARAM_ID_DEMO_FSR_R, PARAM_TYPE_UINT16, PARAM_ACCESS_READ_WRITE,
        sizeof(uint16_t), STORAGE_UI_DEMO_FSR_R, 0, "Demo_FSR_R", false},
        {PARAM_ID_CENTER_HOME_VALID, PARAM_TYPE_UINT8, PARAM_ACCESS_READ_WRITE,
        sizeof(uint8_t), STORAGE_UI_CENTER_HOME_VALID, 0, "Center_Home_Valid", false}
};

static struct {
    bool initialized;
    bool eeprom_ready;
    uint16_t param_count;
    uint32_t total_used;
    uint32_t last_error;
} storage_state = {0};

/* 用户代码段 - 私有变量 */
static uint8_t work_buffer[PARAM_BLOCK_SIZE];
static uint32_t magic_word = PARAM_STORAGE_MAGIC;
static uint16_t param_table_size = sizeof(parameter_table) / sizeof(Parameter_t);

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* 内部函数声明 */
static Parameter_t* FindParameterById(uint16_t param_id);
static Parameter_t* FindParameterByAddress(uint32_t address);
static StorageResult_t WriteParameterBlock(uint32_t address, const void* data, uint16_t size);
static StorageResult_t ReadParameterBlock(uint32_t address, void* data, uint16_t size);
static StorageResult_t InitializeParameterTable(void);
static StorageResult_t VerifyParameterBlock(const void* data, uint16_t size);

/* EEPROM操作封装（SPI Flash，无需解锁） */
static StorageResult_t EEPROM_WriteData(uint32_t address, const void* data, uint16_t size);
static StorageResult_t EEPROM_EraseSector(uint32_t address);

/* 用户代码段 - 私有函数声明 */
static void LoadDefaultSystemParams(void);
static void LoadDefaultUserParams(void);
static StorageResult_t InternalSaveSystemParams(void);
static StorageResult_t InternalSaveUserParams(void);
static bool ParamStorage_IsSystemParameter(uint16_t param_id);

/* USER CODE END PFP */

/* Exported functions implementation ------------------------------------------*/
/**
 * @brief  验证参数块
 * @param  data: 数据指针
 * @param  size: 数据大小
 * @retval 验证结果
 */
static StorageResult_t VerifyParameterBlock(const void* data, uint16_t size)
{
    if(data == NULL || size == 0) return STORAGE_INVALID_PARAM;
    
    uint32_t stored_checksum;
    memcpy(&stored_checksum, (uint8_t*)data + size, sizeof(stored_checksum));
    
    uint32_t calculated_checksum = ParamStorage_CalculateChecksum(data, size);
    
    if(stored_checksum != calculated_checksum)
    {
        // FLASH 未写入（全0xFF）时不打印，首次启动正常
        if (stored_checksum != 0xFFFFFFFF)
        {
            printf("Checksum verification failed: stored=0x%08X, calculated=0x%08X\r\n", 
                   (unsigned int)stored_checksum, (unsigned int)calculated_checksum);
        }
        return STORAGE_VERIFY_FAILED;
    }
    
    return STORAGE_OK;
}

/**
 * @brief  初始化参数存储系统
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_Init(void)
{
    // 检查参数表大小
    if(param_table_size == 0)
    {
        return STORAGE_INVALID_PARAM;
    }
    
    // 初始化 SPI Flash（读取ID验证）
    sFLASH_Init();
    
    // 初始化存储系统状态
    storage_state.initialized = false;
    storage_state.eeprom_ready = false;
    storage_state.param_count = param_table_size;
    storage_state.total_used = 0;
    storage_state.last_error = 0;
    
    // 检查EEPROM状态
    if(!ParamStorage_CheckEEPROMStatus())
    {
        printf("EEPROM not ready\r\n");
        return STORAGE_ERROR;
    }
    
    storage_state.eeprom_ready = true;
    
    // 初始化参数表
    StorageResult_t result = InitializeParameterTable();
    if(result != STORAGE_OK)
    {
        printf("Parameter table initialization failed: %d\r\n", result);
        return result;
    }
    
    /* 首次使用或存在旧数据残留（如之前存过固件）：擦除全部参数区并写入初始化标记 */
    uint32_t magic = 0;
    sFLASH_ReadBuffer((uint8_t*)&magic, STORAGE_MAGIC_ADDR, sizeof(magic));
    if (magic != STORAGE_MAGIC_VALUE)
    {
        printf("SPI Flash first init: clearing old parameter data...\r\n");
        sFLASH_EraseSector(0x000000);  /* 默认参数区 */
        sFLASH_EraseSector(0x001000);  /* 用户参数区 */
        sFLASH_EraseSector(0x002000);  /* 临时参数区 */
        sFLASH_EraseSector(0x003000);  /* UI参数区 (扇区3) */
        sFLASH_EraseSector(0x004000);  /* UI参数区 (扇区4) */

        /* 写入初始化标记 */
        uint8_t magic_buf[4] = {
            (uint8_t)((STORAGE_MAGIC_VALUE >>  0) & 0xFF),
            (uint8_t)((STORAGE_MAGIC_VALUE >>  8) & 0xFF),
            (uint8_t)((STORAGE_MAGIC_VALUE >> 16) & 0xFF),
            (uint8_t)((STORAGE_MAGIC_VALUE >> 24) & 0xFF)
        };
        sFLASH_WriteBuffer(magic_buf, STORAGE_MAGIC_ADDR, sizeof(magic_buf));

        /* 主动写入系统/用户默认参数（不能依赖 LoadAll 的校验检测：
         * UINT32 参数全 0xFF 时校验和恰好等于 0xFFFFFFFF 会被误判为"有效"） */
        LoadDefaultSystemParams();
        LoadDefaultUserParams();
        ParamStorage_SaveAll();
        printf("Default parameters written\r\n");
    }
    
    // 加载所有参数
    result = ParamStorage_LoadAll();
    if(result == STORAGE_OK)
    {
        storage_state.initialized = true;
        printf("Parameter Storage System Initialized\r\n");
    }
    else
    {
        printf("Failed to load parameters: %d\r\n", result);
        return result;
    }
    
    return STORAGE_OK;
}

/**
 * @brief  加载所有参数
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_LoadAll(void)
{
    if(!storage_state.eeprom_ready) return STORAGE_ERROR;
    
    printf("Loading all parameters...\r\n");
    
    bool sys_failed = false;
    bool user_failed = false;
    
    // 读取系统参数
    StorageResult_t result = ParamStorage_GetSystemParams(&system_params);
    if(result != STORAGE_OK)
    {
        sys_failed = true;
        printf("System params load failed: %d\r\n", result);
        // 使用默认参数
        LoadDefaultSystemParams();
    }
    
    // 读取用户参数
    result = ParamStorage_GetUserParams(&user_params);
    if(result != STORAGE_OK)
    {
        user_failed = true;
        printf("User params load failed: %d\r\n", result);
        // 使用默认参数
        LoadDefaultUserParams();
    }
    
    /* 首次使用或存储区数据无效（如旧固件残留）：自动将默认值写入 SPI Flash，
     * 避免每次上电都校验失败 */
    if (sys_failed || user_failed)
    {
        printf("Parameters invalid, initializing SPI Flash with defaults...\r\n");
        ParamStorage_SaveAll();
    }
    
    printf("All parameters loaded\r\n");
    return STORAGE_OK;
}

/**
 * @brief  保存所有参数
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_SaveAll(void)
{
    if(!storage_state.eeprom_ready) return STORAGE_ERROR;
    
    printf("Saving all parameters...\r\n");
    
    // 保存系统参数
    StorageResult_t result = ParamStorage_SaveSystem();
    if(result != STORAGE_OK)
    {
        printf("System params save failed: %d\r\n", result);
        return result;
    }
    
    // 保存用户参数
    result = ParamStorage_SaveUser();
    if(result != STORAGE_OK)
    {
        printf("User params save failed: %d\r\n", result);
        return result;
    }
    
    printf("All parameters saved\r\n");
    return STORAGE_OK;
}

/**
 * @brief  重置参数到默认值
 * @note   覆盖系统/用户/UI可调/三轴标定全部参数区
 */
StorageResult_t ParamStorage_ResetToDefaults(void)
{
    if(!storage_state.eeprom_ready) return STORAGE_ERROR;
    
    printf("Resetting parameters to defaults...\r\n");
    
    // 加载默认参数
    LoadDefaultSystemParams();
    LoadDefaultUserParams();
    
    // 保存系统+用户参数
    StorageResult_t result = ParamStorage_SaveAll();
    if(result != STORAGE_OK)
    {
        printf("System/User params reset failed: %d\r\n", result);
        return result;
    }
    
    // UI可调运动参数默认值（与 drone_door_fsm.h 默认一致）
    uint16_t ui_defaults[][2] = {
        {PARAM_ID_CENTER_DISTANCE,   50},     /* 归中距离 mm */
        {PARAM_ID_DOOR_SPEED,        3000},   /* 开门速度 PPS */
        {PARAM_ID_DOOR_CLOSE_SPEED,  3000},   /* 关门速度 PPS */
        {PARAM_ID_ACCELERATION,      1000},   /* 加减速度 PPS/s */
        {PARAM_ID_DOOR_OPEN_POS,     10},     /* 开门位置 mm */
        {PARAM_ID_CENTER_PUSH_SPEED, 3000},   /* 归中推出速度 PPS */
        {PARAM_ID_HOME_SEARCH_SPEED, 3000},   /* 回零搜索速度 PPS */
        {PARAM_ID_CENTER_DIR,        0},      /* 归中方向 0=反向 */
        /* 归中自适应运行参数（技术方案典型值） */
        {PARAM_ID_CENTER_FREQ_HIGH,   2000},  /* 高速接近 PPS */
        {PARAM_ID_CENTER_FREQ_MID,    800},   /* 中速推动 PPS */
        {PARAM_ID_CENTER_FREQ_LOW,    100},   /* 极低速蠕行 PPS */
        {PARAM_ID_CENTER_MAX_ACCEL,   1000},  /* 加减速斜率 PPS/s */
        {PARAM_ID_CENTER_TIMEOUT,     5000},  /* LOW 阶段超时 ms */
        {PARAM_ID_CENTER_HIGH_TIMEOUT, 60000}, /* HIGH 阶段超时 ms */
        {PARAM_ID_CENTER_MID_TIMEOUT,  60000}, /* MID 阶段超时 ms */
        {PARAM_ID_DEMO_PHOTO_L,       30},    /* 演示左光电 mm */
        {PARAM_ID_DEMO_PHOTO_R,       34},    /* 演示右光电 mm */
        {PARAM_ID_DEMO_FSR_L,         35},    /* 演示左FSR mm */
        {PARAM_ID_DEMO_FSR_R,         36},    /* 演示右FSR mm */
    };
    for (uint8_t i = 0; i < sizeof(ui_defaults)/sizeof(ui_defaults[0]); i++)
    {
        uint16_t id = ui_defaults[i][0];
        Parameter_t* p = FindParameterById(id);
        if (p == NULL) continue;
        uint16_t val = ui_defaults[i][1];
        if (ParamStorage_Write(id, &val, p->data_size) != STORAGE_OK)
        {
            printf("UI param 0x%04X reset failed\r\n", id);
            result = STORAGE_WRITE_FAILED;
        }
    }

    /* 归中空载保护上限（uint32：1300mm 单边行程 × 400 脉冲/mm，待现场标定） */
    {
        Parameter_t* p_safe = FindParameterById(PARAM_ID_CENTER_MAX_SAFE_PULSES);
        if (p_safe != NULL) {
            uint32_t safe = 520000UL;
            if (ParamStorage_Write(PARAM_ID_CENTER_MAX_SAFE_PULSES, &safe, p_safe->data_size) != STORAGE_OK)
                result = STORAGE_WRITE_FAILED;
        }
    }
    /* 归中原点有效标志（uint8：重置后需重新回零） */
    {
        Parameter_t* p_home = FindParameterById(PARAM_ID_CENTER_HOME_VALID);
        if (p_home != NULL) {
            uint8_t hv = 0;
            if (ParamStorage_Write(PARAM_ID_CENTER_HOME_VALID, &hv, p_home->data_size) != STORAGE_OK)
                result = STORAGE_WRITE_FAILED;
        }
    }
    
    // 三轴标定参数默认值（速度/加速度按统一范围；坐标清零、标志无效）
    /* ID布局连续：M1=0x001E~0x0025, M2=0x0026~0x002D, M3=0x002E~0x0035
     * 字段顺序: home_speed, home_accel, end_speed, end_accel,
     *           origin_pulse, end_pulse, current_pulse, calib_flags */
    for (uint8_t hw = 0; hw < 3; hw++)
    {
        const uint32_t calib_vals[8] = {
            3000,   /* home_speed */
            1000,   /* home_accel */
            3000,   /* end_speed */
            1000,   /* end_accel */
            0,      /* origin_pulse */
            0,      /* end_pulse */
            0,      /* current_pulse */
            0       /* calib_flags: 0=未标定 */
        };
        for (uint8_t j = 0; j < 8; j++)
        {
            uint16_t id = (uint16_t)(PARAM_ID_M1_HOME_SPEED + hw * 8 + j);
            Parameter_t* p = FindParameterById(id);
            if (p == NULL) continue;
            uint32_t val = calib_vals[j];
            if (ParamStorage_Write(id, &val, p->data_size) != STORAGE_OK)
            {
                printf("Calib param 0x%04X reset failed\r\n", id);
                result = STORAGE_WRITE_FAILED;
            }
        }
    }
    
    if(result == STORAGE_OK)
    {
        printf("Parameters reset to defaults\r\n");
    }
    
    return result;
}

/**
 * @brief  读取参数
 * @param  param_id: 参数ID
 * @param  buffer: 数据缓冲区
 * @param  size: 数据大小
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_Read(uint16_t param_id, void* buffer, uint16_t size)
{
    if(buffer == NULL || size == 0) return STORAGE_INVALID_PARAM;
    
    Parameter_t* param = FindParameterById(param_id);
    if(param == NULL)
    {
        return STORAGE_INVALID_PARAM;
    }
    
    if(size != param->data_size)
    {
        return STORAGE_INVALID_PARAM;
    }
    
    // 检查访问权限
    if(param->access_mode == PARAM_ACCESS_READ_ONLY && 
       ParamStorage_IsSystemParameter(param_id))
    {
        // 系统只读参数不能修改
        return STORAGE_WRITE_FAILED;
    }
    
    // 从FLASH读取数据+校验和到工作缓冲区
    StorageResult_t result = ReadParameterBlock(param->address, work_buffer, size + sizeof(uint32_t));
    if(result == STORAGE_OK)
    {
        // 验证数据完整性
        if(VerifyParameterBlock(work_buffer, size) == STORAGE_OK)
        {
            // 验证通过，复制数据到用户缓冲区
            memcpy(buffer, work_buffer, size);
        }
        else
        {
            return STORAGE_VERIFY_FAILED;
        }
    }
    
    return result;
}

/**
 * @brief  写入参数
 * @param  param_id: 参数ID
 * @param  buffer: 数据缓冲区
 * @param  size: 数据大小
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_Write(uint16_t param_id, const void* buffer, uint16_t size)
{
    if(buffer == NULL || size == 0) return STORAGE_INVALID_PARAM;
    
    Parameter_t* param = FindParameterById(param_id);
    if(param == NULL)
    {
        return STORAGE_INVALID_PARAM;
    }
    
    if(size != param->data_size)
    {
        return STORAGE_INVALID_PARAM;
    }
    
    // 检查访问权限
    if(param->access_mode == PARAM_ACCESS_READ_ONLY)
    {
        return STORAGE_WRITE_FAILED;
    }
    
    // 标记参数为已修改
    param->modified = true;
    
    // 计算并更新校验和
    uint32_t checksum = ParamStorage_CalculateChecksum(buffer, size);
    
    // 创建临时数据块
    memcpy(work_buffer, buffer, size);
    memcpy(work_buffer + size, &checksum, sizeof(checksum));
    
    // 写入数据
    StorageResult_t result = WriteParameterBlock(param->address, work_buffer, size + sizeof(checksum));
    if(result == STORAGE_OK)
    {
        param->checksum = checksum;
        param->modified = false;
        
        // 特殊处理：如果写入的是系统参数，更新内存中的值
        if(ParamStorage_IsSystemParameter(param_id))
        {
            if(param_id >= PARAM_ID_DEFAULT_MOTOR1_SPEED && 
               param_id <= PARAM_ID_DEFAULT_MOTOR3_DIR)
            {
                // 电机参数，更新到系统参数结构体
                uint32_t* target = &((uint32_t*)&system_params)[param_id - PARAM_ID_DEFAULT_MOTOR1_SPEED];
                *target = *(uint32_t*)buffer;
            }
            else if(param_id == PARAM_ID_FAULT_FLAGS)
            {
                system_params.fault_flags = *(uint32_t*)buffer;
            }
            else if(param_id == PARAM_ID_Z_HOME_POSITION)
            {
                system_params.z_home_position = *(uint32_t*)buffer;
            }
        }
    }
    
    return result;
}

/**
 * @brief  获取默认参数值
 * @param  param_id: 参数ID
 * @param  buffer: 数据缓冲区
 * @param  size: 数据大小
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_GetDefaultValue(uint16_t param_id, void* buffer, uint16_t size)
{
    if(buffer == NULL || size == 0) return STORAGE_INVALID_PARAM;
    
    // 根据参数ID返回默认值
    switch(param_id)
    {
        case PARAM_ID_DEFAULT_MOTOR1_SPEED:
        case PARAM_ID_DEFAULT_MOTOR2_SPEED:
        case PARAM_ID_DEFAULT_MOTOR3_SPEED:
            if(size >= sizeof(uint32_t))
            {
                *(uint32_t*)buffer = 500; // 默认500 pulse/s
                return STORAGE_OK;
            }
            break;
            
        case PARAM_ID_DEFAULT_MOTOR1_DIR:
        case PARAM_ID_DEFAULT_MOTOR2_DIR:
        case PARAM_ID_DEFAULT_MOTOR3_DIR:
            if(size >= sizeof(uint32_t))
            {
                *(uint32_t*)buffer = 1; // 默认正方向
                return STORAGE_OK;
            }
            break;
            
        case PARAM_ID_FAULT_FLAGS:
            if(size >= sizeof(uint32_t))
            {
                *(uint32_t*)buffer = 0; // 无故障
                return STORAGE_OK;
            }
            break;
            
        case PARAM_ID_Z_HOME_POSITION:
            if(size >= sizeof(uint32_t))
            {
                *(uint32_t*)buffer = 0; // 默认原点位置
                return STORAGE_OK;
            }
            break;
            
        case PARAM_ID_MOTOR1_MAX_SPEED:
        case PARAM_ID_MOTOR2_MAX_SPEED:
        case PARAM_ID_MOTOR3_MAX_SPEED:
            if(size >= sizeof(uint32_t))
            {
                *(uint32_t*)buffer = 800; // 最大800 pulse/s
                return STORAGE_OK;
            }
            break;
            
        case PARAM_ID_MOTOR1_ACCEL:
        case PARAM_ID_MOTOR2_ACCEL:
        case PARAM_ID_MOTOR3_ACCEL:
            if(size >= sizeof(uint32_t))
            {
                *(uint32_t*)buffer = 20000; // 加速度20000 pulse/s²
                return STORAGE_OK;
            }
            break;
            
        default:
            return STORAGE_INVALID_PARAM;
    }
    
    return STORAGE_INVALID_PARAM;
}

/**
 * @brief  检查参数是否存在
 * @param  param_id: 参数ID
 * @retval true: 存在, false: 不存在
 */
bool ParamStorage_Exists(uint16_t param_id)
{
    return (FindParameterById(param_id) != NULL);
}

/**
 * @brief  删除参数
 * @param  param_id: 参数ID
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_Delete(uint16_t param_id)
{
    Parameter_t* param = FindParameterById(param_id);
    if(param == NULL)
    {
        return STORAGE_INVALID_PARAM;
    }
    
    // 擦除参数存储区域
    return EEPROM_EraseSector(param->address);
}

/**
 * @brief  获取参数信息
 * @param  param_id: 参数ID
 * @param  param: 参数结构体指针
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_GetInfo(uint16_t param_id, Parameter_t* param)
{
    if(param == NULL) return STORAGE_INVALID_PARAM;
    
    Parameter_t* source = FindParameterById(param_id);
    if(source == NULL)
    {
        return STORAGE_INVALID_PARAM;
    }
    
    memcpy(param, source, sizeof(Parameter_t));
    return STORAGE_OK;
}

/**
 * @brief  设置参数访问权限
 * @param  param_id: 参数ID
 * @param  access_mode: 访问权限
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_SetAccess(uint16_t param_id, ParamAccess_t access_mode)
{
    Parameter_t* param = FindParameterById(param_id);
    if(param == NULL)
    {
        return STORAGE_INVALID_PARAM;
    }
    
    // 系统核心参数不能修改权限
    if(ParamStorage_IsSystemParameter(param_id) && access_mode == PARAM_ACCESS_READ_ONLY)
    {
        return STORAGE_WRITE_FAILED;
    }
    
    param->access_mode = access_mode;
    return STORAGE_OK;
}

/**
 * @brief  获取系统参数
 * @param  params: 系统参数结构体指针
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_GetSystemParams(SystemParameters_t* params)
{
    if(params == NULL) return STORAGE_INVALID_PARAM;
    
    // 读取各个系统参数
    for(uint16_t i = PARAM_ID_DEFAULT_MOTOR1_SPEED; i <= PARAM_ID_SYSTEM_CONFIG; i++)
    {
        Parameter_t* param = FindParameterById(i);
        if(param)
        {
            StorageResult_t result = ReadParameterBlock(param->address, (uint8_t*)params + ((i - PARAM_ID_DEFAULT_MOTOR1_SPEED) * sizeof(uint32_t)), param->data_size);
            if(result != STORAGE_OK)
            {
                return result;
            }
        }
    }
    
    return STORAGE_OK;
}

/**
 * @brief  设置系统参数
 * @param  params: 系统参数结构体指针
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_SetSystemParams(const SystemParameters_t* params)
{
    if(params == NULL) return STORAGE_INVALID_PARAM;
    
    // 设置各个系统参数
    for(uint16_t i = PARAM_ID_DEFAULT_MOTOR1_SPEED; i <= PARAM_ID_SYSTEM_CONFIG; i++)
    {
        Parameter_t* param = FindParameterById(i);
        if(param)
        {
            StorageResult_t result = ParamStorage_Write(i, (uint8_t*)params + ((i - PARAM_ID_DEFAULT_MOTOR1_SPEED) * sizeof(uint32_t)), param->data_size);
            if(result != STORAGE_OK)
            {
                return result;
            }
        }
    }
    
    return STORAGE_OK;
}

/**
 * @brief  获取用户参数
 * @param  params: 用户参数结构体指针
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_GetUserParams(UserParameters_t* params)
{
    if(params == NULL) return STORAGE_INVALID_PARAM;
    
    // 读取各个用户参数
    for(uint16_t i = PARAM_ID_USER_AXIS_OFFSET_X; i <= PARAM_ID_USER_SCALE_FACTOR_Z; i++)
    {
        Parameter_t* param = FindParameterById(i);
        if(param)
        {
            StorageResult_t result = ReadParameterBlock(param->address, (uint8_t*)params + ((i - PARAM_ID_USER_AXIS_OFFSET_X) * sizeof(uint32_t)), param->data_size);
            if(result != STORAGE_OK)
            {
                return result;
            }
        }
    }
    
    return STORAGE_OK;
}

/**
 * @brief  设置用户参数
 * @param  params: 用户参数结构体指针
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_SetUserParams(const UserParameters_t* params)
{
    if(params == NULL) return STORAGE_INVALID_PARAM;
    
    // 设置各个用户参数
    for(uint16_t i = PARAM_ID_USER_AXIS_OFFSET_X; i <= PARAM_ID_USER_SCALE_FACTOR_Z; i++)
    {
        Parameter_t* param = FindParameterById(i);
        if(param)
        {
            StorageResult_t result = ParamStorage_Write(i, (uint8_t*)params + ((i - PARAM_ID_USER_AXIS_OFFSET_X) * sizeof(uint32_t)), param->data_size);
            if(result != STORAGE_OK)
            {
                return result;
            }
        }
    }
    
    return STORAGE_OK;
}

/**
 * @brief  备份参数到指定区域
 * @param  source_area: 源区域
 * @param  dest_area: 目标区域
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_Backup(ParamArea_t source_area, ParamArea_t dest_area)
{
    uint32_t source_addr = (source_area == PARAM_AREA_DEFAULT) ? STORAGE_AREA_DEFAULT_START :
                          (source_area == PARAM_AREA_USER) ? STORAGE_AREA_USER_START : STORAGE_AREA_TEMP_START;
    uint32_t dest_addr = (dest_area == PARAM_AREA_DEFAULT) ? STORAGE_AREA_DEFAULT_START :
                       (dest_area == PARAM_AREA_USER) ? STORAGE_AREA_USER_START : STORAGE_AREA_TEMP_START;
    
    printf("Backup from area %d to %d\r\n", source_area, dest_area);
    
    // 创建备份头
    memcpy(work_buffer, &magic_word, sizeof(magic_word));
    work_buffer[4] = PARAM_VERSION_MAJOR;
    work_buffer[5] = PARAM_VERSION_MINOR;
    work_buffer[6] = source_area;
    work_buffer[7] = dest_area;
    
    // 写入备份头
    StorageResult_t result = WriteParameterBlock(dest_addr, work_buffer, 8);
    if(result != STORAGE_OK) return result;
    
    // 复制数据
    uint32_t data_size = PARAM_BLOCK_SIZE - 8;
    for(uint32_t offset = 8; offset < PARAM_BLOCK_SIZE; offset += data_size)
    {
        uint16_t chunk_size = (offset + data_size > PARAM_BLOCK_SIZE) ? (PARAM_BLOCK_SIZE - offset) : data_size;
        
        result = ReadParameterBlock(source_addr + offset, work_buffer, chunk_size);
        if(result != STORAGE_OK) break;
        
        result = WriteParameterBlock(dest_addr + offset, work_buffer, chunk_size);
        if(result != STORAGE_OK) break;
    }
    
    return result;
}

/**
 * @brief  从指定区域恢复参数
 * @param  source_area: 源区域
 * @param  dest_area: 目标区域
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_Restore(ParamArea_t source_area, ParamArea_t dest_area)
{
    uint32_t source_addr = (source_area == PARAM_AREA_DEFAULT) ? STORAGE_AREA_DEFAULT_START :
                          (source_area == PARAM_AREA_USER) ? STORAGE_AREA_USER_START : STORAGE_AREA_TEMP_START;
    uint32_t dest_addr = (dest_area == PARAM_AREA_DEFAULT) ? STORAGE_AREA_DEFAULT_START :
                       (dest_area == PARAM_AREA_USER) ? STORAGE_AREA_USER_START : STORAGE_AREA_TEMP_START;
    
    printf("Restore from area %d to %d\r\n", source_area, dest_area);
    
    // 验证备份头
    uint32_t magic;
    StorageResult_t result = ReadParameterBlock(source_addr, &magic, sizeof(magic));
    if(result != STORAGE_OK) return result;
    
    if(magic != PARAM_STORAGE_MAGIC)
    {
        return STORAGE_VERIFY_FAILED;
    }
    
    // 复制数据
    uint32_t data_size = PARAM_BLOCK_SIZE;
    for(uint32_t offset = 0; offset < PARAM_BLOCK_SIZE; offset += data_size)
    {
        uint16_t chunk_size = (offset + data_size > PARAM_BLOCK_SIZE) ? (PARAM_BLOCK_SIZE - offset) : data_size;
        
        result = ReadParameterBlock(source_addr + offset, work_buffer, chunk_size);
        if(result != STORAGE_OK) break;
        
        result = WriteParameterBlock(dest_addr + offset, work_buffer, chunk_size);
        if(result != STORAGE_OK) break;
    }
    
    return result;
}

/**
 * @brief  擦除指定存储区域
 * @param  area: 存储区域
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_EraseArea(ParamArea_t area)
{
    uint32_t start_addr = (area == PARAM_AREA_DEFAULT) ? STORAGE_AREA_DEFAULT_START :
                         (area == PARAM_AREA_USER) ? STORAGE_AREA_USER_START : STORAGE_AREA_TEMP_START;
    
    printf("Erasing area %d (addr 0x%08lX)\r\n", area, start_addr);
    
    return EEPROM_EraseSector(start_addr);
}

/**
 * @brief  验证参数完整性
 * @param  area: 存储区域
 * @retval 验证结果 (true: 有效, false: 无效)
 */
bool ParamStorage_VerifyIntegrity(ParamArea_t area)
{
    uint32_t start_addr = (area == PARAM_AREA_DEFAULT) ? STORAGE_AREA_DEFAULT_START :
                         (area == PARAM_AREA_USER) ? STORAGE_AREA_USER_START : STORAGE_AREA_TEMP_START;
    
    // 验证魔术字
    uint32_t magic;
    StorageResult_t result = ReadParameterBlock(start_addr, &magic, sizeof(magic));
    if(result != STORAGE_OK) return false;
    
    if(magic != PARAM_STORAGE_MAGIC)
    {
        printf("Magic word verification failed: 0x%08X\r\n", (unsigned int)magic);
        return false;
    }
    
    // 验证参数表
    Parameter_t* param = FindParameterByAddress(start_addr + 64);
    if(param == NULL)
    {
        printf("Parameter table verification failed\r\n");
        return false;
    }
    
    // 验证所有参数的完整性
    for(uint16_t i = 0; i < param_table_size; i++)
    {
        result = ReadParameterBlock(parameter_table[i].address, work_buffer, parameter_table[i].data_size + sizeof(uint32_t));
        if(result != STORAGE_OK) return false;
        
        if(VerifyParameterBlock(work_buffer, parameter_table[i].data_size) != STORAGE_OK)
        {
            printf("Parameter %d verification failed\r\n", parameter_table[i].param_id);
            return false;
        }
    }
    
    printf("Parameter integrity verified for area %d\r\n", area);
    return true;
}

/**
 * @brief  获取存储统计信息
 * @param  used_size: 已使用大小
 * @param  total_size: 总大小
 * @param  param_count: 参数数量
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_GetStats(uint32_t* used_size, uint32_t* total_size, uint16_t* param_count)
{
    if(used_size) *used_size = 0;
    if(total_size) *total_size = PARAM_BLOCK_SIZE;
    if(param_count) *param_count = param_table_size;
    
    // 计算已使用大小
    if(used_size)
    {
        *used_size = 0;
        for(uint16_t i = 0; i < param_table_size; i++)
        {
            *used_size += parameter_table[i].data_size + sizeof(uint32_t); // 数据 + 校验和
        }
    }
    
    return STORAGE_OK;
}

/**
 * @brief  打印参数信息
 * @param  param_id: 参数ID, 0表示打印所有参数
 * @retval None
 */
void ParamStorage_PrintInfo(uint16_t param_id)
{
    printf("\n=== Parameter Storage Info ===\r\n");
    
    if(param_id == 0)
    {
        // 打印所有参数信息
        for(uint16_t i = 0; i < param_table_size; i++)
        {
            Parameter_t* param = &parameter_table[i];
            printf("Parameter ID: 0x%04X\r\n", param->param_id);
            printf("  Name: %s\r\n", param->param_name);
            printf("  Type: %d\r\n", param->param_type);
            printf("  Access: %d\r\n", param->access_mode);
            printf("  Size: %d bytes\r\n", param->data_size);
            printf("  Address: 0x%08lX\r\n", param->address);
            printf("  Checksum: 0x%08lX\r\n", param->checksum);
            printf("  Modified: %s\r\n", param->modified ? "YES" : "NO");
            printf("\r\n");
        }
    }
    else
    {
        // 打印指定参数信息
        Parameter_t* param = FindParameterById(param_id);
        if(param)
        {
            printf("Parameter ID: 0x%04X\r\n", param->param_id);
            printf("  Name: %s\r\n", param->param_name);
            printf("  Type: %d\r\n", param->param_type);
            printf("  Access: %d\r\n", param->access_mode);
            printf("  Size: %d bytes\r\n", param->data_size);
            printf("  Address: 0x%08lX\r\n", param->address);
            printf("  Checksum: 0x%08lX\r\n", param->checksum);
            printf("  Modified: %s\r\n", param->modified ? "YES" : "NO");
        }
        else
        {
            printf("Parameter 0x%04X not found\r\n", param_id);
        }
    }
    
    printf("=============================\r\n");
}

/**
 * @brief  打印系统参数
 * @retval None
 */
void ParamStorage_PrintSystemParams(void)
{
    printf("\n=== System Parameters ===\r\n");
    printf("Motor 1 Default Speed: %lu pulse/s\r\n", system_params.default_motor_speeds[0]);
    printf("Motor 2 Default Speed: %lu pulse/s\r\n", system_params.default_motor_speeds[1]);
    printf("Motor 3 Default Speed: %lu pulse/s\r\n", system_params.default_motor_speeds[2]);
    printf("Motor 1 Default Direction: %lu\r\n", system_params.default_motor_directions[0]);
    printf("Motor 2 Default Direction: %lu\r\n", system_params.default_motor_directions[1]);
    printf("Motor 3 Default Direction: %lu\r\n", system_params.default_motor_directions[2]);
    printf("Fault Flags: 0x%08lX\r\n", system_params.fault_flags);
    printf("Z Home Position: %lu\r\n", system_params.z_home_position);
    printf("Motor 1 Max Speed: %lu pulse/s\r\n", system_params.motor_max_speeds[0]);
    printf("Motor 2 Max Speed: %lu pulse/s\r\n", system_params.motor_max_speeds[1]);
    printf("Motor 3 Max Speed: %lu pulse/s\r\n", system_params.motor_max_speeds[2]);
    printf("Motor 1 Acceleration: %lu pulse/s²\r\n", system_params.motor_accelerations[0]);
    printf("Motor 2 Acceleration: %lu pulse/s²\r\n", system_params.motor_accelerations[1]);
    printf("Motor 3 Acceleration: %lu pulse/s²\r\n", system_params.motor_accelerations[2]);
    printf("System Config: 0x%02X\r\n", system_params.system_config);
    printf("========================\r\n");
}

/**
 * @brief  打印用户参数
 * @retval None
 */
void ParamStorage_PrintUserParams(void)
{
    printf("\n=== User Parameters ===\r\n");
    printf("User Axis Offset X: %lu\r\n", user_params.user_axis_offset[0]);
    printf("User Axis Offset Y: %lu\r\n", user_params.user_axis_offset[1]);
    printf("User Axis Offset Z: %lu\r\n", user_params.user_axis_offset[2]);
    printf("User Scale Factor X: %lu\r\n", user_params.user_scale_factors[0]);
    printf("User Scale Factor Y: %lu\r\n", user_params.user_scale_factors[1]);
    printf("User Scale Factor Z: %lu\r\n", user_params.user_scale_factors[2]);
    printf("User Limit Speed X: %d\r\n", user_params.user_limit_speeds[0]);
    printf("User Limit Speed Y: %d\r\n", user_params.user_limit_speeds[1]);
    printf("User Limit Speed Z: %d\r\n", user_params.user_limit_speeds[2]);
    printf("=====================\r\n");
}

/**
 * @brief  打印存储统计信息
 * @retval None
 */
void ParamStorage_PrintStats(void)
{
    uint32_t used_size, total_size;
    uint16_t param_count;
    
    ParamStorage_GetStats(&used_size, &total_size, &param_count);
    
    printf("\n=== Storage Statistics ===\r\n");
    printf("Total Parameters: %d\r\n", param_count);
    printf("Total Size: %lu bytes\r\n", total_size);
    printf("Used Size: %lu bytes\r\n", used_size);
    printf("Free Size: %lu bytes\r\n", total_size - used_size);
    printf("Storage Efficiency: %.1f%%\r\n", (float)used_size * 100.0f / total_size);
    printf("=========================\r\n");
}

/* 用户代码段 - 公共函数实现 */
StorageResult_t ParamStorage_SaveSystem(void)
{
    // 调用内部保存函数
    return InternalSaveSystemParams();
}

StorageResult_t ParamStorage_SaveUser(void)
{
    // 调用内部保存函数
    return InternalSaveUserParams();
}

/* Private functions implementation -----------------------------------------*/
/**
 * @brief  查找参数
 * @param  param_id: 参数ID
 * @retval 参数指针，未找到返回NULL
 */
static Parameter_t* FindParameterById(uint16_t param_id)
{
    for(uint16_t i = 0; i < param_table_size; i++)
    {
        if(parameter_table[i].param_id == param_id)
        {
            return &parameter_table[i];
        }
    }
    return NULL;
}

/**
 * @brief  根据地址查找参数
 * @param  address: 存储地址
 * @retval 参数指针，未找到返回NULL
 */
static Parameter_t* FindParameterByAddress(uint32_t address)
{
    for(uint16_t i = 0; i < param_table_size; i++)
    {
        if(parameter_table[i].address == address)
        {
            return &parameter_table[i];
        }
    }
    return NULL;
}

/**
 * @brief  写入参数块
 * @param  address: 存储地址
 * @param  data: 数据指针
 * @param  size: 数据大小
 * @retval 存储操作结果
 */
static StorageResult_t WriteParameterBlock(uint32_t address, const void* data, uint16_t size)
{
    if(data == NULL || size == 0) return STORAGE_INVALID_PARAM;

    // 使用 HAL 库逐字写入，支持任意对齐地址
    return EEPROM_WriteData(address, data, size);
}

/**
 * @brief  读取参数块
 * @param  address: 存储地址
 * @param  data: 数据指针
 * @param  size: 数据大小
 * @retval 存储操作结果
 */
static StorageResult_t ReadParameterBlock(uint32_t address, void* data, uint16_t size)
{
    if(data == NULL || size == 0) return STORAGE_INVALID_PARAM;
    
    // 从 SPI Flash 读取
    sFLASH_ReadBuffer((uint8_t*)data, address, size);
    
    return STORAGE_OK;
}

/**
 * @brief  初始化参数表
 * @retval 存储操作结果
 */
static StorageResult_t InitializeParameterTable(void)
{
    for(uint16_t i = 0; i < param_table_size; i++)
    {
        parameter_table[i].modified = false;
        parameter_table[i].checksum = 0;
    }
    
    return STORAGE_OK;
}

/**
 * @brief  加载默认系统参数
 * @retval None
 */
static void LoadDefaultSystemParams(void)
{
    system_params.default_motor_speeds[0] = 3000;     // Motor1默认转速（全系统统一）
    system_params.default_motor_speeds[1] = 3000;     // Motor2默认转速
    system_params.default_motor_speeds[2] = 3000;     // Motor3默认转速
    system_params.default_motor_directions[0] = 1;    // Motor1默认方向
    system_params.default_motor_directions[1] = 1;    // Motor2默认方向
    system_params.default_motor_directions[2] = 1;    // Motor3默认方向
    system_params.fault_flags = 0;                   // 无故障
    system_params.z_home_position = 0;                // Z轴原点位置
    system_params.motor_max_speeds[0] = 50000;         // Motor1最大速度（与MOTOR_MAX_PPS一致）
    system_params.motor_max_speeds[1] = 50000;         // Motor2最大速度
    system_params.motor_max_speeds[2] = 50000;         // Motor3最大速度
    system_params.motor_accelerations[0] = 1000;     // Motor1加速度（范围100~5000）
    system_params.motor_accelerations[1] = 1000;    // Motor2加速度
    system_params.motor_accelerations[2] = 1000;    // Motor3加速度
    system_params.system_config = 0;                  // 系统配置
    
    printf("Default system parameters loaded\r\n");
}

/**
 * @brief  加载默认用户参数
 * @retval None
 */
static void LoadDefaultUserParams(void)
{
    user_params.user_axis_offset[0] = 0;              // X轴偏移
    user_params.user_axis_offset[1] = 0;              // Y轴偏移
    user_params.user_axis_offset[2] = 0;              // Z轴偏移
    user_params.user_scale_factors[0] = 1000;        // X轴比例系数
    user_params.user_scale_factors[1] = 1000;        // Y轴比例系数
    user_params.user_scale_factors[2] = 1000;        // Z轴比例系数
    user_params.user_limit_speeds[0] = 3000;          // X轴限制速度（与默认速度一致）
    user_params.user_limit_speeds[1] = 3000;          // Y轴限制速度
    user_params.user_limit_speeds[2] = 3000;          // Z轴限制速度
    
    printf("Default user parameters loaded\r\n");
}

/**
 * @brief  保存系统参数
 * @retval 存储操作结果
 */
static StorageResult_t InternalSaveSystemParams(void)
{
    // 直接更新参数表中的值
    for(uint16_t i = PARAM_ID_DEFAULT_MOTOR1_SPEED; i <= PARAM_ID_SYSTEM_CONFIG; i++)
    {
        Parameter_t* param = FindParameterById(i);
        if(param)
        {
            // 获取对应的值
            uint32_t* value = NULL;
            switch(i)
            {
                case PARAM_ID_DEFAULT_MOTOR1_SPEED:
                    value = &system_params.default_motor_speeds[0];
                    break;
                case PARAM_ID_DEFAULT_MOTOR2_SPEED:
                    value = &system_params.default_motor_speeds[1];
                    break;
                case PARAM_ID_DEFAULT_MOTOR3_SPEED:
                    value = &system_params.default_motor_speeds[2];
                    break;
                case PARAM_ID_DEFAULT_MOTOR1_DIR:
                    value = &system_params.default_motor_directions[0];
                    break;
                case PARAM_ID_DEFAULT_MOTOR2_DIR:
                    value = &system_params.default_motor_directions[1];
                    break;
                case PARAM_ID_DEFAULT_MOTOR3_DIR:
                    value = &system_params.default_motor_directions[2];
                    break;
                case PARAM_ID_FAULT_FLAGS:
                    value = &system_params.fault_flags;
                    break;
                case PARAM_ID_Z_HOME_POSITION:
                    value = &system_params.z_home_position;
                    break;
                case PARAM_ID_MOTOR1_MAX_SPEED:
                    value = &system_params.motor_max_speeds[0];
                    break;
                case PARAM_ID_MOTOR2_MAX_SPEED:
                    value = &system_params.motor_max_speeds[1];
                    break;
                case PARAM_ID_MOTOR3_MAX_SPEED:
                    value = &system_params.motor_max_speeds[2];
                    break;
                case PARAM_ID_MOTOR1_ACCEL:
                    value = &system_params.motor_accelerations[0];
                    break;
                case PARAM_ID_MOTOR2_ACCEL:
                    value = &system_params.motor_accelerations[1];
                    break;
                case PARAM_ID_MOTOR3_ACCEL:
                    value = &system_params.motor_accelerations[2];
                    break;
                case PARAM_ID_SYSTEM_CONFIG:
                    value = (uint32_t*)&system_params.system_config;
                    break;
            }
            
            if(value)
            {
                StorageResult_t result = ParamStorage_Write(i, value, param->data_size);
                if(result != STORAGE_OK) return result;
            }
        }
    }
    
    return STORAGE_OK;
}

/**
 * @brief  保存用户参数
 * @retval 存储操作结果
 */
static StorageResult_t InternalSaveUserParams(void)
{
    // 直接更新参数表中的值
    for(uint16_t i = PARAM_ID_USER_AXIS_OFFSET_X; i <= PARAM_ID_USER_SCALE_FACTOR_Z; i++)
    {
        Parameter_t* param = FindParameterById(i);
        if(param)
        {
            // 获取对应的值
            uint32_t* value = NULL;
            switch(i)
            {
                case PARAM_ID_USER_AXIS_OFFSET_X:
                    value = &user_params.user_axis_offset[0];
                    break;
                case PARAM_ID_USER_AXIS_OFFSET_Y:
                    value = &user_params.user_axis_offset[1];
                    break;
                case PARAM_ID_USER_AXIS_OFFSET_Z:
                    value = &user_params.user_axis_offset[2];
                    break;
                case PARAM_ID_USER_SCALE_FACTOR_X:
                    value = &user_params.user_scale_factors[0];
                    break;
                case PARAM_ID_USER_SCALE_FACTOR_Y:
                    value = &user_params.user_scale_factors[1];
                    break;
                case PARAM_ID_USER_SCALE_FACTOR_Z:
                    value = &user_params.user_scale_factors[2];
                    break;
            }
            
            if(value)
            {
                StorageResult_t result = ParamStorage_Write(i, value, param->data_size);
                if(result != STORAGE_OK) return result;
            }
        }
    }
    
    return STORAGE_OK;
}

/* 校验和计算函数 */
uint32_t ParamStorage_CalculateChecksum(const void* data, uint16_t size)
{
    if(data == NULL || size == 0) return 0;
    
    uint32_t checksum = 0;
    const uint8_t* ptr = (const uint8_t*)data;
    
    for(uint16_t i = 0; i < size; i++)
    {
        checksum += ptr[i] << ((i & 3) * 8);
    }
    
    return checksum;
}

/* 检查EEPROM状态（SPI Flash） */
bool ParamStorage_CheckEEPROMStatus(void)
{
    uint32_t id = sFLASH_ReadID();
    if (id != sFLASH_ID_W25Q64 && id != sFLASH_ID_W25Q128)
    {
        printf("SPI Flash not ready, ID=0x%06lX\r\n", (unsigned long)id);
        return false;
    }
    printf("EEPROM status OK\r\n");
    return true;
}

/* 模拟EEPROM操作函数（SPI Flash，无需解锁） */

/* ==================== EEPROM 写前擦除管理 ==================== */
/* 扇区重写备份条目（同扇区所有参数的当前值，用于擦除后恢复） */
typedef struct {
    uint32_t address;        // 参数 Flash 地址
    uint16_t size;           // 4字节对齐后的写入块大小（数据+校验和）
    uint8_t  data[8];        // 最大块：uint32_t 数据 + uint32_t 校验和
} EEPROM_BackupEntry_t;

/* 备份容量：必须 >= 参数表条目数（当前 66，新增参数需同步评估；曾因 64 上限
 * 导致第 65/66 个参数在扇区重写时被遗漏而丢失/校验失败） */
#define EEPROM_MAX_BACKUP   128U
static EEPROM_BackupEntry_t eeprom_backup[EEPROM_MAX_BACKUP];
static uint16_t eeprom_backup_count = 0;

/* 备份参数扇区内所有参数当前值（从 SPI Flash 读取） */
static void EEPROM_BackupAllParams(void)
{
    eeprom_backup_count = 0;
    for (uint16_t i = 0; i < param_table_size && eeprom_backup_count < EEPROM_MAX_BACKUP; i++)
    {
        Parameter_t* p = &parameter_table[i];
        EEPROM_BackupEntry_t* e = &eeprom_backup[eeprom_backup_count++];
        e->address = p->address;
        e->size = (uint16_t)((p->data_size + sizeof(uint32_t) + 3U) & ~3U);
        if (e->size > sizeof(e->data)) e->size = sizeof(e->data);
        sFLASH_ReadBuffer(e->data, e->address, e->size);
    }
}

/* 原始块写入+验证（假定目标扇区已擦除，size 需 4 对齐） */
static StorageResult_t EEPROM_ProgramWords(uint32_t address, const uint8_t* data, uint16_t size)
{
    uint8_t verify[PARAM_BLOCK_SIZE];
    sFLASH_WriteBuffer((uint8_t*)data, address, size);
    sFLASH_ReadBuffer(verify, address, size);
    if (memcmp(verify, data, size) != 0)
    {
        return STORAGE_VERIFY_FAILED;
    }
    return STORAGE_OK;
}

/* 整扇区重写：备份全部参数 → 擦除目标扇区 → 重写该扇区内参数 */
static StorageResult_t EEPROM_RewriteSector(uint32_t target_address, const uint8_t* new_data, uint16_t new_size)
{
    uint32_t sector_base = target_address & ~(uint32_t)(FLASH_SECTOR_SIZE - 1);
    EEPROM_BackupAllParams();

    // 用本次新数据覆盖目标参数备份
    for (uint16_t i = 0; i < eeprom_backup_count; i++)
    {
        if (eeprom_backup[i].address == target_address)
        {
            memcpy(eeprom_backup[i].data, new_data, new_size);
            eeprom_backup[i].size = new_size;
            break;
        }
    }

    // 擦除目标参数所在扇区（4KB）
    sFLASH_EraseSector(sector_base);

    // 重写属于该扇区的所有参数
    for (uint16_t i = 0; i < eeprom_backup_count; i++)
    {
        if ((eeprom_backup[i].address & ~(uint32_t)(FLASH_SECTOR_SIZE - 1)) != sector_base)
            continue;
        StorageResult_t result = EEPROM_ProgramWords(eeprom_backup[i].address,
                                                     eeprom_backup[i].data,
                                                     eeprom_backup[i].size);
        if (result != STORAGE_OK)
        {
            return result;
        }
    }
    return STORAGE_OK;
}

/**
 * @brief  使用HAL库逐字写入Flash，支持任意4字节对齐地址
 * @note   写入长度向上取整到4字节倍数（Flash字编程要求），尾部补0xFF（擦除态）；
 *         兼容 uint16_t 等非4字节倍数参数（如2字节数据+4字节校验和=6字节）。
 *         若目标地址存在 0->1 位冲突（Flash 不能覆盖写），自动执行
 *         备份→擦除→重写整个参数扇区，保证重复保存同一参数可用。
 */
static StorageResult_t EEPROM_WriteData(uint32_t address, const void* data, uint16_t size)
{
    if (data == NULL || size == 0) return STORAGE_INVALID_PARAM;
    if ((address & 0x3) != 0) return STORAGE_INVALID_PARAM;

    // 写入长度向上取整到4字节倍数（尾部填充0xFF）
    uint16_t aligned_size = (uint16_t)((size + 3U) & ~3U);
    if (aligned_size > PARAM_BLOCK_SIZE) return STORAGE_INVALID_PARAM;

    // 本地对齐缓冲：复制数据并填充尾部，避免依赖调用方缓冲的对齐
    static uint8_t align_buf[PARAM_BLOCK_SIZE];
    memcpy(align_buf, data, size);
    while (size < aligned_size) align_buf[size++] = 0xFF;

    // 检测是否存在 0->1 位冲突（SPI Flash 写只能 1->0，冲突需先擦除扇区）
    bool need_erase = false;
    uint8_t cur_buf[PARAM_BLOCK_SIZE];
    sFLASH_ReadBuffer(cur_buf, address, aligned_size);
    for (uint16_t i = 0; i < aligned_size / 4; i++)
    {
        uint32_t cur = ((uint32_t*)cur_buf)[i];
        uint32_t newv = ((uint32_t*)align_buf)[i];
        if ((~cur & newv) != 0) { need_erase = true; break; }
    }

    if (need_erase)
    {
        // 备份+擦除+重写整个参数扇区
        return EEPROM_RewriteSector(address, align_buf, aligned_size);
    }

    // 无需擦除：直接块写入（sFLASH_WriteBuffer 内部处理跨页）
    return EEPROM_ProgramWords(address, align_buf, aligned_size);
}

/**
 * @brief  擦除指定地址所在 SPI Flash 扇区（4KB）
 */
static StorageResult_t EEPROM_EraseSector(uint32_t address)
{
    uint32_t sector_base = address & ~(uint32_t)(FLASH_SECTOR_SIZE - 1);
    sFLASH_EraseSector(sector_base);
    return STORAGE_OK;
}

/* 判断是否为系统参数 */
bool ParamStorage_IsSystemParameter(uint16_t param_id)
{
    return (param_id >= PARAM_ID_DEFAULT_MOTOR1_SPEED && param_id <= PARAM_ID_SYSTEM_CONFIG);
}