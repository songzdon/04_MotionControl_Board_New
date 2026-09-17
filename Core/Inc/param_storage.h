/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    param_storage.h
  * @brief   片内EEPROM参数读写存储模块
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

#ifndef __PARAM_STORAGE_H__
#define __PARAM_STORAGE_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* 参数存储区域枚举 */
typedef enum {
    PARAM_AREA_DEFAULT      = 0,    // 默认参数区域
    PARAM_AREA_USER         = 1,    // 用户参数区域
    PARAM_AREA_TEMPORARY    = 2     // 临时参数区域
} ParamArea_t;

/* 参数类型枚举 */
typedef enum {
    PARAM_TYPE_UINT8        = 0,    // 8位无符号整数
    PARAM_TYPE_UINT16       = 1,    // 16位无符号整数
    PARAM_TYPE_UINT32       = 2,    // 32位无符号整数
    PARAM_TYPE_FLOAT        = 3,    // 浮点数
    PARAM_TYPE_BOOL         = 4,    // 布尔值
    PARAM_TYPE_STRING       = 5     // 字符串
} ParamType_t;

/* 参数访问权限枚举 */
typedef enum {
    PARAM_ACCESS_READ_ONLY  = 0,    // 只读
    PARAM_ACCESS_READ_WRITE  = 1,    // 读写
    PARAM_ACCESS_SYSTEM      = 2     // 系统专用
} ParamAccess_t;

/* 参数结构体 */
typedef struct {
    uint16_t param_id;              // 参数ID
    ParamType_t param_type;        // 参数类型
    ParamAccess_t access_mode;      // 访问权限
    uint16_t data_size;            // 数据大小
    uint32_t address;               // 存储地址
    uint32_t checksum;             // 校验和
    char param_name[32];           // 参数名称
    bool modified;                 // 是否已修改
} Parameter_t;

/* 参数配置结构体 */
typedef struct {
    uint32_t default_motor_speeds[3];       // 电机默认转速 [pulse/s]
    uint32_t default_motor_directions[3];   // 电机默认方向
    uint32_t fault_flags;                  // 故障标志位
    uint32_t z_home_position;               // Z轴原点位置
    uint32_t motor_max_speeds[3];          // 电机最大速度
    uint32_t motor_accelerations[3];       // 电机加速度
    uint8_t system_config;                 // 系统配置标志
    uint8_t reserved[32];                  // 保留区域
} SystemParameters_t;

/* 用户参数结构体 */
typedef struct {
    uint32_t user_axis_offset[3];          // 用户轴偏移
    uint32_t user_scale_factors[3];        // 用户比例系数
    uint16_t user_limit_speeds[3];          // 用户限制速度
    uint8_t user_reserved[48];             // 用户保留区域
} UserParameters_t;

/* 存储操作结果枚举 */
typedef enum {
    STORAGE_OK              = 0,    // 操作成功
    STORAGE_ERROR          = 1,    // 存储错误
    STORAGE_INVALID_PARAM  = 2,    // 无效参数
    STORAGE_NO_MEMORY      = 3,     // 内存不足
    STORAGE_WRITE_FAILED   = 4,     // 写入失败
    STORAGE_READ_FAILED     = 5,     // 读取失败
    STORAGE_VERIFY_FAILED  = 6      // 验证失败
} StorageResult_t;

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* EEPROM参数定义 */
#define PARAM_STORAGE_MAGIC        0x4D435041  // "MCPA" 参数存储魔术字
#define PARAM_VERSION_MAJOR        1           // 主版本号
#define PARAM_VERSION_MINOR        0           // 次版本号
#define PARAM_BLOCK_SIZE           256         // 数据块大小
#define PARAM_HEADER_SIZE         64          // 头部大小
#define PARAM_DATA_SIZE           (PARAM_BLOCK_SIZE - PARAM_HEADER_SIZE) // 数据区域大小

/* 参数ID定义 */
#define PARAM_ID_DEFAULT_MOTOR1_SPEED    0x0001
#define PARAM_ID_DEFAULT_MOTOR2_SPEED    0x0002
#define PARAM_ID_DEFAULT_MOTOR3_SPEED    0x0003
#define PARAM_ID_DEFAULT_MOTOR1_DIR      0x0004
#define PARAM_ID_DEFAULT_MOTOR2_DIR      0x0005
#define PARAM_ID_DEFAULT_MOTOR3_DIR      0x0006
#define PARAM_ID_FAULT_FLAGS             0x0007
#define PARAM_ID_Z_HOME_POSITION         0x0008
#define PARAM_ID_MOTOR1_MAX_SPEED        0x0009
#define PARAM_ID_MOTOR2_MAX_SPEED        0x000A
#define PARAM_ID_MOTOR3_MAX_SPEED        0x000B
#define PARAM_ID_MOTOR1_ACCEL           0x000C
#define PARAM_ID_MOTOR2_ACCEL           0x000D
#define PARAM_ID_MOTOR3_ACCEL           0x000E
#define PARAM_ID_SYSTEM_CONFIG          0x000F
#define PARAM_ID_USER_AXIS_OFFSET_X      0x0010
#define PARAM_ID_USER_AXIS_OFFSET_Y      0x0011
#define PARAM_ID_USER_AXIS_OFFSET_Z      0x0012
#define PARAM_ID_USER_SCALE_FACTOR_X     0x0013
#define PARAM_ID_USER_SCALE_FACTOR_Y     0x0014
#define PARAM_ID_USER_SCALE_FACTOR_Z     0x0015

/* UI可调运动参数ID
 * 注：0x0016(Center_Distance) / 0x001A(Door_Open_Pos) 已废弃删除：
 *     - Center_Distance 原被当作归中软限位，与 0x003B 空载保护上限判据完全重复
 *     - Door_Open_Pos 属只存不用的死参数
 *     ID 保留空洞不复用，避免旧 Flash 残留值被误读 */
#define PARAM_ID_DOOR_SPEED         0x0017
#define PARAM_ID_DOOR_CLOSE_SPEED   0x0018
#define PARAM_ID_ACCELERATION       0x0019
#define PARAM_ID_CENTER_PUSH_SPEED  0x001B
#define PARAM_ID_HOME_SEARCH_SPEED  0x001C
#define PARAM_ID_CENTER_DIR         0x001D   // 归中推出方向 (0=反向推出, 1=正向推出)
#define PARAM_ID_M1_HOME_SPEED      0x001E   // M1原点搜索速度
#define PARAM_ID_M1_HOME_ACCEL      0x001F   // M1原点搜索加速度
#define PARAM_ID_M1_END_SPEED       0x0020   // M1另一端搜索/运行速度
#define PARAM_ID_M1_END_ACCEL       0x0021   // M1另一端搜索/运行加速度
#define PARAM_ID_M1_ORIGIN_PULSE    0x0022   // M1原点坐标
#define PARAM_ID_M1_END_PULSE       0x0023   // M1另一端坐标
#define PARAM_ID_M1_CURRENT_PULSE   0x0024   // M1保存的当前位置
#define PARAM_ID_M1_CALIB_FLAGS     0x0025   // M1标定有效标志

/* M2/M3 标定参数（与 M1 同构） */
#define PARAM_ID_M2_HOME_SPEED      0x0026
#define PARAM_ID_M2_HOME_ACCEL      0x0027
#define PARAM_ID_M2_END_SPEED       0x0028
#define PARAM_ID_M2_END_ACCEL       0x0029
#define PARAM_ID_M2_ORIGIN_PULSE    0x002A
#define PARAM_ID_M2_END_PULSE       0x002B
#define PARAM_ID_M2_CURRENT_PULSE   0x002C
#define PARAM_ID_M2_CALIB_FLAGS     0x002D

#define PARAM_ID_M3_HOME_SPEED      0x002E
#define PARAM_ID_M3_HOME_ACCEL      0x002F
#define PARAM_ID_M3_END_SPEED       0x0030
#define PARAM_ID_M3_END_ACCEL       0x0031
#define PARAM_ID_M3_ORIGIN_PULSE    0x0032
#define PARAM_ID_M3_END_PULSE       0x0033
#define PARAM_ID_M3_CURRENT_PULSE   0x0034
#define PARAM_ID_M3_CALIB_FLAGS     0x0035

/* 归中自适应运行参数（FREQ 单位 PPS，TIMEOUT 单位 ms） */
#define PARAM_ID_CENTER_FREQ_HIGH       0x0036   // 高速接近 PPS
#define PARAM_ID_CENTER_FREQ_MID        0x0037   // 中速推动 PPS
#define PARAM_ID_CENTER_FREQ_LOW        0x0038   // 极低速蠕行 PPS
#define PARAM_ID_CENTER_MAX_ACCEL       0x0039   // 加减速斜率 PPS/s
#define PARAM_ID_CENTER_TIMEOUT         0x003A   // LOW 阶段超时 ms（单侧FSR等另一侧）
#define PARAM_ID_CENTER_HIGH_TIMEOUT    0x0041   // HIGH 阶段超时 ms
#define PARAM_ID_CENTER_MID_TIMEOUT     0x0042   // MID 阶段超时 ms
#define PARAM_ID_CENTER_MAX_SAFE_PULSES 0x003B   // 空载保护上限（脉冲，硬件标定）
/* 演示虚拟位置（mm，从原点起算，左右可独立设置） */
#define PARAM_ID_DEMO_PHOTO_L           0x003C
#define PARAM_ID_DEMO_PHOTO_R           0x003D
#define PARAM_ID_DEMO_FSR_L             0x003E
#define PARAM_ID_DEMO_FSR_R             0x003F
/* 归中原点有效标志（Home_Valid，持久化） */
#define PARAM_ID_CENTER_HOME_VALID      0x0040

/* 当前最大参数 ID（命令层遍历/校验上限；新增参数时需同步更新此宏） */
#define PARAM_ID_LAST                   0x0042

/* 存储区域定义（W25Q64 SPI Flash 偏移地址，各区域独立 4KB 扇区） */
#define STORAGE_AREA_DEFAULT_START      0x000000  // 默认参数起始地址 (扇区0)
#define STORAGE_AREA_USER_START         0x001000  // 用户参数起始地址 (扇区1)
#define STORAGE_AREA_TEMP_START         0x002000  // 临时参数起始地址 (扇区2)

/* UI可调参数存储地址（独立扇区3，8KB空间 0x003000~0x005000） */
#define STORAGE_UI_PARAM_BASE           0x003000
/* +0 / +32 两个槽位原为 Center_Distance / Door_Open_Pos，已废弃空置，不要再复用 */
#define STORAGE_UI_DOOR_SPEED           (STORAGE_UI_PARAM_BASE + 8)
#define STORAGE_UI_DOOR_CLOSE_SPEED     (STORAGE_UI_PARAM_BASE + 16)
#define STORAGE_UI_ACCELERATION         (STORAGE_UI_PARAM_BASE + 24)
#define STORAGE_UI_CENTER_PUSH_SPEED    (STORAGE_UI_PARAM_BASE + 40)
#define STORAGE_UI_HOME_SEARCH_SPEED    (STORAGE_UI_PARAM_BASE + 48)
#define STORAGE_UI_CENTER_DIR           (STORAGE_UI_PARAM_BASE + 56)
#define STORAGE_UI_M1_HOME_SPEED        (STORAGE_UI_PARAM_BASE + 64)
#define STORAGE_UI_M1_HOME_ACCEL        (STORAGE_UI_PARAM_BASE + 72)
#define STORAGE_UI_M1_END_SPEED         (STORAGE_UI_PARAM_BASE + 80)
#define STORAGE_UI_M1_END_ACCEL         (STORAGE_UI_PARAM_BASE + 88)
#define STORAGE_UI_M1_ORIGIN_PULSE      (STORAGE_UI_PARAM_BASE + 96)
#define STORAGE_UI_M1_END_PULSE         (STORAGE_UI_PARAM_BASE + 104)
#define STORAGE_UI_M1_CURRENT_PULSE     (STORAGE_UI_PARAM_BASE + 112)
#define STORAGE_UI_M1_CALIB_FLAGS       (STORAGE_UI_PARAM_BASE + 120)

/* M2/M3 标定参数存储地址 */
#define STORAGE_UI_M2_HOME_SPEED        (STORAGE_UI_PARAM_BASE + 128)
#define STORAGE_UI_M2_HOME_ACCEL        (STORAGE_UI_PARAM_BASE + 136)
#define STORAGE_UI_M2_END_SPEED         (STORAGE_UI_PARAM_BASE + 144)
#define STORAGE_UI_M2_END_ACCEL         (STORAGE_UI_PARAM_BASE + 152)
#define STORAGE_UI_M2_ORIGIN_PULSE      (STORAGE_UI_PARAM_BASE + 160)
#define STORAGE_UI_M2_END_PULSE         (STORAGE_UI_PARAM_BASE + 168)
#define STORAGE_UI_M2_CURRENT_PULSE     (STORAGE_UI_PARAM_BASE + 176)
#define STORAGE_UI_M2_CALIB_FLAGS       (STORAGE_UI_PARAM_BASE + 184)

#define STORAGE_UI_M3_HOME_SPEED        (STORAGE_UI_PARAM_BASE + 192)
#define STORAGE_UI_M3_HOME_ACCEL        (STORAGE_UI_PARAM_BASE + 200)
#define STORAGE_UI_M3_END_SPEED         (STORAGE_UI_PARAM_BASE + 208)
#define STORAGE_UI_M3_END_ACCEL         (STORAGE_UI_PARAM_BASE + 216)
#define STORAGE_UI_M3_ORIGIN_PULSE      (STORAGE_UI_PARAM_BASE + 224)
#define STORAGE_UI_M3_END_PULSE         (STORAGE_UI_PARAM_BASE + 232)
#define STORAGE_UI_M3_CURRENT_PULSE     (STORAGE_UI_PARAM_BASE + 240)
#define STORAGE_UI_M3_CALIB_FLAGS       (STORAGE_UI_PARAM_BASE + 248)

/* 归中自适应参数存储地址 */
#define STORAGE_UI_CENTER_FREQ_HIGH        (STORAGE_UI_PARAM_BASE + 256)
#define STORAGE_UI_CENTER_FREQ_MID         (STORAGE_UI_PARAM_BASE + 264)
#define STORAGE_UI_CENTER_FREQ_LOW         (STORAGE_UI_PARAM_BASE + 272)
#define STORAGE_UI_CENTER_MAX_ACCEL        (STORAGE_UI_PARAM_BASE + 280)
#define STORAGE_UI_CENTER_TIMEOUT          (STORAGE_UI_PARAM_BASE + 288)
#define STORAGE_UI_CENTER_HIGH_TIMEOUT     (STORAGE_UI_PARAM_BASE + 344)
#define STORAGE_UI_CENTER_MID_TIMEOUT      (STORAGE_UI_PARAM_BASE + 352)
#define STORAGE_UI_CENTER_MAX_SAFE_PULSES  (STORAGE_UI_PARAM_BASE + 296)
#define STORAGE_UI_DEMO_PHOTO_L            (STORAGE_UI_PARAM_BASE + 304)
#define STORAGE_UI_DEMO_PHOTO_R            (STORAGE_UI_PARAM_BASE + 312)
#define STORAGE_UI_DEMO_FSR_L              (STORAGE_UI_PARAM_BASE + 320)
#define STORAGE_UI_DEMO_FSR_R              (STORAGE_UI_PARAM_BASE + 328)
#define STORAGE_UI_CENTER_HOME_VALID       (STORAGE_UI_PARAM_BASE + 336)

/* SPI Flash 初始化标记（独立扇区5起始，位于UI参数区之后，用于首启清理旧数据） */
#define STORAGE_MAGIC_ADDR              0x005000
#define STORAGE_MAGIC_VALUE             0xA5A5A5A5

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* 参数访问宏 */
#define PARAM_READ(param, type)       ParamStorage_Read(param, sizeof(type))
#define PARAM_WRITE(param, type, value) ParamStorage_Write(param, sizeof(type), &value)
#define PARAM_DEFAULT_VALUE(param)    ParamStorage_GetDefaultValue(param)

/* 校验和计算宏 */
#define CALCULATE_CHECKSUM(data, size) ParamStorage_CalculateChecksum(data, size)
#define VERIFY_CHECKSUM(data, size, checksum) (ParamStorage_CalculateChecksum(data, size) == checksum)

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
/* USER CODE BEGIN EFP */

/**
 * @brief  初始化参数存储系统
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_Init(void);

/**
 * @brief  加载所有参数
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_LoadAll(void);

/**
 * @brief  保存所有参数
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_SaveAll(void);

/**
 * @brief  保存系统参数
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_SaveSystem(void);

/**
 * @brief  保存用户参数
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_SaveUser(void);

/**
 * @brief  重置参数到默认值
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_ResetToDefaults(void);

/**
 * @brief  读取参数
 * @param  param_id: 参数ID
 * @param  buffer: 数据缓冲区
 * @param  size: 数据大小
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_Read(uint16_t param_id, void* buffer, uint16_t size);

/**
 * @brief  写入参数
 * @param  param_id: 参数ID
 * @param  buffer: 数据缓冲区
 * @param  size: 数据大小
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_Write(uint16_t param_id, const void* buffer, uint16_t size);

/**
 * @brief  获取默认参数值
 * @param  param_id: 参数ID
 * @param  buffer: 数据缓冲区
 * @param  size: 数据大小
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_GetDefaultValue(uint16_t param_id, void* buffer, uint16_t size);

/**
 * @brief  检查参数是否存在
 * @param  param_id: 参数ID
 * @retval true: 存在, false: 不存在
 */
bool ParamStorage_Exists(uint16_t param_id);

/**
 * @brief  删除参数
 * @param  param_id: 参数ID
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_Delete(uint16_t param_id);

/**
 * @brief  获取参数信息
 * @param  param_id: 参数ID
 * @param  param: 参数结构体指针
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_GetInfo(uint16_t param_id, Parameter_t* param);

/**
 * @brief  设置参数访问权限
 * @param  param_id: 参数ID
 * @param  access_mode: 访问权限
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_SetAccess(uint16_t param_id, ParamAccess_t access_mode);

/**
 * @brief  获取系统参数
 * @param  params: 系统参数结构体指针
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_GetSystemParams(SystemParameters_t* params);

/**
 * @brief  设置系统参数
 * @param  params: 系统参数结构体指针
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_SetSystemParams(const SystemParameters_t* params);

/**
 * @brief  获取用户参数
 * @param  params: 用户参数结构体指针
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_GetUserParams(UserParameters_t* params);

/**
 * @brief  设置用户参数
 * @param  params: 用户参数结构体指针
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_SetUserParams(const UserParameters_t* params);

/**
 * @brief  备份参数到指定区域
 * @param  source_area: 源区域
 * @param  dest_area: 目标区域
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_Backup(ParamArea_t source_area, ParamArea_t dest_area);

/**
 * @brief  从指定区域恢复参数
 * @param  source_area: 源区域
 * @param  dest_area: 目标区域
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_Restore(ParamArea_t source_area, ParamArea_t dest_area);

/**
 * @brief  擦除指定存储区域
 * @param  area: 存储区域
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_EraseArea(ParamArea_t area);

/**
 * @brief  验证参数完整性
 * @param  area: 存储区域
 * @retval 验证结果 (true: 有效, false: 无效)
 */
bool ParamStorage_VerifyIntegrity(ParamArea_t area);

/**
 * @brief  获取存储统计信息
 * @param  used_size: 已使用大小
 * @param  total_size: 总大小
 * @param  param_count: 参数数量
 * @retval 存储操作结果
 */
StorageResult_t ParamStorage_GetStats(uint32_t* used_size, uint32_t* total_size, uint16_t* param_count);

/**
 * @brief  打印参数信息
 * @param  param_id: 参数ID, 0表示打印所有参数
 * @retval None
 */
void ParamStorage_PrintInfo(uint16_t param_id);

/**
 * @brief  打印系统参数
 * @retval None
 */
void ParamStorage_PrintSystemParams(void);

/**
 * @brief  打印用户参数
 * @retval None
 */
void ParamStorage_PrintUserParams(void);

/**
 * @brief  打印存储统计信息
 * @retval None
 */
void ParamStorage_PrintStats(void);

/* 计算校验和函数 */
uint32_t ParamStorage_CalculateChecksum(const void* data, uint16_t size);

/* 检查EEPROM状态 */
bool ParamStorage_CheckEEPROMStatus(void);

/* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /* __PARAM_STORAGE_H__ */