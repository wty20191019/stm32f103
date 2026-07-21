#ifndef __PID_FLASH_STORAGE_H__
#define __PID_FLASH_STORAGE_H__

#include <stdint.h>
#include <stdbool.h>
#include "pid.h"

/* Flash 存储地址 (STM32F103C6: 32KB Flash, 最后一页地址) */
/* Page size = 1KB, 共 32 页, 使用最后一页 0x08007C00 */
#define PID_FLASH_STORAGE_ADDR    (0x08007C00U)
#define PID_FLASH_PAGE_SIZE       (1024U)

/* PID 参数在 Flash 中的存储布局 */
/* 每个 PID 需要 3 个 float: kp, ki, kd */
/* 共 6 个 PID 控制器 */
typedef struct
{
    float pitch_angle_kp;
    float pitch_angle_ki;
    float pitch_angle_kd;

    float roll_angle_kp;
    float roll_angle_ki;
    float roll_angle_kd;

    float yaw_angle_kp;
    float yaw_angle_ki;
    float yaw_angle_kd;

    float pitch_gyro_kp;
    float pitch_gyro_ki;
    float pitch_gyro_kd;

    float roll_gyro_kp;
    float roll_gyro_ki;
    float roll_gyro_kd;

    float yaw_gyro_kp;
    float yaw_gyro_ki;
    float yaw_gyro_kd;

    uint32_t checksum;  /* 校验和, 用于验证数据有效性 */

} PID_FlashData_t;

/* Flash 数据有效标志 */
#define PID_FLASH_VALID_MAGIC     (0xA5B6C7D8U)

/* 初始化 Flash PID 存储模块 */
void PID_FlashStorage_Init(void);

/* 从 Flash 读取 PID 参数到 PID 句柄 */
bool PID_FlashStorage_Load(PID_FlashData_t *outData);

/* 将 PID 参数保存到 Flash */
bool PID_FlashStorage_Save(const PID_FlashData_t *data);

/* 从 PID 句柄打包数据到 Flash 结构体 */
void PID_FlashStorage_PackFromHandles(PID_FlashData_t *outData,
                                       const PID_Handle_t *pitchAngle,
                                       const PID_Handle_t *rollAngle,
                                       const PID_Handle_t *yawAngle,
                                       const PID_Handle_t *pitchGyro,
                                       const PID_Handle_t *rollGyro,
                                       const PID_Handle_t *yawGyro);

/* 从 Flash 结构体解包数据到 PID 句柄 */
void PID_FlashStorage_UnpackToHandles(const PID_FlashData_t *data,
                                       PID_Handle_t *pitchAngle,
                                       PID_Handle_t *rollAngle,
                                       PID_Handle_t *yawAngle,
                                       PID_Handle_t *pitchGyro,
                                       PID_Handle_t *rollGyro,
                                       PID_Handle_t *yawGyro);

/* 计算数据校验和 */
uint32_t PID_FlashStorage_CalculateChecksum(const PID_FlashData_t *data);

/* 判断 Flash 中是否有有效的 PID 数据 */
bool PID_FlashStorage_IsValid(void);

/* 使用默认参数填充结构体 */
void PID_FlashStorage_LoadDefaults(PID_FlashData_t *outData);

#endif /* __PID_FLASH_STORAGE_H__ */
