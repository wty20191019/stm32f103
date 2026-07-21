#include "pid_flash_storage.h"
#include "include.h"

/* 内部函数声明 */
static void FLASH_Unlock_Internal(void);
static void FLASH_Lock_Internal(void);
static FLASH_Status FLASH_ErasePage_Internal(uint32_t pageAddress);
static FLASH_Status FLASH_ProgramWord_Internal(uint32_t address, uint32_t data);
static FLASH_Status FLASH_WaitForLastOperation_Internal(uint32_t timeout);

/* 计算数据校验和 (不含 checksum 字段本身) */
uint32_t PID_FlashStorage_CalculateChecksum(const PID_FlashData_t *data)
{
    uint32_t sum = 0U;
    const uint32_t *p = (const uint32_t *)data;
    uint32_t count = (sizeof(PID_FlashData_t) - sizeof(uint32_t)) / sizeof(uint32_t);

    for (uint32_t i = 0U; i < count; i++)
    {
        sum += p[i];
    }

    return sum;
}

/* 使用默认参数填充结构体 */
void PID_FlashStorage_LoadDefaults(PID_FlashData_t *outData)
{
    if (outData == NULL)
    {
        return;
    }

    /* 角度环默认参数 */
    outData->pitch_angle_kp = 1.00f;
    outData->pitch_angle_ki = 0.00f;
    outData->pitch_angle_kd = 0.00f;

    outData->roll_angle_kp = 1.00f;
    outData->roll_angle_ki = 0.00f;
    outData->roll_angle_kd = 0.00f;

    outData->yaw_angle_kp = 1.00f;
    outData->yaw_angle_ki = 0.00f;
    outData->yaw_angle_kd = 0.00f;

    /* 角速度环默认参数 */
    outData->pitch_gyro_kp = 1.00f;
    outData->pitch_gyro_ki = 0.00f;
    outData->pitch_gyro_kd = 0.00f;

    outData->roll_gyro_kp = 1.00f;
    outData->roll_gyro_ki = 0.00f;
    outData->roll_gyro_kd = 0.00f;

    outData->yaw_gyro_kp = 1.00f;
    outData->yaw_gyro_ki = 0.00f;
    outData->yaw_gyro_kd = 0.00f;

    outData->checksum = PID_FLASH_VALID_MAGIC;
}

/* 从 PID 句柄打包数据到 Flash 结构体 */
void PID_FlashStorage_PackFromHandles(PID_FlashData_t *outData,
                                       const PID_Handle_t *pitchAngle,
                                       const PID_Handle_t *rollAngle,
                                       const PID_Handle_t *yawAngle,
                                       const PID_Handle_t *pitchGyro,
                                       const PID_Handle_t *rollGyro,
                                       const PID_Handle_t *yawGyro)
{
    if (outData == NULL)
    {
        return;
    }

    outData->pitch_angle_kp = pitchAngle ? pitchAngle->kp : 1.00f;
    outData->pitch_angle_ki = pitchAngle ? pitchAngle->ki : 0.00f;
    outData->pitch_angle_kd = pitchAngle ? pitchAngle->kd : 0.00f;

    outData->roll_angle_kp = rollAngle ? rollAngle->kp : 1.00f;
    outData->roll_angle_ki = rollAngle ? rollAngle->ki : 0.00f;
    outData->roll_angle_kd = rollAngle ? rollAngle->kd : 0.00f;

    outData->yaw_angle_kp = yawAngle ? yawAngle->kp : 1.00f;
    outData->yaw_angle_ki = yawAngle ? yawAngle->ki : 0.00f;
    outData->yaw_angle_kd = yawAngle ? yawAngle->kd : 0.00f;

    outData->pitch_gyro_kp = pitchGyro ? pitchGyro->kp : 1.00f;
    outData->pitch_gyro_ki = pitchGyro ? pitchGyro->ki : 0.00f;
    outData->pitch_gyro_kd = pitchGyro ? pitchGyro->kd : 0.00f;

    outData->roll_gyro_kp = rollGyro ? rollGyro->kp : 1.00f;
    outData->roll_gyro_ki = rollGyro ? rollGyro->ki : 0.00f;
    outData->roll_gyro_kd = rollGyro ? rollGyro->kd : 0.00f;

    outData->yaw_gyro_kp = yawGyro ? yawGyro->kp : 1.00f;
    outData->yaw_gyro_ki = yawGyro ? yawGyro->ki : 0.00f;
    outData->yaw_gyro_kd = yawGyro ? yawGyro->kd : 0.00f;

    outData->checksum = PID_FlashStorage_CalculateChecksum(outData);
}

/* 从 Flash 结构体解包数据到 PID 句柄 */
void PID_FlashStorage_UnpackToHandles(const PID_FlashData_t *data,
                                       PID_Handle_t *pitchAngle,
                                       PID_Handle_t *rollAngle,
                                       PID_Handle_t *yawAngle,
                                       PID_Handle_t *pitchGyro,
                                       PID_Handle_t *rollGyro,
                                       PID_Handle_t *yawGyro)
{
    if (data == NULL)
    {
        return;
    }

    if (pitchAngle)
    {
        pitchAngle->kp = data->pitch_angle_kp;
        pitchAngle->ki = data->pitch_angle_ki;
        pitchAngle->kd = data->pitch_angle_kd;
    }

    if (rollAngle)
    {
        rollAngle->kp = data->roll_angle_kp;
        rollAngle->ki = data->roll_angle_ki;
        rollAngle->kd = data->roll_angle_kd;
    }

    if (yawAngle)
    {
        yawAngle->kp = data->yaw_angle_kp;
        yawAngle->ki = data->yaw_angle_ki;
        yawAngle->kd = data->yaw_angle_kd;
    }

    if (pitchGyro)
    {
        pitchGyro->kp = data->pitch_gyro_kp;
        pitchGyro->ki = data->pitch_gyro_ki;
        pitchGyro->kd = data->pitch_gyro_kd;
    }

    if (rollGyro)
    {
        rollGyro->kp = data->roll_gyro_kp;
        rollGyro->ki = data->roll_gyro_ki;
        rollGyro->kd = data->roll_gyro_kd;
    }

    if (yawGyro)
    {
        yawGyro->kp = data->yaw_gyro_kp;
        yawGyro->ki = data->yaw_gyro_ki;
        yawGyro->kd = data->yaw_gyro_kd;
    }
}

/* 判断 Flash 中是否有有效的 PID 数据 */
bool PID_FlashStorage_IsValid(void)
{
    const PID_FlashData_t *stored = (const PID_FlashData_t *)PID_FLASH_STORAGE_ADDR;

    /* 检查地址是否包含有效的浮点数值 (非全0或全FF) */
    if (stored->checksum == 0xFFFFFFFFU || stored->checksum == 0x00000000U)
    {
        return false;
    }

    uint32_t calcChecksum = PID_FlashStorage_CalculateChecksum(stored);
    return (calcChecksum == stored->checksum);
}

/* 从 Flash 读取 PID 参数 */
bool PID_FlashStorage_Load(PID_FlashData_t *outData)
{
    if (outData == NULL)
    {
        return false;
    }

    if (!PID_FlashStorage_IsValid())
    {
        return false;
    }

    const PID_FlashData_t *stored = (const PID_FlashData_t *)PID_FLASH_STORAGE_ADDR;
    memcpy(outData, stored, sizeof(PID_FlashData_t));
    return true;
}

/* 将 PID 参数保存到 Flash */
bool PID_FlashStorage_Save(const PID_FlashData_t *data)
{
    if (data == NULL)
    {
        return false;
    }

    FLASH_Status status;
    uint32_t addr = PID_FLASH_STORAGE_ADDR;
    const uint32_t *src = (const uint32_t *)data;
    uint32_t wordCount = sizeof(PID_FlashData_t) / sizeof(uint32_t);

    /* 解锁 Flash */
    FLASH_Unlock_Internal();

    /* 清除状态标志 */
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_WRPRTERR | FLASH_SR_PGERR;

    /* 擦除页 */
    status = FLASH_ErasePage_Internal(PID_FLASH_STORAGE_ADDR);
    if (status != FLASH_COMPLETE)
    {
        FLASH_Lock_Internal();
        return false;
    }

    /* 写入数据 */
    for (uint32_t i = 0U; i < wordCount; i++)
    {
        status = FLASH_ProgramWord_Internal(addr, src[i]);
        if (status != FLASH_COMPLETE)
        {
            FLASH_Lock_Internal();
            return false;
        }
        addr += sizeof(uint32_t);
    }

    /* 锁定 Flash */
    FLASH_Lock_Internal();

    return true;
}

/* 初始化 Flash PID 存储模块 */
void PID_FlashStorage_Init(void)
{
    /* 模块初始化, 目前不需要特殊操作 */
    /* 实际加载在 AllControl_Init 中完成 */
}

/* ======================== 内部 Flash 操作函数 ======================== */

static void FLASH_Unlock_Internal(void)
{
    /* 写入解锁密钥 */
    FLASH->KEYR = FLASH_KEY1;
    FLASH->KEYR = FLASH_KEY2;
}

static void FLASH_Lock_Internal(void)
{
    /* 设置 LOCK 位 */
    FLASH->CR |= FLASH_CR_LOCK;
}

static FLASH_Status FLASH_WaitForLastOperation_Internal(uint32_t timeout)
{
    FLASH_Status status = FLASH_COMPLETE;

    /* 等待 BSY 位清零 */
    while ((FLASH->SR & FLASH_SR_BSY) != 0U)
    {
        if (timeout != 0xFFFFFFFFU)
        {
            timeout--;
            if (timeout == 0U)
            {
                status = FLASH_TIMEOUT;
                break;
            }
        }
    }

    /* 检查错误标志 */
    if ((FLASH->SR & FLASH_SR_WRPRTERR) != 0U)
    {
        status = FLASH_ERROR_WRP;
    }
    else if ((FLASH->SR & FLASH_SR_PGERR) != 0U)
    {
        status = FLASH_ERROR_PG;
    }

    /* 清除状态标志 */
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_WRPRTERR | FLASH_SR_PGERR;

    return status;
}

static FLASH_Status FLASH_ErasePage_Internal(uint32_t pageAddress)
{
    FLASH_Status status = FLASH_WaitForLastOperation_Internal(0x000FFFFF);

    if (status == FLASH_COMPLETE)
    {
        /* 设置页擦除位 */
        FLASH->CR |= FLASH_CR_PER;
        /* 设置页地址 */
        FLASH->AR = pageAddress;
        /* 开始擦除 */
        FLASH->CR |= FLASH_CR_STRT;

        /* 等待完成 */
        status = FLASH_WaitForLastOperation_Internal(0x000FFFFF);

        /* 清除页擦除位 */
        FLASH->CR &= ~FLASH_CR_PER;
    }

    return status;
}

static FLASH_Status FLASH_ProgramWord_Internal(uint32_t address, uint32_t data)
{
    FLASH_Status status = FLASH_WaitForLastOperation_Internal(0x000FFFFF);

    if (status == FLASH_COMPLETE)
    {
        /* 设置编程位 */
        FLASH->CR |= FLASH_CR_PG;

        /* 写入数据 (STM32 Flash 是 16 位宽度, 需要分两次写入) */
        *(__IO uint16_t *)address = (uint16_t)data;
        status = FLASH_WaitForLastOperation_Internal(0x000FFFFF);

        if (status == FLASH_COMPLETE)
        {
            *(__IO uint16_t *)(address + 2U) = (uint16_t)(data >> 16);
            status = FLASH_WaitForLastOperation_Internal(0x000FFFFF);
        }

        /* 清除编程位 */
        FLASH->CR &= ~FLASH_CR_PG;
    }

    return status;
}
