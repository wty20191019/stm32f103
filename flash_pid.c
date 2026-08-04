#include "flash_pid.h"
#include "stm32f10x_flash.h"


extern All_PID_Controler All_PID_Controler0;

/**
 * @brief  初始化 Flash 模块（解锁 + 首次保存）
 */
void Flash_Init(void)
{
    FLASH_Unlock();

    /* 检查是否第一次运行（Flash 全为 0xFF） */
    uint32_t first_word = *(volatile uint32_t *)PID_FLASH_ADDR_START;
    if (first_word == 0xFFFFFFFF)
    {
        Flash_SavePID(&All_PID_Controler0);
    }

    FLASH_Lock();
}

/**
 * @brief  保存 PID 参数到 Flash
 * @param  pid : 要保存的结构体指针
 */
void Flash_SavePID(const All_PID_Controler *pid)
{
    const uint8_t *src = (const uint8_t *)pid;
    uint32_t addr = PID_FLASH_ADDR_START;

    FLASH_Unlock();

    /* 1. 擦除整页（标准库用 FLASH_ErasePage） */
    FLASH_Status status;
    status = FLASH_ErasePage(PID_FLASH_ADDR_START);
    if (status != FLASH_COMPLETE)
    {
        //Error_Handler(); // 擦除失败，自行处理
        if (1){}
            
    }

    /* 2. 逐字写入（标准库用 FLASH_ProgramWord） */
    for (uint32_t i = 0; i < PID_FLASH_SIZE; i += 4)
    {
        uint32_t data = *(uint32_t *)(src + i);
        status = FLASH_ProgramWord(addr, data);
        if (status != FLASH_COMPLETE)
        {
            //Error_Handler();
            if (1) {}
        }
        addr += 4;
    }

    FLASH_Lock();
}

/**
 * @brief  从 Flash 加载 PID 参数，并复位运行时状态
 * @param  pid : 目标指针
 */
void Flash_LoadPID(All_PID_Controler *pid)
{
    uint32_t addr = PID_FLASH_ADDR_START;
    uint8_t *dst = (uint8_t *)pid;

    for (uint32_t i = 0; i < PID_FLASH_SIZE; i++)
    {
        dst[i] = *(volatile uint8_t *)addr++;
    }

    /* 复位所有 PID 的动态状态 */
    PID_Handle_t *all[] = {
        &pid->Pitch_Angle_Control,
        &pid->Pitch_Gyro_Control,
        &pid->Roll_Angle_Control,
        &pid->Roll_Gyro_Control,
        &pid->Yaw_Angle_Control,
        &pid->Yaw_Gyro_Control
    };
    for (int i = 0; i < 6; i++)
    {
        all[i]->integrator       = 0.0f;
        all[i]->prevError        = 0.0f;
        all[i]->prevMeasurement  = 0.0f;
        all[i]->prevDerivative   = 0.0f;
    }
}

/**
 * @brief  滑块调参函数（直接修改全局 All_PID_Controler0）
 * @param  sliderId : 滑块编号 1~18
 * @param  value    : 新参数值
 */

// pitch ↔ roll 对称 PID 同步
void ALL_Control_TunePidBySlider(uint32_t sliderId, float value)
{
    PID_Handle_t *pid_list[] = {
        &All_PID_Controler0.Pitch_Angle_Control, // 0
        &All_PID_Controler0.Pitch_Gyro_Control, // 1
        &All_PID_Controler0.Roll_Angle_Control, // 2
        &All_PID_Controler0.Roll_Gyro_Control, // 3
        &All_PID_Controler0.Yaw_Angle_Control, // 4
        &All_PID_Controler0.Yaw_Gyro_Control       // 5
    };

    // 滑块 ID 范围检查（1 ~ SLIDER_COUNT-1）
    if (sliderId < 1 || sliderId >= SLIDER_COUNT) return;

    uint32_t index = sliderId - 1;
    int pid_index = index / 3; // 0~5
    int param_index = index % 3; // 0:Kp, 1:Ki, 2:Kd

    // ---------- 1. 设置当前 PID 的参数 ----------
    switch (param_index)
    {
    case 0: pid_list[pid_index]->kp = value; break;
    case 1: pid_list[pid_index]->ki = value; break;
    case 2: pid_list[pid_index]->kd = value; break;
    default: break;
    }

    // ---------- 2. 同步 pitch ↔ roll（对称 PID） ----------
    int sym_index = -1;
    if (pid_index == 0)      sym_index = 2; // Pitch_Angle  ↔ Roll_Angle
    else if(pid_index == 1) sym_index = 3; // Pitch_Gyro   ↔ Roll_Gyro
    else if(pid_index == 2) sym_index = 0; // Roll_Angle   ↔ Pitch_Angle
    else if(pid_index == 3) sym_index = 1; // Roll_Gyro    ↔ Pitch_Gyro
    // Yaw (index 4,5) 不做同步

    if (sym_index != -1)
    {
        switch (param_index)
        {
        case 0: pid_list[sym_index]->kp = value; break;
        case 1: pid_list[sym_index]->ki = value; break;
        case 2: pid_list[sym_index]->kd = value; break;
        default: break;
        }
    }
}


//void ALL_Control_TunePidBySlider(uint32_t sliderId, float value)
//{
//    PID_Handle_t *pid_list[] = {
//        &All_PID_Controler0.Pitch_Angle_Control,
//        &All_PID_Controler0.Pitch_Gyro_Control,
//        &All_PID_Controler0.Roll_Angle_Control,
//        &All_PID_Controler0.Roll_Gyro_Control,
//        &All_PID_Controler0.Yaw_Angle_Control,
//        &All_PID_Controler0.Yaw_Gyro_Control
//    };
//
//    // 检查范围：1~18
//    if (sliderId < 1 || sliderId >= SLIDER_COUNT) return;
//
//    // 转换为内部索引（0~17）
//    uint32_t index = sliderId - 1;
//
//    int pid_index = index / 3; // 0~5
//    int param_index = index % 3; // 0:kp, 1:ki, 2:kd
//
//    switch (param_index)
//    {
//    case 0: pid_list[pid_index]->kp = value; break;
//    case 1: pid_list[pid_index]->ki = value; break;
//    case 2: pid_list[pid_index]->kd = value; break;
//    default: break;
//    }
//}



/**
 * @brief  每5秒调用一次，检测PID配置参数是否发生变化，若有变化则保存到Flash
 * @note   仅比较配置参数（kp, ki, kd, outMin/Max, integratorMin/Max, derivativeFilterAlpha），
 *         忽略运行时状态（积分器、前次误差等），避免误触发。
 */
void CheckAndSavePID(void)
{
    static All_PID_Controler lastSavedParams = { 0 }; // 上一次保存时的完整参数快照
    static uint8_t initialized = 0;

    // 第一次调用时记录快照
    if (!initialized)
    {
        memcpy(&lastSavedParams, &All_PID_Controler0, sizeof(All_PID_Controler));
        initialized = 1;
        return;
    }

    // 定义两个指针数组，分别指向当前参数和上次保存的快照中的各个PID
    PID_Handle_t* current[] = {
        &All_PID_Controler0.Pitch_Angle_Control,
        &All_PID_Controler0.Pitch_Gyro_Control,
        &All_PID_Controler0.Roll_Angle_Control,
        &All_PID_Controler0.Roll_Gyro_Control,
        &All_PID_Controler0.Yaw_Angle_Control,
        &All_PID_Controler0.Yaw_Gyro_Control
    };
    PID_Handle_t* saved[] = {
        &lastSavedParams.Pitch_Angle_Control,
        &lastSavedParams.Pitch_Gyro_Control,
        &lastSavedParams.Roll_Angle_Control,
        &lastSavedParams.Roll_Gyro_Control,
        &lastSavedParams.Yaw_Angle_Control,
        &lastSavedParams.Yaw_Gyro_Control
    };

    uint8_t changed = 0;
    for (int i = 0; i < 6; i++)
    {
        // 逐个比较配置参数（不比较 integrator、prevError 等运行时变量）
        if (current[i]->kp != saved[i]->kp ||
            current[i]->ki != saved[i]->ki ||
            current[i]->kd != saved[i]->kd ||
            current[i]->outMin != saved[i]->outMin ||
            current[i]->outMax != saved[i]->outMax ||
            current[i]->integratorMin != saved[i]->integratorMin ||
            current[i]->integratorMax != saved[i]->integratorMax ||
            current[i]->derivativeFilterAlpha != saved[i]->derivativeFilterAlpha)
        {
            changed = 1;
            break;
        }
    }

    if (changed)
    {
        Flash_SavePID(&All_PID_Controler0); // 保存到Flash
        memcpy(&lastSavedParams, &All_PID_Controler0, sizeof(All_PID_Controler)); // 更新快照
    }
}




