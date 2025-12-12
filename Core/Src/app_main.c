/* START OF FILE app_main.c */
#include "app_main.h"
#include "bsp_motor_hw.h"
#include "algo_foc.h"
#include "mgr_comm.h"
#include <math.h>

FOC_State_t motor;

// --- DWT 计时相关 ---
volatile uint32_t *DWT_CYCCNT = (volatile uint32_t *)0xE0001004;
volatile uint32_t *DWT_CONTROL = (volatile uint32_t *)0xE0001000;
volatile uint32_t *SCB_DEMCR = (volatile uint32_t *)0xE000EDFC;

void DWT_Init(void) {
    *SCB_DEMCR |= 0x01000000;
    *DWT_CYCCNT = 0;
    *DWT_CONTROL |= 1;
}

uint32_t GetMicros(void) {
    return *DWT_CYCCNT / 168; // F405 @ 168MHz
}

// 辅助：检测方向
void Auto_Detect_Direction(void) {
    // 1. 施加电压矢量 0度 (Ua=1, Ub=0, Uc=0)
    HW_SetPWM(0.8f, 0.0f, 0.0f);
    HAL_Delay(500);
    float angle1 = HW_ReadAngle();

    // 2. 施加电压矢量 90度 (Ua=0.5, Ub=0.866, Uc=0) -> 近似 Ua=0.5, Ub=1.0, Uc=0.5
    // 这会让转子在电角度上正向旋转 90 度
    HW_SetPWM(0.5f, 0.9f, 0.5f);
    HAL_Delay(500);
    float angle2 = HW_ReadAngle();

    // 3. 归零电压
    HW_SetPWM(0.0f, 0.0f, 0.0f);

    // 4. 判断方向
    // 处理跨越 360/0 度的情况
    float delta = angle2 - angle1;
    if (delta > 180.0f) delta -= 360.0f;
    if (delta < -180.0f) delta += 360.0f;

    // 如果电角度增加了(我们发波让它增加)，但传感器读数减少了(负数)，说明方向反了
    // 阈值选 5.0 度，防止噪声干扰
    if (delta > 5.0f) {
        motor.sensor_dir = 1.0f; 
    } else if (delta < -5.0f) {
        motor.sensor_dir = -1.0f;
    } else {
        // 没动？可能是电压不够或者极对数极多，默认保持 1.0
        motor.sensor_dir = 1.0f;
    }
}

void App_Init(void) {
    DWT_Init();
    HW_Init();
    Comm_Init();
    
    // 1. 初始化参数
    FOC_Init(&motor, 7.0f, 12.0f);
    motor.gear_ratio = 12.0f; // 1:12 减速器，控制为输出轴角度
    
    // 2. 开启驱动
    HW_EnableDrive(1);
    
    // 3. 自动检测传感器方向 (关键修复)
    Auto_Detect_Direction();

    // 4. 校准零点 (强拖)
    // 施加电角度 -90度 (270度) 的矢量，用于 Align
    // Ua=0.5, Ub=0.0, Uc=1.0 (近似指向 C相, 对应 -90度附近)
    HW_SetPWM(0.5f, 0.0f, 1.0f); 
    HAL_Delay(800);
    
    // 读取当前角度作为零点基准
    FOC_Align(&motor, HW_ReadAngle());
    
    // 归零输出
    HW_SetPWM(0.5f, 0.5f, 0.5f);
}

void App_Loop(void) {
    static uint32_t time_prev = 0;
    static uint32_t tick_telemetry = 0;
    static float prev_angle = 0.0f;
    static float speed_lp = 0.0f;
    static uint8_t is_first = 1;
    
    uint32_t time_now = GetMicros();
    float dt = (time_now - time_prev) * 1e-6f;
    if (dt > 0.1f) dt = 0.0f;
    if (dt < 1e-6f) dt = 1e-6f;
    time_prev = time_now;

    // --- 1. 读取传感器 ---
    float raw_angle = HW_ReadAngle();
    
    // 【重点】应用自动检测到的方向
    float angle = raw_angle * motor.sensor_dir;

    // --- 2. 速度计算与滤波 ---
    float dtheta = angle - prev_angle;
    if (dtheta > 180.0f) dtheta -= 360.0f;
    if (dtheta < -180.0f) dtheta += 360.0f;
    
    // 简单的毛刺过滤
    if (fabsf(dtheta) > 40.0f) dtheta = 0.0f; 

    float raw_speed = 0.0f;
    if (dt > 0.0f) raw_speed = dtheta / dt;
    
    if (is_first) { raw_speed = 0; prev_angle = angle; is_first = 0; }
    
    // 调整滤波系数：09 比较平滑，兼顾延迟
    speed_lp = 0.90f * speed_lp + 0.01f * raw_speed;
    prev_angle = angle;

    // --- 3. 接收指令 ---
    float *kp_ptr = (motor.mode == FOC_MODE_POSITION) ? &motor.Kp_speed_pos : &motor.Kp_speed;
    float *ki_ptr = (motor.mode == FOC_MODE_POSITION) ? &motor.Ki_speed_pos : &motor.Ki_speed;
    
    Comm_CheckCommand(&motor.mode,
                      &motor.target_speed_mech,
                      &motor.target_angle,
                      &motor.target_torque_uq,
                      kp_ptr, ki_ptr,
                      &motor.posKp);

    // --- 4. FOC 运行 ---
    float ua, ub, uc;
    FOC_Run(&motor, angle, speed_lp, dt, &ua, &ub, &uc);
    
    // --- 5. 硬件输出 ---
    HW_SetPWM(ua, ub, uc);
    
    // --- 6. 状态回传 ---
    if (HAL_GetTick() - tick_telemetry > 50) {
        float v1 = 0, v2 = 0;
        if(motor.mode == FOC_MODE_SPEED) {
            v1 = motor.target_speed_mech; v2 = speed_lp;
        } else if (motor.mode == FOC_MODE_POSITION) {
            v1 = motor.target_angle; v2 = angle;
        } else {
            v1 = motor.target_torque_uq; v2 = motor.out_uq;
        }
        Comm_SendStatus(v1, v2, motor.out_uq, HW_GetAngleError());
        tick_telemetry = HAL_GetTick();
    }
}