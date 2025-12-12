/* START OF FILE algo_foc.h */
#ifndef ALGO_FOC_H
#define ALGO_FOC_H

#include <math.h>

typedef enum {
    FOC_MODE_SPEED = 0,
    FOC_MODE_POSITION = 1,
    FOC_MODE_TORQUE = 2
} FOC_Mode;

typedef struct {
    // --- 参数设置 ---
    float pole_pairs;       // 极对数
    float voltage_limit;    // 供电电压 (12V)
    float voltage_power;    // 限制最大输出电压 (如 4V)
    float sensor_dir;       // 传感器方向：+1 或 -1
    float gear_ratio;       // 减速比：电机角度 / 输出角度
    
    // --- 运行状态 ---
    FOC_Mode mode;
    float zero_offset;      // 零点偏移量
    
    // --- 目标与观测 ---
    float target_angle;     // 目标角度 (deg)
    float target_speed_mech;// 目标速度 (deg/s)
    float target_torque_uq; // 目标电压/力矩 (Volts)
    
    float current_speed_mech;
    float current_angle_mech;
    float out_uq;           // 实际输出的 Uq 电压
    
    // --- PID 控制器 ---
    // M0: 速度环
    float Kp_speed; 
    float Ki_speed; 
    float integrator_speed; // 速度环积分存储

    // M1: 位置环内嵌速度环 (串级PID)
    float Kp_speed_pos;     // 位置模式下的速度 P
    float Ki_speed_pos;     // 位置模式下的速度 I
    float integrator_speed_pos; 

    // M1: 位置环外环
    float posKp;            // 位置 P
    // (位置环通常不需要 I，纯 P 即可，除非有极高精度要求)
} FOC_State_t;

void FOC_Init(FOC_State_t *foc, float poles, float v_supply);
void FOC_Align(FOC_State_t *foc, float mech_angle);
void FOC_Run(FOC_State_t *foc, float mech_angle, float mech_speed_dps, float dt, float *ua, float *ub, float *uc);

#endif