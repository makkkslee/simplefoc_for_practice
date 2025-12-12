/* START OF FILE algo_foc.c */
#include "algo_foc.h"

#define _PI 3.14159265359f
#define _2PI 6.28318530718f

float _normalize(float angle) {
    // 使用 fmod 更安全，防止 while 死循环
    angle = fmodf(angle, 360.0f);
    if(angle > 180.0f) angle -= 360.0f;
    if(angle < -180.0f) angle += 360.0f;
    return angle;
}

float _constrain(float val, float min, float max) {
    if (val > max) return max;
    if (val < min) return min;
    return val;
}

void FOC_Init(FOC_State_t *foc, float poles, float v_supply) {
    foc->pole_pairs = poles;
    foc->voltage_limit = v_supply;
    foc->voltage_power = 4.0f; 
    foc->sensor_dir = 1.0f; // 默认值，会6被 Auto_Detect 覆盖
    foc->gear_ratio = 1.0f; // 1:1 默认无减速
    foc->mode = FOC_MODE_POSITION; // 默认角度模式启动
    
    // 调优后的 PID 参数
    foc->Kp_speed = 0.06f;  // 稍微减小 P，防止狂震
    foc->Ki_speed = 0.5f;   
    
    foc->posKp = 3.0f;
    foc->Kp_speed_pos = 0.1f;
    foc->Ki_speed_pos = 0.5f;

    foc->integrator_speed = 0.0f;
    foc->integrator_speed_pos = 0.0f;
}

void FOC_Align(FOC_State_t *foc, float mech_angle) {
    // 对应 App_Init 里的 HW_SetPWM(0.5, 0.0, 1.0);
    // 这个矢量对应的电角度是 -90度 (3*PI/2)
    float mech_rad = mech_angle * foc->sensor_dir * _PI / 180.0f;
    
    // ZeroOffset = ElectricAngle_Mech - ElectricAngle_Target
    //            = (Mech * PP) - (-PI/2)
    foc->zero_offset = (mech_rad * foc->pole_pairs) + (_PI / 2.0f);
    
    foc->target_angle = mech_angle;
    foc->target_speed_mech = 0.0f;
    
    // 重置 PID
    foc->integrator_speed = 0.0f;
    foc->integrator_speed_pos = 0.0f;
}

void FOC_Run(FOC_State_t *foc, float mech_angle, float mech_speed_dps, float dt, float *ua, float *ub, float *uc) {
    float ratio = (foc->gear_ratio > 0.0f) ? foc->gear_ratio : 1.0f;

    // 位置模式下使用输出轴的角度/速度作为反馈
    float angle_fb = mech_angle;
    float speed_fb = mech_speed_dps;
    if (foc->mode == FOC_MODE_POSITION) {
        angle_fb = mech_angle / ratio;
        speed_fb = mech_speed_dps / ratio;
    }

    foc->current_angle_mech = angle_fb;
    foc->current_speed_mech = speed_fb;

    float v_max = foc->voltage_power;
    float Uq = 0.0f;
    
    // --- M2: 力矩模式 ---
    if (foc->mode == FOC_MODE_TORQUE) {
        Uq = foc->target_torque_uq;
        foc->integrator_speed = 0.0f;
        foc->integrator_speed_pos = 0.0f;
    }
    // --- M0 & M1: 闭环模式 ---
    else {
        float target_spd = foc->target_speed_mech;

        // 位置模式 M1
        if (foc->mode == FOC_MODE_POSITION) {
            float err_pos = _normalize(foc->target_angle - angle_fb);
            float v_cmd = foc->posKp * err_pos;
            target_spd = _constrain(v_cmd, -2000.0f, 2000.0f);
            foc->integrator_speed = 0.0f;
        } else {
            foc->integrator_speed_pos = 0.0f;
        }

        // 速度环 PID
        float Kp = (foc->mode == FOC_MODE_POSITION) ? foc->Kp_speed_pos : foc->Kp_speed;
        float Ki = (foc->mode == FOC_MODE_POSITION) ? foc->Ki_speed_pos : foc->Ki_speed;
        float *integrator = (foc->mode == FOC_MODE_POSITION) ? &foc->integrator_speed_pos : &foc->integrator_speed;

    float err_spd = target_spd - speed_fb;
        
        // I 环抗饱和
        float prev_I = *integrator;
        *integrator += Ki * err_spd * dt;
        *integrator = _constrain(*integrator, -v_max, v_max);
        
        float out = (Kp * err_spd) + *integrator;
        
        // 动态抗饱和
        if (fabsf(out) > v_max) {
             if (out * err_spd > 0) *integrator = prev_I; // 回退
             out = _constrain(out, -v_max, v_max);
        }
        Uq = out;
    }

    foc->out_uq = Uq;
    
    // --- SVPWM 计算 ---
    float mech_rad = mech_angle * _PI / 180.0f;
    float angle_el = (mech_rad * foc->pole_pairs) - foc->zero_offset;
    
    // FOC 核心：电流(电压)矢量超前转子磁链 90 度
    float angle_pwm = angle_el + (_PI / 2.0f);

    if (Uq < 0) {
        angle_pwm += _PI;
        Uq = -Uq;
    }

    float val = Uq / foc->voltage_limit; 
    val = _constrain(val, 0.0f, 1.0f);

    *ua = 0.5f + 0.5f * val * cosf(angle_pwm);
    *ub = 0.5f + 0.5f * val * cosf(angle_pwm - 2.0944f);
    *uc = 0.5f + 0.5f * val * cosf(angle_pwm - 4.1888f);
}