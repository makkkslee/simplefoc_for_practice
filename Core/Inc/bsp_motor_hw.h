#ifndef BSP_MOTOR_HW_H
#define BSP_MOTOR_HW_H

#include "main.h"
#include "tim.h"
#include "i2c.h"

void HW_Init(void);
void HW_SetPWM(float ua, float ub, float uc); // 输入 0.0 ~ 1.0
void HW_EnableDrive(uint8_t state);
float HW_ReadAngle(void); // 返回 0~360度
int HW_GetAngleError(void); // 0 正常，非0 表示读角失败

#endif