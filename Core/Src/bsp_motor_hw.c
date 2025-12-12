/* START OF FILE bsp_motor_hw.c */
#include "bsp_motor_hw.h"

// AS5600 地址
#define AS5600_ADDR (0x36 << 1)
#define AS5600_REG_ANGLE 0x0C 

static int angle_err = 0;

void HW_Init(void) {
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HW_EnableDrive(0); 
}

void HW_EnableDrive(uint8_t state) {
    // 根据实际板子修改引脚，这里假设是 PB12
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, state ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void HW_SetPWM(float ua, float ub, float uc) {
    // 严格限制在 0.0 ~ 1.0
    if (ua > 1.0f) {
        ua = 1.0f;
    } else if (ua < 0.0f) {
        ua = 0.0f;
    }

    if (ub > 1.0f) {
        ub = 1.0f;
    } else if (ub < 0.0f) {
        ub = 0.0f;
    }

    if (uc > 1.0f) {
        uc = 1.0f;
    } else if (uc < 0.0f) {
        uc = 0.0f;
    }

    // 假设 ARR = 4199 (168MHz / 4200 = 40kHz PWM)
    uint16_t arr = 4199;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint16_t)(ua * arr));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint16_t)(ub * arr));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, (uint16_t)(uc * arr));
}

float HW_ReadAngle(void) {
    uint8_t raw[2];
    if (HAL_I2C_Mem_Read(&hi2c1, AS5600_ADDR, AS5600_REG_ANGLE, 1, raw, 2, 10) == HAL_OK) {
        uint16_t val = ((uint16_t)raw[0] << 8) | raw[1];
        val &= 0x0FFF; // 12-bit
        angle_err = 0;
        return (val / 4096.0f) * 360.0f;
    }
    angle_err = 1;
    // 读失败时返回一个不可能的值或上一次的值，这里简单返回 0
    return 0.0f; 
}

int HW_GetAngleError(void) {
    return (int)HAL_I2C_GetError(&hi2c1); 
}