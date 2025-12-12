#ifndef MGR_COMM_H
#define MGR_COMM_H

#include "main.h"
#include "usart.h"
#include "algo_foc.h"

// 定义接收缓冲区大小
#define UART_RX_BUF_SIZE 128
// 定义发送缓冲区大小
#define UART_TX_BUF_SIZE 128

// 对外接口
void Comm_Init(void);
void Comm_CheckCommand(FOC_Mode *mode,
					   float *target_speed_ptr,
					   float *target_angle_ptr,
					   float *target_torque_ptr,
					   float *spd_kp_ptr,
					   float *spd_ki_ptr,
					   float *pos_kp_ptr); // 解析指令
void Comm_SendStatus(float target, float current, float voltage, int err_code); // DMA发送状态
void Comm_RxEventCallback(uint16_t Size); // 供 HAL 回调调用

#endif