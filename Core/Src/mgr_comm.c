#include "mgr_comm.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdlib.h>

// 缓冲区定义
uint8_t rx_buffer[UART_RX_BUF_SIZE]; // DMA 循环接收缓存
uint8_t tx_buffer[UART_TX_BUF_SIZE]; // DMA 发送缓存

// 状态标志
volatile uint8_t msg_received = 0;
char cmd_string[UART_RX_BUF_SIZE];   // 用于处理解析的字符串

void Comm_Init(void) {
    // 启动 DMA 接收 (使用空闲中断 ReceiveToIdle)
    // 这是 STM32 HAL 库处理不定长 DMA 接收最高效的方法
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_buffer, UART_RX_BUF_SIZE);
}

// 接收完成回调 (由 HAL_UARTEx_RxEventCallback 调用)
void Comm_RxEventCallback(uint16_t Size) {
    // Size 是当前接收到的数据长度
    // 只要发生空闲中断，就把数据拷贝出来处理
    // 注意：在 Circular 模式下，这里需要简单处理， demo 简化为直接拷贝
    // 实际高并发项目建议用 RingBuffer，但此处用于电机指令足够
    
    if (Size < UART_RX_BUF_SIZE) {
        memcpy(cmd_string, rx_buffer, Size);
        cmd_string[Size] = '\0'; // 添加字符串结束符
        msg_received = 1;
    }
    // 重新启动空闲中断接收，避免一次接收后不再触发
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_buffer, UART_RX_BUF_SIZE);
}

// 解析指令
void Comm_CheckCommand(FOC_Mode *mode,
                       float *target_speed_ptr,
                       float *target_angle_ptr,
                       float *target_torque_ptr,
                       float *spd_kp_ptr,
                       float *spd_ki_ptr,
                       float *pos_kp_ptr) {
    if (msg_received) {
        // 支持一行多条指令，分隔符: 空格/逗号/分号/换行，如 "M0 A90 S100"
        char *p = cmd_string;
        while (*p) {
            // 跳过分隔符
            while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n' || *p == ',' || *p == ';') p++;
            if (*p == '\0') break;
            char cmd = *p++;
            float val = strtof(p, &p);
            switch (cmd) {
                case 'M':
                case 'm': {
                    int m = (int)val;
                    if (m < 0) m = 0;
                    if (m > 2) m = 2;
                    *mode = (FOC_Mode)m;
                    break;
                }
                case 'S':
                case 's':
                    *target_speed_ptr = val;
                    break;
                case 'A':
                case 'a':
                    *target_angle_ptr = val;
                    break;
                case 'T':
                case 't':
                    *target_torque_ptr = val;
                    break;
                case 'P':
                case 'p':
                    *spd_kp_ptr = val;
                    break;
                case 'I':
                case 'i':
                    *spd_ki_ptr = val;
                    break;
                case 'Q':
                case 'q':
                    *pos_kp_ptr = val;
                    break;
                default:
                    break;
            }
        }
        msg_received = 0; // 清除标志
    }
}

// 非阻塞 DMA 发送
void Comm_SendStatus(float target, float current, float voltage, int err_code) {
    if (huart1.gState == HAL_UART_STATE_READY) {
        // 避免依赖 printf 浮点，改用放大整数
        int t = (int)(target * 100);   // x100 保留两位
        int c = (int)(current * 100);
        int v = (int)(voltage * 100);
        int len = sprintf((char*)tx_buffer, "%d,%d,%d,%d\r\n", t, c, v, err_code);
        if (len > 0) {
            HAL_UART_Transmit_DMA(&huart1, tx_buffer, len);
        }
    }
}