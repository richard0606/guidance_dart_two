/**
 * @file uart_protocol.h
 * @brief UART 通信协议模块 - 头文件
 *
 * 定义目标检测数据结构及 UART 发送函数接口。
 * 通过 Serial1（硬件 UART）将目标坐标和检测标志
 * 以自定义帧协议发送给 STM32H743 主控。
 *
 * 帧格式（共 10 字节）：
 *   [0xAA][0x55][x_lo][x_hi][y_lo][y_hi][detected][checksum][0x0D][0x0A]
 *
 * 硬件平台：XIAO ESP32S3 Sense
 */

#ifndef UART_PROTOCOL_H
#define UART_PROTOCOL_H

#include <Arduino.h>
#include "config.h"

/**
 * @brief 目标检测数据结构
 *
 * 用于在模块间传递装甲板目标的像素坐标和检测状态。
 * 坐标以图像像素为单位，detected 为 1 表示检测到目标。
 */
typedef struct {
    int16_t target_x;    /**< 目标中心 X 坐标（像素），未检测到时为 0 */
    int16_t target_y;    /**< 目标中心 Y 坐标（像素），未检测到时为 0 */
    uint8_t detected;    /**< 检测标志：1 = 检测到目标，0 = 未检测到 */
} target_data_t;

/**
 * @brief 初始化 UART 串口
 *
 * 配置 Serial1 的波特率、数据格式和引脚映射，
 * 必须在发送数据前调用。
 */
void uart_init(void);

/**
 * @brief 发送目标数据帧
 *
 * 将目标坐标和检测状态打包为 10 字节帧并通过 Serial1 发出。
 * 帧头 0xAA 0x55，帧尾 0x0D 0x0A，中间为 little-endian 数据 + 校验。
 *
 * @param data 指向目标数据结构的指针，不可为 NULL
 */
void uart_send_target(const target_data_t *data);

/**
 * @brief 计算 XOR 校验和
 *
 * 对指定长度的字节数组逐字节进行异或运算，返回校验结果。
 * 用于帧校验字段（byte 7）。
 *
 * @param data  待校验的字节数组
 * @param len   数组长度
 * @return uint8_t 异或校验值
 */
uint8_t uart_checksum(const uint8_t *data, uint8_t len);

#endif // UART_PROTOCOL_H
