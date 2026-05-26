/**
 * @file uart_protocol.cpp
 * @brief UART 通信协议模块 - 实现
 *
 * 通过 ESP32S3 的 Serial1（硬件 UART）将目标检测结果
 * 以 10 字节帧协议发送给 STM32H743 主控。
 *
 * 帧结构：
 *   Byte 0-1 : 0xAA 0x55         （帧头）
 *   Byte 2-3 : target_x 低/高字节（little-endian）
 *   Byte 4-5 : target_y 低/高字节（little-endian）
 *   Byte 6   : detected 标志
 *   Byte 7   : XOR 校验（对 Byte 2-6）
 *   Byte 8-9 : 0x0D 0x0A         （帧尾 CR+LF）
 *
 * 硬件平台：XIAO ESP32S3 Sense
 */

#include "uart_protocol.h"

/**
 * @brief 初始化 UART 串口
 *
 * 使用 config.h 中定义的 UART_BAUD、UART_TX_PIN、UART_RX_PIN
 * 配置 Serial1，数据格式为 8 数据位、无校验、1 停止位。
 */
void uart_init(void) {
    /* 配置 Serial1：波特率、8N1、RX 引脚、TX 引脚 */
    Serial1.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
}

/**
 * @brief 计算 XOR 校验和
 *
 * 对 data[0..len-1] 逐字节异或，返回最终校验值。
 * 初始累加器为 0，因此 len==0 时返回 0。
 *
 * @param data  输入字节数组
 * @param len   参与校验的字节数
 * @return uint8_t XOR 校验结果
 */
uint8_t uart_checksum(const uint8_t *data, uint8_t len) {
    uint8_t xor_val = 0;  /* 校验累加器，初始值为 0 */

    /* 逐字节异或 */
    for (uint8_t i = 0; i < len; i++) {
        xor_val ^= data[i];
    }

    return xor_val;
}

/**
 * @brief 发送目标数据帧
 *
 * 将 target_data_t 打包为 10 字节帧并写入 Serial1。
 * 发送前不做任何阻塞等待，依赖 Serial 缓冲区。
 *
 * @param data 指向目标数据的指针，调用者需确保非 NULL
 */
void uart_send_target(const target_data_t *data) {
    /* 帧缓冲区，共 UART_FRAME_LEN（10）字节 */
    uint8_t frame[UART_FRAME_LEN];

    /* Byte 0-1: 帧头 */
    frame[0] = UART_HEADER_1;   /* 0xAA */
    frame[1] = UART_HEADER_2;   /* 0x55 */

    /* Byte 2-3: target_x，little-endian（低字节在前） */
    frame[2] = (uint8_t)(data->target_x & 0xFF);         /* 低字节 */
    frame[3] = (uint8_t)((data->target_x >> 8) & 0xFF);  /* 高字节 */

    /* Byte 4-5: target_y，little-endian（低字节在前） */
    frame[4] = (uint8_t)(data->target_y & 0xFF);         /* 低字节 */
    frame[5] = (uint8_t)((data->target_y >> 8) & 0xFF);  /* 高字节 */

    /* Byte 6: 检测标志 */
    frame[6] = data->detected;

    /* Byte 7: XOR 校验（对 Byte 2-6 共 5 字节计算） */
    frame[7] = uart_checksum(&frame[2], 5);

    /* Byte 8-9: 帧尾 CR+LF */
    frame[8] = UART_FOOTER_1;   /* 0x0D */
    frame[9] = UART_FOOTER_2;   /* 0x0A */

    /* 一次性写入整帧到 Serial1 */
    Serial1.write(frame, UART_FRAME_LEN);
}
