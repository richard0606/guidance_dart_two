/**
 * @file serial_debug.h
 * @brief 串口调试输出模块 - 头文件
 *
 * 通过 USB 串口打印系统运行状态，包括帧率、目标坐标、
 * 处理耗时和连通域数量等信息，方便开发阶段实时监控。
 *
 * 各打印函数受 config.h 中 DEBUG_PRINT_* 宏控制，
 * 量产时可统一关闭以减少串口开销。
 */

#ifndef SERIAL_DEBUG_H
#define SERIAL_DEBUG_H

#include <Arduino.h>
#include "config.h"
#include "uart_protocol.h"

/**
 * @brief 初始化调试串口
 *
 * 以 DEBUG_SERIAL_BAUD 波率启动 Serial，并打印系统信息：
 * - 采集分辨率（CAMERA_WIDTH x CAMERA_HEIGHT）
 * - HSV 阈值范围
 * - UART 通信波特率
 */
void debug_init(void);

/**
 * @brief 打印当前帧率
 *
 * 受 DEBUG_PRINT_FPS 宏控制。格式："[FPS] xx.x"
 *
 * @param fps 当前帧率值（帧/秒）
 */
void debug_print_fps(float fps);

/**
 * @brief 打印目标检测结果
 *
 * 受 DEBUG_PRINT_TARGET 宏控制。
 * 若检测到目标则打印坐标；否则打印"未检测到"。
 *
 * @param data 指向目标数据结构的指针，不可为 NULL
 */
void debug_print_target(const target_data_t *data);

/**
 * @brief 打印各阶段处理耗时
 *
 * 受 DEBUG_PRINT_TIME 宏控制。格式："[TIME] HSV:xxxus Morph:xxxus Total:xxxus"
 *
 * @param hsv_us   HSV 颜色分割耗时（微秒）
 * @param blob_us  连通域/形态学处理耗时（微秒）
 * @param total_us 总处理耗时（微秒）
 */
void debug_print_timing(uint32_t hsv_us, uint32_t blob_us, uint32_t total_us);

/**
 * @brief 打印检测到的连通域数量
 *
 * 始终打印，不受 DEBUG_PRINT_* 宏控制，用于快速判断检测灵敏度。
 * 格式："[BLOB] count=N"
 *
 * @param count 检测到的连通域个数
 */
void debug_print_blob_count(uint8_t count);

#endif // SERIAL_DEBUG_H
