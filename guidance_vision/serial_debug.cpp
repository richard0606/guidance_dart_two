/**
 * @file serial_debug.cpp
 * @brief 串口调试输出模块 - 实现
 *
 * 通过 USB 串口输出系统状态信息，用于开发阶段实时监控。
 * 所有输出均为人类可读的文本格式，便于串口监视器查看。
 */

#include "serial_debug.h"

/**
 * @brief 初始化调试串口并打印系统配置摘要
 *
 * 启动 Serial（USB CDC），等待端口就绪后输出当前系统的
 * 关键配置参数，方便现场调试时确认参数是否正确。
 */
void debug_init(void) {
    /* 启动调试串口，波特率由 config.h 中 DEBUG_SERIAL_BAUD 定义 */
    Serial.begin(DEBUG_SERIAL_BAUD);

    /* 等待串口端口就绪（USB CDC 需要枚举时间） */
    while (!Serial) {
        delay(10);
    }

    /* 打印分隔线，便于区分重启前后的输出 */
    Serial.println("========================================");
    Serial.println("  RM 装甲板检测系统 - 调试输出");
    Serial.println("========================================");

    /* 打印摄像头采集分辨率 */
    Serial.printf("[CONFIG] Resolution: %dx%d @ %d fps\n",
                  CAMERA_WIDTH, CAMERA_HEIGHT, CAMERA_FPS_TARGET);

    /* 打印 ROI 裁剪区域 */
    Serial.printf("[CONFIG] ROI: (%d,%d) %dx%d\n",
                  ROI_X, ROI_Y, ROI_W, ROI_H);

    /* 打印 HSV 阈值范围 */
    Serial.printf("[CONFIG] HSV H:[%d-%d] S:[%d-%d] V:[%d-%d]\n",
                  HSV_H_MIN, HSV_H_MAX,
                  HSV_S_MIN, HSV_S_MAX,
                  HSV_V_MIN, HSV_V_MAX);

    /* 打印 UART 通信波特率 */
    Serial.printf("[CONFIG] UART Baud: %d\n", UART_BAUD);

    /* 打印形态学核大小 */
    Serial.printf("[CONFIG] Morph Kernel: %d\n", MORPH_KERNEL_SIZE);

    Serial.println("========================================\n");
}

/**
 * @brief 打印当前帧率
 *
 * 仅在 DEBUG_PRINT_FPS 为 1 时输出，避免不必要的串口占用。
 * 输出格式示例："[FPS] 85.3"
 *
 * @param fps 当前帧率值（帧/秒）
 */
void debug_print_fps(float fps) {
#if DEBUG_PRINT_FPS
    Serial.printf("[FPS] %.1f\n", fps);
#endif
}

/**
 * @brief 打印目标检测结果
 *
 * 仅在 DEBUG_PRINT_TARGET 为 1 时输出。
 * 若 detected 为 1 则打印坐标；否则打印"未检测到"提示。
 *
 * @param data 指向目标数据结构的指针
 */
void debug_print_target(const target_data_t *data) {
#if DEBUG_PRINT_TARGET
    if (data->detected) {
        /* 检测到目标，打印中心坐标 */
        Serial.printf("[TARGET] x=%d y=%d\n", data->target_x, data->target_y);
    } else {
        /* 未检测到目标 */
        Serial.println("[TARGET] 未检测到");
    }
#endif
}

/**
 * @brief 打印各阶段处理耗时
 *
 * 仅在 DEBUG_PRINT_TIME 为 1 时输出。
 * 分别显示 HSV 分割、连通域/形态学处理和总耗时，
 * 便于定位性能瓶颈。
 *
 * @param hsv_us   HSV 颜色分割耗时（微秒）
 * @param blob_us  连通域处理耗时（微秒）
 * @param total_us 总处理耗时（微秒）
 */
void debug_print_timing(uint32_t hsv_us, uint32_t blob_us, uint32_t total_us) {
#if DEBUG_PRINT_TIME
    Serial.printf("[TIME] HSV:%luus Morph:%luus Total:%luus\n",
                  (unsigned long)hsv_us,
                  (unsigned long)blob_us,
                  (unsigned long)total_us);
#endif
}

/**
 * @brief 打印检测到的连通域数量
 *
 * 始终输出，不受 DEBUG_PRINT_* 宏控制。
 * 用于快速判断 HSV 阈值和面积筛选是否合理。
 * 输出格式示例："[BLOB] count=12"
 *
 * @param count 检测到的连通域个数
 */
void debug_print_blob_count(uint8_t count) {
    Serial.printf("[BLOB] count=%d\n", count);
}
