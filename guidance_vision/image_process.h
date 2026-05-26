/**
 * @file image_process.h
 * @brief 图像处理核心模块 - 头文件
 *
 * 实现完整的 RM 装甲板检测图像处理流水线：
 *   1. HSV 颜色空间转换 + 二值化
 *   2. 形态学开运算（腐蚀 + 膨胀）去噪
 *   3. 连通域标记（两遍扫描 + Union-Find）
 *   4. 灯条配对（几何约束筛选）
 *
 * 所有运算均使用整数算术，适配 ESP32 嵌入式平台。
 *
 * 硬件平台：XIAO ESP32S3 Sense
 */

#ifndef IMAGE_PROCESS_H
#define IMAGE_PROCESS_H

#include <stdint.h>
#include "config.h"
#include "uart_protocol.h"

// ============================================================
// 连通域数据结构
// ============================================================

/**
 * @brief 连通域（Blob）描述结构体
 *
 * 记录单个连通域的边界框、面积和质心信息。
 * 用于灯条筛选和配对阶段。
 */
typedef struct {
    uint16_t x_min;    /**< 边界框左上角 X 坐标（ROI 内相对坐标） */
    uint16_t y_min;    /**< 边界框左上角 Y 坐标（ROI 内相对坐标） */
    uint16_t x_max;    /**< 边界框右下角 X 坐标（ROI 内相对坐标） */
    uint16_t y_max;    /**< 边界框右下角 Y 坐标（ROI 内相对坐标） */
    uint16_t area;     /**< 连通域面积（白色像素数） */
    uint16_t cx;       /**< 质心 X 坐标（ROI 内相对坐标） */
    uint16_t cy;       /**< 质心 Y 坐标（ROI 内相对坐标） */
    uint16_t width;    /**< 边界框宽度 = x_max - x_min + 1 */
    uint16_t height;   /**< 边界框高度 = y_max - y_min + 1 */
} blob_t;

// ============================================================
// 常量定义
// ============================================================

/** 最大连通域数量，超出部分将被丢弃 */
#define MAX_BLOBS   32

/** 最大标签数（Union-Find 的标签上限） */
#define MAX_LABELS  64

// ============================================================
// 函数接口
// ============================================================

/**
 * @brief 初始化图像处理模块
 *
 * 分配二值化缓冲区、形态学临时缓冲区和标签缓冲区。
 * 缓冲区大小为 ROI_W * ROI_H 字节。
 * 必须在调用 image_process() 前调用一次。
 *
 * @return 0 成功，-1 内存分配失败
 */
int image_process_init(void);

/**
 * @brief 图像处理主函数（完整流水线）
 *
 * 依次执行：hsv_threshold → morph_open → find_blobs → pair_blobs
 * 并测量总处理耗时。
 *
 * @param frame    输入帧数据（RGB565 格式，little-endian）
 * @param width    帧宽度（像素），应为 CAMERA_WIDTH
 * @param height   帧高度（像素），应为 CAMERA_HEIGHT
 * @param result   [out] 检测结果（目标坐标和检测标志）
 * @return 处理耗时（微秒）
 */
uint32_t image_process(const uint8_t *frame, uint16_t width, uint16_t height,
                       target_data_t *result);

/**
 * @brief HSV 颜色阈值分割（仅处理 ROI 区域）
 *
 * 遍历 ROI 内每个像素：读取 RGB565 → 转 HSV → 判断是否为绿色。
 * 绿色像素写 255，非绿色写 0。
 *
 * @param frame    输入帧数据（RGB565 格式）
 * @param width    帧宽度（像素）
 * @param height   帧高度（像素）
 * @param binary   [out] 二值化输出（大小 ROI_W * ROI_H）
 */
void hsv_threshold(const uint8_t *frame, uint16_t width, uint16_t height,
                   uint8_t *binary);

/**
 * @brief 形态学开运算（3x3 核）
 *
 * 先腐蚀再膨胀，消除小噪点区域。
 *   - 腐蚀：3x3 邻域全部为白色 → 中心保持白色
 *   - 膨胀：3x3 邻域中心为白色 → 全部设为白色
 *
 * @param binary   [in/out] 二值化图像（大小 ROI_W * ROI_H）
 * @param width    ROI 宽度（ROI_W）
 * @param height   ROI 高度（ROI_H）
 */
void morph_open(uint8_t *binary, uint16_t width, uint16_t height);

/**
 * @brief 连通域标记（两遍扫描 + Union-Find）
 *
 * 第一遍：逐行扫描，检查 4 个已处理邻居（左、左上、上、右上），
 *         分配新标签或复用最小邻居标签，合并等价标签。
 * 第二遍：解析标签等价关系，计算每个连通域的面积、边界框和质心。
 * 最后按面积、宽高、长宽比筛选有效连通域。
 *
 * @param binary     输入二值化图像（大小 width * height）
 * @param width      图像宽度
 * @param height     图像高度
 * @param blobs      [out] 输出连通域数组
 * @param max_blobs  输出数组最大容量
 * @return 有效连通域数量
 */
int find_blobs(const uint8_t *binary, uint16_t width, uint16_t height,
               blob_t *blobs, int max_blobs);

/**
 * @brief 灯条配对
 *
 * 从候选灯条中寻找满足几何约束的配对：
 *   - Y 坐标差 < PAIR_Y_DIFF_MAX
 *   - 水平距离在 [PAIR_X_DIST_MIN, PAIR_X_DIST_MAX]
 *   - 高度比 < PAIR_HEIGHT_RATIO
 *
 * 输出最佳配对的中心坐标（相对于图像中心的偏移量）。
 *
 * @param blobs        候选灯条数组
 * @param blob_count   候选灯条数量
 * @param img_center_x 图像中心 X 坐标
 * @param img_center_y 图像中心 Y 坐标
 * @param result       [out] 检测结果（目标坐标和检测标志）
 */
void pair_blobs(const blob_t *blobs, int blob_count,
                uint16_t img_center_x, uint16_t img_center_y,
                target_data_t *result);

#endif // IMAGE_PROCESS_H
