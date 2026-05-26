/**
 * @file image_process.cpp
 * @brief 图像处理核心模块 - 实现
 *
 * 实现完整的 RM 装甲板检测流水线：
 *   hsv_threshold → morph_open → find_blobs → pair_blobs
 *
 * 所有运算均为定点整数，无浮点依赖（pair_blobs 除外），
 * 以满足 ESP32 实时处理的性能要求。
 *
 * 硬件平台：XIAO ESP32S3 Sense
 */

#include "image_process.h"
#include "hsv_lut.h"
#include <Arduino.h>
#include <stdlib.h>
#include <string.h>

// ============================================================
// 静态缓冲区（全局，避免栈溢出）
// ============================================================

/** 二值化输出缓冲区（ROI_W * ROI_H 字节） */
static uint8_t *binary_buf = NULL;

/** 形态学运算临时缓冲区（ROI_W * ROI_H 字节） */
static uint8_t *morph_buf = NULL;

/** 连通域标签缓冲区（ROI_W * ROI_H 个 uint16_t） */
static uint16_t *label_buf = NULL;

/** Union-Find 父节点数组（MAX_LABELS 个元素） */
static uint16_t uf_parent[MAX_LABELS];

/** Union-Find 标签面积统计（MAX_LABELS 个元素） */
static uint16_t uf_area[MAX_LABELS];

/** Union-Find 标签边界框：x_min, y_min, x_max, y_max */
static uint16_t uf_xmin[MAX_LABELS];
static uint16_t uf_ymin[MAX_LABELS];
static uint16_t uf_xmax[MAX_LABELS];
static uint16_t uf_ymax[MAX_LABELS];

/** Union-Find 标签质心累加器（用于计算 cx, cy） */
static uint32_t uf_sum_x[MAX_LABELS];
static uint32_t uf_sum_y[MAX_LABELS];

// ============================================================
// Union-Find 辅助函数
// ============================================================

/**
 * @brief 查找标签的根节点（路径压缩）
 *
 * @param label  待查找的标签
 * @return 根节点标签
 */
static uint16_t uf_find(uint16_t label)
{
    /* 路径压缩：沿父链查找根节点 */
    uint16_t root = label;
    while (uf_parent[root] != root) {
        root = uf_parent[root];
    }
    /* 将路径上所有节点直接指向根，加速后续查找 */
    while (uf_parent[label] != root) {
        uint16_t next = uf_parent[label];
        uf_parent[label] = root;
        label = next;
    }
    return root;
}

/**
 * @brief 合并两个标签的等价集合
 *
 * 将标签 b 的根合并到标签 a 的根下。
 *
 * @param a  标签 a
 * @param b  标签 b
 */
static void uf_union(uint16_t a, uint16_t b)
{
    uint16_t ra = uf_find(a);
    uint16_t rb = uf_find(b);
    if (ra != rb) {
        /* 将较大根指向较小根，保持标签编号有序 */
        if (ra < rb) {
            uf_parent[rb] = ra;
        } else {
            uf_parent[ra] = rb;
        }
    }
}

// ============================================================
// image_process_init
// ============================================================

/**
 * @brief 初始化图像处理模块
 *
 * 分配三个缓冲区（二值化、形态学、标签）。
 * 大小为 ROI_W * ROI_H，适合 ESP32-S3 的 RAM 容量。
 *
 * @return 0 成功，-1 内存分配失败
 */
int image_process_init(void)
{
    uint32_t roi_size = (uint32_t)ROI_W * ROI_H;

    /* 分配二值化缓冲区（1 字节/像素） */
    binary_buf = (uint8_t *)malloc(roi_size);
    if (binary_buf == NULL) {
        return -1;
    }

    /* 分配形态学临时缓冲区（1 字节/像素） */
    morph_buf = (uint8_t *)malloc(roi_size);
    if (morph_buf == NULL) {
        free(binary_buf);
        binary_buf = NULL;
        return -1;
    }

    /* 分配标签缓冲区（2 字节/像素，存储标签编号） */
    label_buf = (uint16_t *)malloc(roi_size * sizeof(uint16_t));
    if (label_buf == NULL) {
        free(binary_buf);
        free(morph_buf);
        binary_buf = NULL;
        morph_buf = NULL;
        return -1;
    }

    return 0;
}

// ============================================================
// hsv_threshold - HSV 颜色阈值分割
// ============================================================

/**
 * @brief HSV 颜色阈值分割（仅处理 ROI 区域）
 *
 * 遍历 ROI 内的每个像素：
 *   1. 从帧缓冲区读取 RGB565 像素（little-endian，低字节在前）
 *   2. 调用 rgb565_to_hsv() 转换为 HSV 颜色空间
 *   3. 调用 is_green_hsv() 判断是否为绿色灯条
 *   4. 写入二值化结果（255 = 绿色，0 = 非绿色）
 *
 * @param frame    输入帧数据（RGB565 格式）
 * @param width    帧宽度（像素），用于计算像素偏移
 * @param height   帧高度（像素），未使用，保留接口一致性
 * @param binary   [out] 二值化输出（大小 ROI_W * ROI_H）
 */
void hsv_threshold(const uint8_t *frame, uint16_t width, uint16_t height,
                   uint8_t *binary)
{
    (void)height; /* 避免未使用参数警告 */

    /* 遍历 ROI 区域的每一行 */
    for (uint16_t y = 0; y < ROI_H; y++) {
        /* 计算帧中当前行的起始字节偏移 */
        uint16_t src_y = ROI_Y + y;
        uint32_t row_offset = (uint32_t)src_y * width * 2; /* RGB565 = 2 字节/像素 */

        /* 遍历 ROI 区域的每一列 */
        for (uint16_t x = 0; x < ROI_W; x++) {
            uint16_t src_x = ROI_X + x;

            /* 读取 RGB565 像素（little-endian：低字节在前） */
            uint32_t byte_idx = row_offset + (uint32_t)src_x * 2;
            uint16_t pixel = (uint16_t)frame[byte_idx] |
                             ((uint16_t)frame[byte_idx + 1] << 8);

            /* 转换为 HSV 颜色空间 */
            uint8_t h, s, v;
            rgb565_to_hsv(pixel, &h, &s, &v);

            /* 判断是否为绿色灯条，写入二值化结果 */
            uint32_t dst_idx = (uint32_t)y * ROI_W + x;
            binary[dst_idx] = is_green_hsv(h, s, v) ? 255 : 0;
        }
    }
}

// ============================================================
// morph_open - 形态学开运算
// ============================================================

/**
 * @brief 形态学开运算（3x3 核）
 *
 * 开运算 = 腐蚀 → 膨胀，用于消除小噪点区域。
 *
 * 腐蚀规则：3x3 邻域内所有像素均为白色(255)时，中心保持白色。
 * 膨胀规则：3x3 邻域中心为白色(255)时，所有邻居设为白色。
 *
 * 使用 morph_buf 作为临时缓冲区存储腐蚀结果。
 *
 * @param binary   [in/out] 二值化图像（大小 width * height）
 * @param width    ROI 宽度（ROI_W）
 * @param height   ROI 高度（ROI_H）
 */
void morph_open(uint8_t *binary, uint16_t width, uint16_t height)
{
    /* ---- 第一步：腐蚀（结果写入 morph_buf） ---- */
    memset(morph_buf, 0, (uint32_t)width * height);

    for (uint16_t y = 1; y < height - 1; y++) {
        for (uint16_t x = 1; x < width - 1; x++) {
            uint32_t idx = (uint32_t)y * width + x;

            /*
             * 检查 3x3 邻域的 8 个邻居是否全部为白色。
             * 只要有任何一个邻居为黑色，则腐蚀结果为黑色。
             */
            int all_white = 1;
            for (int ky = -1; ky <= 1 && all_white; ky++) {
                for (int kx = -1; kx <= 1; kx++) {
                    if (ky == 0 && kx == 0) continue; /* 跳过中心 */
                    if (binary[idx + ky * width + kx] == 0) {
                        all_white = 0;
                        break;
                    }
                }
            }
            morph_buf[idx] = all_white ? 255 : 0;
        }
    }

    /* ---- 第二步：膨胀（从 morph_buf 读取，结果写回 binary） ---- */
    memset(binary, 0, (uint32_t)width * height);

    for (uint16_t y = 1; y < height - 1; y++) {
        for (uint16_t x = 1; x < width - 1; x++) {
            uint32_t idx = (uint32_t)y * width + x;

            /* 如果腐蚀后中心为白色，则膨胀：设置 3x3 邻域所有像素为白色 */
            if (morph_buf[idx] == 255) {
                for (int ky = -1; ky <= 1; ky++) {
                    for (int kx = -1; kx <= 1; kx++) {
                        binary[idx + ky * width + kx] = 255;
                    }
                }
            }
        }
    }
}

// ============================================================
// find_blobs - 连通域标记（两遍扫描 + Union-Find）
// ============================================================

/**
 * @brief 连通域标记（两遍扫描 + Union-Find）
 *
 * 第一遍扫描（左→右，上→下）：
 *   检查 4 个已处理邻居（左、左上、上、右上），
 *   分配新标签或复用最小邻居标签，合并等价标签。
 *
 * 第二遍扫描：
 *   通过 Union-Find 解析标签等价关系，
 *   累加面积、更新边界框和质心坐标。
 *
 * 最后按面积、宽高、长宽比筛选有效灯条。
 *
 * @param binary     输入二值化图像
 * @param width      图像宽度
 * @param height     图像高度
 * @param blobs      [out] 输出连通域数组
 * @param max_blobs  输出数组最大容量
 * @return 有效连通域数量
 */
int find_blobs(const uint8_t *binary, uint16_t width, uint16_t height,
               blob_t *blobs, int max_blobs)
{
    /* 初始化标签缓冲区（0 = 未标记） */
    memset(label_buf, 0, (uint32_t)width * height * sizeof(uint16_t));

    /* 当前分配的标签编号 */
    uint16_t next_label = 1;

    /* 初始化 Union-Find 父节点数组 */
    for (uint16_t i = 0; i < MAX_LABELS; i++) {
        uf_parent[i] = i;
    }

    /* ---- 第一遍扫描：分配标签并合并等价集 ---- */
    for (uint16_t y = 0; y < height; y++) {
        for (uint16_t x = 0; x < width; x++) {
            uint32_t idx = (uint32_t)y * width + x;

            /* 黑色像素跳过 */
            if (binary[idx] == 0) {
                continue;
            }

            /*
             * 检查 4 个已处理邻居（8 连通中的 4 个）：
             *   左 (x-1, y)
             *   左上 (x-1, y-1)
             *   上 (x, y-1)
             *   右上 (x+1, y-1)
             */
            uint16_t min_label = 0; /* 最小邻居标签，0 表示无邻居 */

            /* 左邻居 */
            if (x > 0) {
                uint16_t lbl = label_buf[idx - 1];
                if (lbl > 0) {
                    min_label = lbl;
                }
            }
            /* 左上邻居 */
            if (x > 0 && y > 0) {
                uint16_t lbl = label_buf[idx - 1 - width];
                if (lbl > 0) {
                    if (min_label == 0 || lbl < min_label) {
                        min_label = lbl;
                    }
                }
            }
            /* 上邻居 */
            if (y > 0) {
                uint16_t lbl = label_buf[idx - width];
                if (lbl > 0) {
                    if (min_label == 0 || lbl < min_label) {
                        min_label = lbl;
                    }
                }
            }
            /* 右上邻居 */
            if (x < width - 1 && y > 0) {
                uint16_t lbl = label_buf[idx + 1 - width];
                if (lbl > 0) {
                    if (min_label == 0 || lbl < min_label) {
                        min_label = lbl;
                    }
                }
            }

            if (min_label == 0) {
                /* 无邻居标签，分配新标签 */
                if (next_label < MAX_LABELS) {
                    label_buf[idx] = next_label;
                    next_label++;
                }
                /* 标签用尽则跳过（极少见） */
            } else {
                /* 使用最小邻居标签 */
                label_buf[idx] = min_label;

                /* 合并其他邻居标签到最小标签 */
                if (x > 0 && label_buf[idx - 1] > 0 && label_buf[idx - 1] != min_label) {
                    uf_union(min_label, label_buf[idx - 1]);
                }
                if (x > 0 && y > 0 && label_buf[idx - 1 - width] > 0 &&
                    label_buf[idx - 1 - width] != min_label) {
                    uf_union(min_label, label_buf[idx - 1 - width]);
                }
                if (y > 0 && label_buf[idx - width] > 0 &&
                    label_buf[idx - width] != min_label) {
                    uf_union(min_label, label_buf[idx - width]);
                }
                if (x < width - 1 && y > 0 && label_buf[idx + 1 - width] > 0 &&
                    label_buf[idx + 1 - width] != min_label) {
                    uf_union(min_label, label_buf[idx + 1 - width]);
                }
            }
        }
    }

    /* ---- 第二遍扫描：解析标签、计算统计信息 ---- */

    /* 初始化统计累加器 */
    for (uint16_t i = 0; i < MAX_LABELS; i++) {
        uf_area[i] = 0;
        uf_xmin[i] = width;
        uf_ymin[i] = height;
        uf_xmax[i] = 0;
        uf_ymax[i] = 0;
        uf_sum_x[i] = 0;
        uf_sum_y[i] = 0;
    }

    /* 扫描所有像素，累加到根标签的统计信息 */
    for (uint16_t y = 0; y < height; y++) {
        for (uint16_t x = 0; x < width; x++) {
            uint32_t idx = (uint32_t)y * width + x;
            uint16_t lbl = label_buf[idx];
            if (lbl == 0) continue;

            /* 查找根标签 */
            uint16_t root = uf_find(lbl);

            /* 累加面积 */
            uf_area[root]++;

            /* 更新边界框 */
            if (x < uf_xmin[root]) uf_xmin[root] = x;
            if (y < uf_ymin[root]) uf_ymin[root] = y;
            if (x > uf_xmax[root]) uf_xmax[root] = x;
            if (y > uf_ymax[root]) uf_ymax[root] = y;

            /* 累加质心坐标 */
            uf_sum_x[root] += x;
            uf_sum_y[root] += y;
        }
    }

    /* ---- 筛选并输出有效连通域 ---- */
    int count = 0;

    for (uint16_t lbl = 1; lbl < next_label && count < max_blobs; lbl++) {
        /* 只处理根标签（父节点指向自身） */
        if (uf_parent[lbl] != lbl) continue;

        uint16_t area = uf_area[lbl];
        if (area == 0) continue;

        /* 计算边界框尺寸 */
        uint16_t w = uf_xmax[lbl] - uf_xmin[lbl] + 1;
        uint16_t h = uf_ymax[lbl] - uf_ymin[lbl] + 1;

        /* 面积筛选 */
        if (area < BLOB_AREA_MIN || area > BLOB_AREA_MAX) continue;

        /* 宽度筛选 */
        if (w < BLOB_WIDTH_MIN || w > BLOB_WIDTH_MAX) continue;

        /* 高度筛选 */
        if (h < BLOB_HEIGHT_MIN || h > BLOB_HEIGHT_MAX) continue;

        /* 长宽比筛选（高/宽，灯条应为竖直长条） */
        if (w == 0) continue; /* 防止除零 */
        float aspect = (float)h / (float)w;
        if (aspect < BLOB_ASPECT_MIN || aspect > BLOB_ASPECT_MAX) continue;

        /* 填充输出结构体 */
        blobs[count].x_min = uf_xmin[lbl];
        blobs[count].y_min = uf_ymin[lbl];
        blobs[count].x_max = uf_xmax[lbl];
        blobs[count].y_max = uf_ymax[lbl];
        blobs[count].area  = area;
        /* 质心 = 坐标累加和 / 面积 */
        blobs[count].cx    = (uint16_t)(uf_sum_x[lbl] / area);
        blobs[count].cy    = (uint16_t)(uf_sum_y[lbl] / area);
        blobs[count].width = w;
        blobs[count].height = h;

        count++;
    }

    return count;
}

// ============================================================
// pair_blobs - 灯条配对
// ============================================================

/**
 * @brief 灯条配对
 *
 * 遍历所有候选灯条对，检查以下几何约束：
 *   1. Y 坐标差 < PAIR_Y_DIFF_MAX（两灯条在同一水平线附近）
 *   2. X 距离在 [PAIR_X_DIST_MIN, PAIR_X_DIST_MAX]（装甲板宽度合理）
 *   3. 高度比 < PAIR_HEIGHT_RATIO（两灯条高度接近）
 *
 * 在所有有效配对中选择 X 距离最小的一对（最可能的装甲板）。
 * 输出坐标为相对于图像中心的偏移量。
 *
 * @param blobs        候选灯条数组
 * @param blob_count   候选灯条数量
 * @param img_center_x 图像中心 X 坐标
 * @param img_center_y 图像中心 Y 坐标
 * @param result       [out] 检测结果
 */
void pair_blobs(const blob_t *blobs, int blob_count,
                uint16_t img_center_x, uint16_t img_center_y,
                target_data_t *result)
{
    /* 默认未检测到目标 */
    result->detected = 0;
    result->target_x = 0;
    result->target_y = 0;

    /* 至少需要 2 个灯条才能配对 */
    if (blob_count < 2) {
        return;
    }

    int best_i = -1;
    int best_j = -1;
    uint16_t best_x_dist = UINT16_MAX; /* 选择距离最小的配对 */

    /* 遍历所有灯条对 */
    for (int i = 0; i < blob_count - 1; i++) {
        for (int j = i + 1; j < blob_count; j++) {
            /* 约束 1：Y 坐标差 */
            int16_t y_diff = (int16_t)blobs[i].cy - (int16_t)blobs[j].cy;
            if (y_diff < 0) y_diff = -y_diff;
            if (y_diff > PAIR_Y_DIFF_MAX) continue;

            /* 约束 2：X 距离 */
            int16_t x_dist = (int16_t)blobs[i].cx - (int16_t)blobs[j].cx;
            if (x_dist < 0) x_dist = -x_dist;
            if (x_dist < PAIR_X_DIST_MIN || x_dist > PAIR_X_DIST_MAX) continue;

            /* 约束 3：高度比（高/低） */
            uint16_t h_max, h_min;
            if (blobs[i].height >= blobs[j].height) {
                h_max = blobs[i].height;
                h_min = blobs[j].height;
            } else {
                h_max = blobs[j].height;
                h_min = blobs[i].height;
            }
            if (h_min == 0) continue; /* 防止除零 */
            float height_ratio = (float)h_max / (float)h_min;
            if (height_ratio > PAIR_HEIGHT_RATIO) continue;

            /* 记录最佳配对（X 距离最小） */
            if ((uint16_t)x_dist < best_x_dist) {
                best_x_dist = (uint16_t)x_dist;
                best_i = i;
                best_j = j;
            }
        }
    }

    /* 输出最佳配对的结果 */
    if (best_i >= 0 && best_j >= 0) {
        /*
         * 目标中心 = 两灯条中心的中点
         * 坐标相对于图像中心：正 = 右/下，负 = 左/上
         */
        uint16_t pair_cx = (blobs[best_i].cx + blobs[best_j].cx) / 2;
        uint16_t pair_cy = (blobs[best_i].cy + blobs[best_j].cy) / 2;

        /*
         * 加上 ROI 偏移量，转换为整帧坐标
         * 再减去图像中心，得到相对偏移
         */
        result->target_x = (int16_t)(pair_cx + ROI_X) - (int16_t)img_center_x;
        result->target_y = (int16_t)(pair_cy + ROI_Y) - (int16_t)img_center_y;
        result->detected = 1;
    }
}

// ============================================================
// image_process - 图像处理主函数
// ============================================================

/**
 * @brief 图像处理主函数（完整流水线）
 *
 * 依次执行以下步骤并测量总耗时：
 *   1. hsv_threshold()  - HSV 颜色分割 + 二值化
 *   2. morph_open()     - 形态学开运算去噪
 *   3. find_blobs()     - 连通域标记与筛选
 *   4. pair_blobs()     - 灯条配对
 *
 * @param frame    输入帧数据（RGB565 格式）
 * @param width    帧宽度
 * @param height   帧高度
 * @param result   [out] 检测结果
 * @return 处理耗时（微秒）
 */
uint32_t image_process(const uint8_t *frame, uint16_t width, uint16_t height,
                       target_data_t *result)
{
    /* 记录开始时间 */
    uint32_t t_start = micros();

    /* 步骤 1：HSV 颜色阈值分割（仅处理 ROI 区域） */
    hsv_threshold(frame, width, height, binary_buf);

    /* 步骤 2：形态学开运算（腐蚀 + 膨胀） */
    morph_open(binary_buf, ROI_W, ROI_H);

    /* 步骤 3：连通域标记 */
    blob_t blobs[MAX_BLOBS];
    int blob_count = find_blobs(binary_buf, ROI_W, ROI_H, blobs, MAX_BLOBS);

    /* 步骤 4：灯条配对 */
    uint16_t img_center_x = width / 2;
    uint16_t img_center_y = height / 2;
    pair_blobs(blobs, blob_count, img_center_x, img_center_y, result);

    /* 计算并返回处理耗时 */
    uint32_t t_end = micros();
    return t_end - t_start;
}
