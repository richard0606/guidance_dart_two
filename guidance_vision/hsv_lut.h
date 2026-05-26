/**
 * @file hsv_lut.h
 * @brief RGB565 -> HSV 颜色空间转换（纯整数运算）
 *
 * 本模块提供从 RGB565 像素格式到 HSV 颜色空间的转换函数，
 * 全部采用定点整数运算，避免浮点开销，适合 ESP32 嵌入式平台。
 *
 * HSV 遵循 OpenCV 约定：
 *   H（色相）: 0-179（实际角度 0-360 的一半）
 *   S（饱和度）: 0-255
 *   V（明度）: 0-255
 *
 * 绿色 LED 灯条的典型 HSV 范围：H:35-85, S:80-255, V:60-255
 *
 * 硬件平台：XIAO ESP32S3 Sense
 */

#ifndef HSV_LUT_H
#define HSV_LUT_H

#include <stdint.h>

// ============================================================
// RGB565 像素格式说明
// RGB565: 16 位，高 5 位为 R，中间 6 位为 G，低 5 位为 B
// 位分布: RRRRRGGGGGGBBBBB
// ============================================================

/**
 * @brief 从 RGB565 像素中提取 R/G/B 分量（8 位）
 *
 * 将 RGB565 的 5/6/5 位分量扩展为 8 位，通过左移低位补零实现。
 * 例如 R 的 5 位 11111 左移 3 位变为 11111000（248），接近 255。
 *
 * @param pixel  RGB565 格式的 16 位像素值
 * @param r      [out] 红色分量（0-255）
 * @param g      [out] 绿色分量（0-255）
 * @param b      [out] 蓝色分量（0-255）
 */
static inline void rgb565_to_rgb888(uint16_t pixel,
                                    uint8_t *r, uint8_t *g, uint8_t *b)
{
    /* 提取 R 分量：高 5 位，左移 3 位扩展到 8 位 */
    *r = (uint8_t)((pixel >> 11) << 3);
    /* 提取 G 分量：中间 6 位，左移 2 位扩展到 8 位 */
    *g = (uint8_t)(((pixel >> 5) & 0x3F) << 2);
    /* 提取 B 分量：低 5 位，左移 3 位扩展到 8 位 */
    *b = (uint8_t)((pixel & 0x1F) << 3);
}

/**
 * @brief RGB888 转 HSV（纯整数运算）
 *
 * 算法步骤：
 *   1. 计算 max = max(R,G,B) 和 min = min(R,G,B)
 *   2. V = max（明度取最大通道）
 *   3. 若 max == 0，则 S = 0, H = 0（黑色像素）
 *   4. S = (max - min) * 255 / max（饱和度）
 *   5. 若 delta == 0（灰度），H = 0
 *   6. 否则根据最大通道计算色相：
 *      - max == R: H = 60 * (G - B) / delta
 *      - max == G: H = 120 + 60 * (B - R) / delta
 *      - max == B: H = 240 + 60 * (R - G) / delta
 *      - 若 H < 0，则 H += 360
 *   7. 最终 H 除以 2 映射到 OpenCV 的 0-179 范围
 *
 * @param r    红色分量（0-255）
 * @param g    绿色分量（0-255）
 * @param b    蓝色分量（0-255）
 * @param h    [out] 色相（0-179）
 * @param s    [out] 饱和度（0-255）
 * @param v    [out] 明度（0-255）
 */
static inline void rgb888_to_hsv(uint8_t r, uint8_t g, uint8_t b,
                                 uint8_t *h, uint8_t *s, uint8_t *v)
{
    /* 找出 R/G/B 中的最大值和最小值 */
    uint8_t cmax = r;
    if (g > cmax) cmax = g;
    if (b > cmax) cmax = b;

    uint8_t cmin = r;
    if (g < cmin) cmin = g;
    if (b < cmin) cmin = b;

    /* delta = max - min，用于计算饱和度和色相 */
    uint8_t delta = (uint8_t)(cmax - cmin);

    /* 明度 V 直接取最大通道值 */
    *v = cmax;

    /* 黑色像素：max 为 0 时饱和度和色相均为 0 */
    if (cmax == 0) {
        *s = 0;
        *h = 0;
        return;
    }

    /* 饱和度 S = delta / max * 255，用整数乘法避免浮点 */
    *s = (uint8_t)((uint16_t)delta * 255 / cmax);

    /* 灰度像素：delta 为 0 时色相无意义，设为 0 */
    if (delta == 0) {
        *h = 0;
        return;
    }

    /*
     * 色相 H 的计算（整数版本）：
     * 根据哪个通道是最大值，选择不同的公式。
     * 原始公式使用浮点除法，这里用整数乘除替代。
     * 中间结果用 int16_t 防止溢出和负数截断。
     */
    int16_t hue;
    if (cmax == r) {
        /* R 最大：H = 60 * (G - B) / delta */
        hue = (int16_t)(60 * ((int16_t)g - (int16_t)b) / (int16_t)delta);
    } else if (cmax == g) {
        /* G 最大：H = 120 + 60 * (B - R) / delta */
        hue = (int16_t)(120 + 60 * ((int16_t)b - (int16_t)r) / (int16_t)delta);
    } else {
        /* B 最大：H = 240 + 60 * (R - G) / delta */
        hue = (int16_t)(240 + 60 * ((int16_t)r - (int16_t)g) / (int16_t)delta);
    }

    /* 保证色相非负（0-360 范围） */
    if (hue < 0) {
        hue += 360;
    }

    /* 除以 2 映射到 OpenCV 约定的 0-179 范围 */
    *h = (uint8_t)(hue / 2);
}

/**
 * @brief RGB565 直接转 HSV（一步到位，避免中间提取）
 *
 * 封装 rgb565_to_rgb888 和 rgb888_to_hsv 的组合调用，
 * 供上层模块直接使用。
 *
 * @param pixel  RGB565 格式的 16 位像素值
 * @param h      [out] 色相（0-179）
 * @param s      [out] 饱和度（0-255）
 * @param v      [out] 明度（0-255）
 */
static inline void rgb565_to_hsv(uint16_t pixel,
                                 uint8_t *h, uint8_t *s, uint8_t *v)
{
    uint8_t r, g, b;
    rgb565_to_rgb888(pixel, &r, &g, &b);
    rgb888_to_hsv(r, g, b, h, s, v);
}

/**
 * @brief 通过 HSV 值判断是否为绿色
 *
 * 绿色 LED 灯条的典型 HSV 范围：
 *   H: 35-85（绿色色相区间）
 *   S: 80-255（饱和度足够高，排除灰白色）
 *   V: 60-255（明度足够高，排除暗色）
 *
 * @param h  色相（0-179）
 * @param s  饱和度（0-255）
 * @param v  明度（0-255）
 * @return   1 表示是绿色，0 表示不是
 */
static inline int is_green_hsv(uint8_t h, uint8_t s, uint8_t v)
{
    return (h >= 35 && h <= 85 &&
            s >= 80 && s <= 255 &&
            v >= 60 && v <= 255);
}

/**
 * @brief 快速绿色检测（直接从 RGB565 判断，无需 HSV 转换）
 *
 * 利用绿色通道的特征进行预筛选：
 *   G > R + 20 且 G > B + 20 且 G > 60
 *
 * 该方法比完整 HSV 转换快得多，用于第一轮快速过滤，
 * 通过后再做精确的 HSV 判断。
 *
 * @param pixel  RGB565 格式的 16 位像素值
 * @return       1 表示可能是绿色，0 表示不是
 */
static inline int is_green_fast(uint16_t pixel)
{
    uint8_t r, g, b;
    rgb565_to_rgb888(pixel, &r, &g, &b);
    return (g > r + 20 && g > b + 20 && g > 60);
}

#endif /* HSV_LUT_H */
