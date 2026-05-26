/**
 * @file camera_config.h
 * @brief OV2640 摄像头初始化配置
 *
 * 包含 XIAO ESP32S3 Sense 的 OV2640 引脚定义、初始化函数、
 * 手动曝光/增益控制及图像增强设置。
 * 手动曝光参数对标海康 CS016：曝光 300，增益 0。
 *
 * 硬件平台：XIAO ESP32S3 Sense
 * 依赖：config.h（CAMERA_WIDTH / CAMERA_HEIGHT）
 */

#ifndef CAMERA_CONFIG_H
#define CAMERA_CONFIG_H

#include <Arduino.h>
#include "esp_camera.h"
#include "config.h"

// ============================================================
// XIAO ESP32S3 Sense OV2640 引脚定义
// 参考 Seeed 官方原理图，所有 GPIO 编号与硬件一一对应
// ============================================================
#define PWDN_GPIO_NUM       -1      // 电源控制（未使用，接 -1）
#define RESET_GPIO_NUM      -1      // 复位引脚（未使用，接 -1）
#define XCLK_GPIO_NUM       10      // 主时钟输出
#define SIOD_GPIO_NUM       40      // SCCB 数据线（I2C SDA）
#define SIOC_GPIO_NUM       39      // SCCB 时钟线（I2C SCL）

// 数据引脚 D0-D7，对应 OV2640 并行输出
#define Y9_GPIO_NUM         48      // 数据位 D7
#define Y8_GPIO_NUM         11      // 数据位 D6
#define Y7_GPIO_NUM         12      // 数据位 D5
#define Y6_GPIO_NUM         14      // 数据位 D4
#define Y5_GPIO_NUM         16      // 数据位 D3
#define Y4_GPIO_NUM         18      // 数据位 D2
#define Y3_GPIO_NUM         17      // 数据位 D1
#define Y2_GPIO_NUM         15      // 数据位 D0

// 同步信号引脚
#define VSYNC_GPIO_NUM      38      // 垂直同步
#define HREF_GPIO_NUM       47      // 行参考（水平同步）
#define PCLK_GPIO_NUM       13      // 像素时钟

/**
 * 初始化 OV2640 摄像头
 *
 * 配置内容：
 *   - QVGA 320x240 分辨率，RGB565 像素格式
 *   - 20MHz 主时钟，双缓冲，CAMERA_GRAB_LATEST 模式
 *   - 关闭自动曝光/自动增益/自动白平衡
 *   - 手动曝光 300，增益 0（对标海康 CS016）
 *   - 亮度 +1，对比度 +2，饱和度 +1
 *
 * @return true  初始化成功
 * @return false 初始化失败
 */
bool camera_init() {
    camera_config_t config;

    // LEDC 通道配置（用于 XCLK 时钟输出）
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;

    // 数据引脚映射
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;

    // 控制引脚映射
    config.pin_xclk       = XCLK_GPIO_NUM;
    config.pin_pclk       = PCLK_GPIO_NUM;
    config.pin_vsync      = VSYNC_GPIO_NUM;
    config.pin_href       = HREF_GPIO_NUM;
    config.pin_sccb_sda   = SIOD_GPIO_NUM;
    config.pin_sccb_scl   = SIOC_GPIO_NUM;
    config.pin_pwdn       = PWDN_GPIO_NUM;
    config.pin_reset      = RESET_GPIO_NUM;

    // 时钟与格式配置
    config.xclk_freq_hz   = 20000000;          // 20MHz 主时钟
    config.pixel_format   = PIXFORMAT_RGB565;   // RGB565 像素格式
    config.frame_size     = FRAMESIZE_QVGA;     // 320x240 (QVGA)
    config.fb_count       = 2;                  // 双缓冲，减少丢帧
    config.fb_location    = CAMERA_FB_IN_PSRAM; // 帧缓冲存放在 PSRAM
    config.grab_mode      = CAMERA_GRAB_LATEST; // 始终获取最新帧

    // 初始化摄像头硬件
    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        Serial.printf("摄像头初始化失败: 0x%x\n", err);
        return false;
    }

    // 获取传感器句柄，用于后续参数配置
    sensor_t *s = esp_camera_sensor_get();
    if (s == NULL) {
        Serial.println("获取传感器句柄失败");
        return false;
    }

    // ----------------------------------------------------------
    // 关闭自动控制：曝光、增益、白平衡全部改为手动
    // ----------------------------------------------------------
    s->set_gain_ctrl(s, 0);         // 关闭自动增益控制 (AGC)
    s->set_exposure_ctrl(s, 0);     // 关闭自动曝光控制 (AEC)
    s->set_awb_gain(s, 0);          // 关闭自动白平衡增益
    s->set_whitebal(s, 0);          // 关闭自动白平衡 (AWB)

    // ----------------------------------------------------------
    // 手动曝光设置（对标海康 CS016）
    // ----------------------------------------------------------
    s->set_agc_gain(s, 0);          // 手动增益 = 0（最低噪声）
    s->set_aec_value(s, 300);       // 手动曝光值 = 300

    // ----------------------------------------------------------
    // 图像增强参数
    // ----------------------------------------------------------
    s->set_brightness(s, 1);        // 亮度 +1
    s->set_contrast(s, 2);          // 对比度 +2
    s->set_saturation(s, 1);        // 饱和度 +1

    // ----------------------------------------------------------
    // 图像处理开关
    // ----------------------------------------------------------
    s->set_hmirror(s, 0);           // 关闭水平镜像
    s->set_vflip(s, 0);             // 关闭垂直翻转
    s->set_dcw(s, 1);               // 开启降采样降噪
    s->set_bpc(s, 1);               // 开启坏点补偿
    s->set_wpc(s, 1);               // 开启白点补偿

    Serial.println("摄像头初始化成功");
    return true;
}

/**
 * 获取一帧图像
 *
 * 封装 esp_camera_fb_get()，返回帧缓冲区指针。
 * 调用者使用完毕后必须调用 camera_release() 释放。
 *
 * @return 指向帧缓冲区的指针，失败返回 NULL
 */
camera_fb_t* camera_capture() {
    return esp_camera_fb_get();
}

/**
 * 释放帧缓冲区
 *
 * 封装 esp_camera_fb_return()，将帧缓冲区归还给驱动。
 * 传入 NULL 时安全跳过，不会崩溃。
 *
 * @param fb 帧缓冲区指针（可为 NULL）
 */
void camera_release(camera_fb_t *fb) {
    if (fb != NULL) {
        esp_camera_fb_return(fb);
    }
}

#endif // CAMERA_CONFIG_H
