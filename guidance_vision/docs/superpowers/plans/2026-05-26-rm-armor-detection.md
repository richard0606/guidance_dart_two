# RM 装甲板灯条检测系统实现计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在 XIAO ESP32S3 Sense 上实现绿色装甲板灯条检测系统，通过 HSV + 连通域分析输出 target_x/target_y，经 UART 发送给 STM32H743。

**Architecture:** 双核架构，Core0 负责摄像头帧采集和 UART 发送，Core1 负责 HSV 转换、连通域分析和目标坐标计算。使用 LUT 加速 HSV 转换，两次扫描法连通域标记，灯条配对输出目标中心。

**Tech Stack:** Arduino ESP32, OV2640, ESP-IDF (底层), UART, RGB565, HSV 色彩空间

---

## 文件结构

| 文件 | 职责 |
|------|------|
| `config.h` | 全局参数集中管理（HSV阈值、面积范围、UART配置等） |
| `camera_config.h` | OV2640 初始化配置，手动曝光/增益设置 |
| `hsv_lut.h` | 预计算 RGB565→HSV 查找表 |
| `image_process.h` | 图像处理函数声明 |
| `image_process.cpp` | HSV 转换 + 二值化 + 连通域 + 灯条配对 |
| `uart_protocol.h` | UART 协议定义 |
| `uart_protocol.cpp` | 帧打包 + 校验 + 发送 |
| `serial_debug.h` | 调试输出声明 |
| `serial_debug.cpp` | 帧率/检测结果/耗时输出 |
| `guidance_vision.ino` | Arduino 主文件，setup/loop，双核调度 |

---

### Task 1: 全局配置参数 (config.h)

**Files:**
- Create: `config.h`

- [ ] **Step 1: 创建 config.h**

定义所有可调参数，包括 HSV 阈值、连通域筛选、UART 配置、ROI 区域等。

```cpp
#ifndef CONFIG_H
#define CONFIG_H

// === 摄像头配置 ===
#define CAMERA_WIDTH        320
#define CAMERA_HEIGHT       240
#define CAMERA_FPS_TARGET   100

// === ROI 裁剪区域 (相对图像左上角) ===
#define ROI_X               40
#define ROI_Y               20
#define ROI_W               240
#define ROI_H               200

// === HSV 阈值 (绿色 LED 灯条) ===
#define HSV_H_MIN           35
#define HSV_H_MAX           85
#define HSV_S_MIN           80
#define HSV_S_MAX           255
#define HSV_V_MIN           60
#define HSV_V_MAX           255

// === 连通域筛选条件 ===
#define BLOB_AREA_MIN       8
#define BLOB_AREA_MAX       500
#define BLOB_WIDTH_MIN      2
#define BLOB_WIDTH_MAX      15
#define BLOB_HEIGHT_MIN     5
#define BLOB_HEIGHT_MAX     60
#define BLOB_ASPECT_MIN     2.0f    // 长宽比最小值 (高/宽)
#define BLOB_ASPECT_MAX     12.0f   // 长宽比最大值 (高/宽)

// === 灯条配对参数 ===
#define PAIR_Y_DIFF_MAX     10      // 两灯条中心Y差最大值(像素)
#define PAIR_X_DIST_MIN     20      // 两灯条水平距离最小值(像素)
#define PAIR_X_DIST_MAX     100     // 两灯条水平距离最大值(像素)
#define PAIR_HEIGHT_RATIO   1.5f    // 两灯条高度比最大值

// === UART 配置 ===
#define UART_BAUD           115200
#define UART_TX_PIN         43      // XIAO ESP32S3 TX 引脚
#define UART_RX_PIN         44      // XIAO ESP32S3 RX 引脚
#define UART_HEADER_1       0xAA
#define UART_HEADER_2       0x55
#define UART_FOOTER_1       0x0D
#define UART_FOOTER_2       0x0A
#define UART_FRAME_LEN      10

// === 形态学参数 ===
#define MORPH_KERNEL_SIZE   3

// === 调试配置 ===
#define DEBUG_SERIAL_BAUD   115200
#define DEBUG_PRINT_FPS     1       // 是否打印帧率
#define DEBUG_PRINT_TARGET  1       // 是否打印目标坐标
#define DEBUG_PRINT_TIME    1       // 是否打印处理耗时

// === 多线程 ===
#define TASK_CORE_CAPTURE   0       // 帧采集运行在 Core 0
#define TASK_CORE_PROCESS   1       // 图像处理运行在 Core 1
#define TASK_STACK_SIZE     8192

#endif // CONFIG_H
```

- [ ] **Step 2: 验证编译**

确认 `config.h` 语法正确，无遗漏定义。

---

### Task 2: 摄像头配置 (camera_config.h)

**Files:**
- Create: `camera_config.h`

- [ ] **Step 1: 创建 camera_config.h**

OV2640 初始化配置，包括引脚定义、像素格式、手动曝光设置。

```cpp
#ifndef CAMERA_CONFIG_H
#define CAMERA_CONFIG_H

#include <Arduino.h>
#include "esp_camera.h"
#include "config.h"

// === XIAO ESP32S3 Sense OV2640 引脚定义 ===
#define PWDN_GPIO_NUM       -1
#define RESET_GPIO_NUM      -1
#define XCLK_GPIO_NUM       10
#define SIOD_GPIO_NUM       40
#define SIOC_GPIO_NUM       39

#define Y9_GPIO_NUM         48
#define Y8_GPIO_NUM         11
#define Y7_GPIO_NUM         12
#define Y6_GPIO_NUM         14
#define Y5_GPIO_NUM         16
#define Y4_GPIO_NUM         18
#define Y3_GPIO_NUM         17
#define Y2_GPIO_NUM         15
#define VSYNC_GPIO_NUM      38
#define HREF_GPIO_NUM       47
#define PCLK_GPIO_NUM       13

/**
 * 初始化 OV2640 摄像头
 * 配置: QVGA 320x240, RGB565, 手动低曝光, 零增益
 * @return true 初始化成功, false 初始化失败
 */
bool camera_init() {
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.xclk_freq_hz = 20000000;        // 20MHz 时钟
    config.pixel_format = PIXFORMAT_RGB565; // RGB565 格式
    config.frame_size = FRAMESIZE_QVGA;     // 320x240
    config.fb_count = 2;                    // 双缓冲
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_LATEST;  // 获取最新帧

    // 初始化摄像头
    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        Serial.printf("摄像头初始化失败: 0x%x\n", err);
        return false;
    }

    // 获取传感器句柄，配置手动曝光
    sensor_t *s = esp_camera_sensor_get();
    if (s == NULL) {
        Serial.println("获取传感器句柄失败");
        return false;
    }

    // 关闭自动曝光
    s->set_gain_ctrl(s, 0);         // 关闭自动增益
    s->set_exposure_ctrl(s, 0);     // 关闭自动曝光
    s->set_awb_gain(s, 0);          // 关闭自动白平衡增益
    s->set_whitebal(s, 0);          // 关闭自动白平衡

    // 手动曝光设置 (对标海康CS016: 曝光300, 增益0)
    s->set_agc_gain(s, 0);          // 增益 = 0
    s->set_aec_value(s, 300);       // 曝光值 = 300

    // 图像增强
    s->set_brightness(s, 1);        // 亮度 +1
    s->set_contrast(s, 2);          // 对比度 +2
    s->set_saturation(s, 1);        // 饱和度 +1

    // 关闭不必要的处理
    s->set_hmirror(s, 0);           // 关闭水平镜像
    s->set_vflip(s, 0);             // 关闭垂直翻转
    s->set_dcw(s, 1);               // 开启降噪
    s->set_bpc(s, 1);               // 开启坏点补偿
    s->set_wpc(s, 1);               // 开启白点补偿

    Serial.println("摄像头初始化成功");
    return true;
}

/**
 * 获取一帧图像
 * @return 指向帧缓冲区的指针, 失败返回 NULL
 */
camera_fb_t* camera_capture() {
    return esp_camera_fb_get();
}

/**
 * 释放帧缓冲区
 * @param fb 帧缓冲区指针
 */
void camera_release(camera_fb_t *fb) {
    if (fb != NULL) {
        esp_camera_fb_return(fb);
    }
}

#endif // CAMERA_CONFIG_H
```

- [ ] **Step 2: 验证引脚定义**

确认 XIAO ESP32S3 Sense 的 OV2640 引脚映射与原理图一致。

---

### Task 3: HSV 查找表 (hsv_lut.h)

**Files:**
- Create: `hsv_lut.h`

- [ ] **Step 1: 创建 hsv_lut.h**

预计算 RGB565 → HSV 查找表，用定点整数避免浮点运算。

```cpp
#ifndef HSV_LUT_H
#define HSV_LUT_H

#include <Arduino.h>
#include "config.h"

// === 查找表尺寸 ===
#define LUT_R_BITS  5   // RGB565 红色 5 位
#define LUT_G_BITS  6   // RGB565 绿色 6 位
#define LUT_B_BITS  5   // RGB565 蓝色 5 位
#define LUT_R_SIZE  (1 << LUT_R_BITS)   // 32
#define LUT_G_SIZE  (1 << LUT_G_BITS)   // 64
#define LUT_B_SIZE  (1 << LUT_B_BITS)   // 32

// === HSV 输出范围 ===
// H: 0-179 (OpenCV 标准), S: 0-255, V: 0-255
#define H_MAX 180
#define S_MAX 255
#define V_MAX 255

/**
 * 从 RGB565 像素提取 R/G/B 分量 (各 8 位)
 * @param pixel RGB565 像素值
 * @param r 输出红色 (0-255)
 * @param g 输出绿色 (0-255)
 * @param b 输出蓝色 (0-255)
 */
static inline void rgb565_to_rgb888(uint16_t pixel, uint8_t &r, uint8_t &g, uint8_t &b) {
    r = (pixel >> 11) << 3;         // 5位 → 8位
    g = ((pixel >> 5) & 0x3F) << 2; // 6位 → 8位
    b = (pixel & 0x1F) << 3;        // 5位 → 8位
}

/**
 * RGB888 转 HSV (整数版本)
 * H: 0-179, S: 0-255, V: 0-255
 * @param r 红色 (0-255)
 * @param g 绿色 (0-255)
 * @param b 蓝色 (0-255)
 * @param h 输出色相
 * @param s 输出饱和度
 * @param v 输出明度
 */
static inline void rgb888_to_hsv(uint8_t r, uint8_t g, uint8_t b,
                                  uint8_t &h, uint8_t &s, uint8_t &v) {
    uint8_t cmax = max(r, max(g, b));
    uint8_t cmin = min(r, min(g, b));
    uint8_t diff = cmax - cmin;

    v = cmax;

    if (cmax == 0) {
        s = 0;
        h = 0;
        return;
    }

    s = (uint16_t)diff * 255 / cmax;

    if (diff == 0) {
        h = 0;
        return;
    }

    if (cmax == r) {
        h = (uint16_t)(g - b) * 60 / diff;
    } else if (cmax == g) {
        h = 120 + (uint16_t)(b - r) * 60 / diff;
    } else {
        h = 240 + (uint16_t)(r - g) * 60 / diff;
    }

    // 转换到 0-179 范围 (OpenCV 标准)
    h = h / 2;
}

/**
 * RGB565 直接转 HSV
 * @param pixel RGB565 像素值
 * @param h 输出色相 (0-179)
 * @param s 输出饱和度 (0-255)
 * @param v 输出明度 (0-255)
 */
static inline void rgb565_to_hsv(uint16_t pixel,
                                  uint8_t &h, uint8_t &s, uint8_t &v) {
    uint8_t r, g, b;
    rgb565_to_rgb888(pixel, r, g, b);
    rgb888_to_hsv(r, g, b, h, s, v);
}

/**
 * 判断像素是否在绿色 HSV 范围内
 * @param h 色相 (0-179)
 * @param s 饱和度 (0-255)
 * @param v 明度 (0-255)
 * @return true 在范围内, false 不在范围内
 */
static inline bool is_green_hsv(uint8_t h, uint8_t s, uint8_t v) {
    return (h >= HSV_H_MIN && h <= HSV_H_MAX &&
            s >= HSV_S_MIN && s <= HSV_S_MAX &&
            v >= HSV_V_MIN && v <= HSV_V_MAX);
}

/**
 * 快速绿色检测 (直接从 RGB565 判断，用于快速预筛)
 * 绿色分量必须显著高于红蓝分量
 * @param pixel RGB565 像素值
 * @return true 可能是绿色, false 不是绿色
 */
static inline bool is_green_fast(uint16_t pixel) {
    uint8_t r, g, b;
    rgb565_to_rgb888(pixel, r, g, b);
    return (g > r + 20 && g > b + 20 && g > 60);
}

#endif // HSV_LUT_H
```

- [ ] **Step 2: 验证 HSV 转换逻辑**

用已知颜色值验证转换正确性：纯绿 (0,255,0) → H≈60, S=255, V=255。

---

### Task 4: UART 通信协议 (uart_protocol.h + uart_protocol.cpp)

**Files:**
- Create: `uart_protocol.h`
- Create: `uart_protocol.cpp`

- [ ] **Step 1: 创建 uart_protocol.h**

```cpp
#ifndef UART_PROTOCOL_H
#define UART_PROTOCOL_H

#include <Arduino.h>
#include "config.h"

/**
 * 目标数据结构
 */
typedef struct {
    int16_t target_x;   // 目标中心X偏移 (相对图像中心)
    int16_t target_y;   // 目标中心Y偏移 (相对图像中心)
    uint8_t detected;   // 0=未检测, 1=已检测
} target_data_t;

/**
 * 初始化 UART 通信
 */
void uart_init();

/**
 * 发送目标数据帧
 * @param data 目标数据
 */
void uart_send_target(const target_data_t *data);

/**
 * 计算异或校验和
 * @param data 数据指针
 * @param len 数据长度
 * @return 校验和
 */
uint8_t uart_checksum(const uint8_t *data, uint8_t len);

#endif // UART_PROTOCOL_H
```

- [ ] **Step 2: 创建 uart_protocol.cpp**

```cpp
#include "uart_protocol.h"

// 使用 Serial1 作为 UART 发送
#define UART_SERIAL Serial1

void uart_init() {
    UART_SERIAL.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
    Serial.println("UART 初始化完成");
}

uint8_t uart_checksum(const uint8_t *data, uint8_t len) {
    uint8_t sum = 0;
    for (uint8_t i = 0; i < len; i++) {
        sum ^= data[i];
    }
    return sum;
}

void uart_send_target(const target_data_t *data) {
    uint8_t frame[UART_FRAME_LEN];

    // 帧头
    frame[0] = UART_HEADER_1;
    frame[1] = UART_HEADER_2;

    // target_x (小端序)
    frame[2] = (uint8_t)(data->target_x & 0xFF);
    frame[3] = (uint8_t)((data->target_x >> 8) & 0xFF);

    // target_y (小端序)
    frame[4] = (uint8_t)(data->target_y & 0xFF);
    frame[5] = (uint8_t)((data->target_y >> 8) & 0xFF);

    // 检测标志
    frame[6] = data->detected;

    // 校验和 (字节2-6的异或)
    frame[7] = uart_checksum(&frame[2], 5);

    // 帧尾
    frame[8] = UART_FOOTER_1;
    frame[9] = UART_FOOTER_2;

    // 发送
    UART_SERIAL.write(frame, UART_FRAME_LEN);
}
```

- [ ] **Step 3: 验证帧格式**

确认 10 字节帧结构正确，校验和计算范围覆盖字节 2-6。

---

### Task 5: 串口调试 (serial_debug.h + serial_debug.cpp)

**Files:**
- Create: `serial_debug.h`
- Create: `serial_debug.cpp`

- [ ] **Step 1: 创建 serial_debug.h**

```cpp
#ifndef SERIAL_DEBUG_H
#define SERIAL_DEBUG_H

#include <Arduino.h>
#include "config.h"
#include "uart_protocol.h"

/**
 * 初始化调试串口
 */
void debug_init();

/**
 * 打印帧率信息
 * @param fps 当前帧率
 */
void debug_print_fps(float fps);

/**
 * 打印目标检测结果
 * @param data 目标数据
 */
void debug_print_target(const target_data_t *data);

/**
 * 打印处理耗时
 * @param hsv_us HSV转换耗时(微秒)
 * @param blob_us 连通域耗时(微秒)
 * @param total_us 总耗时(微秒)
 */
void debug_print_timing(uint32_t hsv_us, uint32_t blob_us, uint32_t total_us);

/**
 * 打印连通域信息
 * @param count 检测到的连通域数量
 */
void debug_print_blob_count(uint8_t count);

#endif // SERIAL_DEBUG_H
```

- [ ] **Step 2: 创建 serial_debug.cpp**

```cpp
#include "serial_debug.h"

void debug_init() {
    Serial.begin(DEBUG_SERIAL_BAUD);
    delay(100);
    Serial.println("=== RM 装甲板灯条检测系统 ===");
    Serial.printf("分辨率: %dx%d\n", CAMERA_WIDTH, CAMERA_HEIGHT);
    Serial.printf("HSV阈值: H[%d-%d] S[%d-%d] V[%d-%d]\n",
                  HSV_H_MIN, HSV_H_MAX, HSV_S_MIN, HSV_S_MAX, HSV_V_MIN, HSV_V_MAX);
    Serial.printf("UART波特率: %d\n", UART_BAUD);
    Serial.println("=============================");
}

void debug_print_fps(float fps) {
    if (DEBUG_PRINT_FPS) {
        Serial.printf("FPS: %.1f\n", fps);
    }
}

void debug_print_target(const target_data_t *data) {
    if (DEBUG_PRINT_TARGET) {
        if (data->detected) {
            Serial.printf("目标: X=%d Y=%d\n", data->target_x, data->target_y);
        } else {
            Serial.println("目标: 未检测到");
        }
    }
}

void debug_print_timing(uint32_t hsv_us, uint32_t blob_us, uint32_t total_us) {
    if (DEBUG_PRINT_TIME) {
        Serial.printf("耗时: HSV=%dus 连通域=%dus 总计=%dus\n",
                      hsv_us, blob_us, total_us);
    }
}

void debug_print_blob_count(uint8_t count) {
    Serial.printf("连通域数量: %d\n", count);
}
```

- [ ] **Step 3: 验证调试输出格式**

确认输出格式清晰，便于实时监控。

---

### Task 6: 图像处理核心 (image_process.h + image_process.cpp)

**Files:**
- Create: `image_process.h`
- Create: `image_process.cpp`

- [ ] **Step 1: 创建 image_process.h**

```cpp
#ifndef IMAGE_PROCESS_H
#define IMAGE_PROCESS_H

#include <Arduino.h>
#include "config.h"
#include "uart_protocol.h"

// === 连通域结构体 ===
typedef struct {
    uint16_t x_min;     // 边界框左上角X
    uint16_t y_min;     // 边界框左上角Y
    uint16_t x_max;     // 边界框右下角X
    uint16_t y_max;     // 边界框右下角Y
    uint16_t area;      // 像素面积
    uint16_t cx;        // 重心X
    uint16_t cy;        // 重心Y
    uint16_t width;     // 宽度
    uint16_t height;    // 高度
} blob_t;

// === 最大连通域数量 ===
#define MAX_BLOBS       32

// === 最大标签数 ===
#define MAX_LABELS      64

/**
 * 图像处理主函数
 * 执行完整流水线: RGB565 → HSV → 二值化 → 连通域 → 灯条配对
 * @param frame RGB565 帧数据
 * @param width 帧宽度
 * @param height 帧高度
 * @param result 输出目标数据
 * @return 处理耗时(微秒)
 */
uint32_t image_process(const uint8_t *frame, uint16_t width, uint16_t height,
                       target_data_t *result);

/**
 * HSV 转换 + 二值化
 * @param frame RGB565 帧数据
 * @param width 帧宽度
 * @param height 帧高度
 * @param binary 输出二值化图像 (每字节一个像素, 0或255)
 */
void hsv_threshold(const uint8_t *frame, uint16_t width, uint16_t height,
                   uint8_t *binary);

/**
 * 形态学开运算 (3x3 腐蚀 + 膨胀)
 * @param binary 二值化图像 (原地修改)
 * @param width 图像宽度
 * @param height 图像高度
 */
void morph_open(uint8_t *binary, uint16_t width, uint16_t height);

/**
 * 连通域标记 (两次扫描法, 8连通)
 * @param binary 二值化图像
 * @param width 图像宽度
 * @param height 图像高度
 * @param blobs 输出连通域数组
 * @param max_blobs 最大连通域数量
 * @return 检测到的连通域数量
 */
uint8_t find_blobs(const uint8_t *binary, uint16_t width, uint16_t height,
                   blob_t *blobs, uint8_t max_blobs);

/**
 * 灯条配对 + 中心点计算
 * @param blobs 连通域数组
 * @param blob_count 连通域数量
 * @param img_center_x 图像中心X
 * @param img_center_y 图像中心Y
 * @param result 输出目标数据
 * @return true 配对成功, false 未找到有效配对
 */
bool pair_blobs(const blob_t *blobs, uint8_t blob_count,
                uint16_t img_center_x, uint16_t img_center_y,
                target_data_t *result);

#endif // IMAGE_PROCESS_H
```

- [ ] **Step 2: 创建 image_process.cpp**

```cpp
#include "image_process.h"
#include "hsv_lut.h"

// === 临时缓冲区 (Core 1 使用) ===
static uint8_t *binary_buf = NULL;      // 二值化缓冲区
static uint8_t *morph_buf = NULL;       // 形态学缓冲区
static uint16_t *label_buf = NULL;      // 标签缓冲区

/**
 * 初始化图像处理缓冲区 (在 Core 1 启动前调用)
 */
void image_process_init() {
    // ROI 区域大小
    uint32_t roi_size = ROI_W * ROI_H;

    binary_buf = (uint8_t *)malloc(roi_size);
    morph_buf = (uint8_t *)malloc(roi_size);
    label_buf = (uint16_t *)malloc(roi_size * sizeof(uint16_t));

    if (!binary_buf || !morph_buf || !label_buf) {
        Serial.println("图像处理缓冲区分配失败!");
    } else {
        Serial.printf("图像处理缓冲区已分配: %d bytes\n",
                      roi_size * 2 + roi_size * 2);
    }
}

void hsv_threshold(const uint8_t *frame, uint16_t width, uint16_t height,
                   uint8_t *binary) {
    // 计算 ROI 区域在原始帧中的起始偏移
    uint16_t roi_x = ROI_X;
    uint16_t roi_y = ROI_Y;
    uint16_t roi_w = ROI_W;
    uint16_t roi_h = ROI_H;

    // 边界检查
    if (roi_x + roi_w > width) roi_w = width - roi_x;
    if (roi_y + roi_h > height) roi_h = height - roi_y;

    for (uint16_t y = 0; y < roi_h; y++) {
        uint32_t src_offset = ((roi_y + y) * width + roi_x) * 2; // RGB565 每像素2字节
        uint32_t dst_offset = y * roi_w;

        for (uint16_t x = 0; x < roi_w; x++) {
            // 读取 RGB565 像素 (小端序)
            uint16_t pixel = frame[src_offset] | (frame[src_offset + 1] << 8);

            // RGB565 → HSV
            uint8_t h, s, v;
            rgb565_to_hsv(pixel, h, s, v);

            // 判断是否在绿色范围内
            binary[dst_offset + x] = is_green_hsv(h, s, v) ? 255 : 0;

            src_offset += 2;
        }
    }
}

void morph_open(uint8_t *binary, uint16_t width, uint16_t height) {
    // 腐蚀: 3x3 核，所有邻居必须为白色
    memset(morph_buf, 0, width * height);

    for (uint16_t y = 1; y < height - 1; y++) {
        for (uint16_t x = 1; x < width - 1; x++) {
            if (binary[y * width + x] == 0) continue;

            bool erode = true;
            for (int8_t dy = -1; dy <= 1 && erode; dy++) {
                for (int8_t dx = -1; dx <= 1 && erode; dx++) {
                    if (binary[(y + dy) * width + (x + dx)] == 0) {
                        erode = false;
                    }
                }
            }
            morph_buf[y * width + x] = erode ? 255 : 0;
        }
    }

    // 膨胀: 3x3 核，任一邻居为白色则膨胀
    memset(binary, 0, width * height);

    for (uint16_t y = 1; y < height - 1; y++) {
        for (uint16_t x = 1; x < width - 1; x++) {
            if (morph_buf[y * width + x] == 0) continue;

            for (int8_t dy = -1; dy <= 1; dy++) {
                for (int8_t dx = -1; dx <= 1; dx++) {
                    binary[(y + dy) * width + (x + dx)] = 255;
                }
            }
        }
    }
}

// === Union-Find 辅助函数 ===
static uint16_t uf_parent[MAX_LABELS];
static uint16_t uf_rank[MAX_LABELS];

static void uf_init() {
    for (uint16_t i = 0; i < MAX_LABELS; i++) {
        uf_parent[i] = i;
        uf_rank[i] = 0;
    }
}

static uint16_t uf_find(uint16_t x) {
    while (uf_parent[x] != x) {
        uf_parent[x] = uf_parent[uf_parent[x]]; // 路径压缩
        x = uf_parent[x];
    }
    return x;
}

static void uf_union(uint16_t x, uint16_t y) {
    uint16_t rx = uf_find(x);
    uint16_t ry = uf_find(y);
    if (rx == ry) return;

    if (uf_rank[rx] < uf_rank[ry]) {
        uf_parent[rx] = ry;
    } else if (uf_rank[rx] > uf_rank[ry]) {
        uf_parent[ry] = rx;
    } else {
        uf_parent[ry] = rx;
        uf_rank[rx]++;
    }
}

uint8_t find_blobs(const uint8_t *binary, uint16_t width, uint16_t height,
                   blob_t *blobs, uint8_t max_blobs) {
    memset(label_buf, 0, width * height * sizeof(uint16_t));
    uf_init();

    uint16_t next_label = 1;

    // === 第一遍扫描: 分配标签 + 合并等价 ===
    for (uint16_t y = 0; y < height; y++) {
        for (uint16_t x = 0; x < width; x++) {
            if (binary[y * width + x] == 0) continue;

            // 收集邻居标签 (8连通，只检查左上、上、右上、左)
            uint16_t neighbors[4];
            uint8_t n_count = 0;

            // 左
            if (x > 0 && label_buf[y * width + (x - 1)] > 0) {
                neighbors[n_count++] = label_buf[y * width + (x - 1)];
            }
            // 左上
            if (x > 0 && y > 0 && label_buf[(y - 1) * width + (x - 1)] > 0) {
                neighbors[n_count++] = label_buf[(y - 1) * width + (x - 1)];
            }
            // 上
            if (y > 0 && label_buf[(y - 1) * width + x] > 0) {
                neighbors[n_count++] = label_buf[(y - 1) * width + x];
            }
            // 右上
            if (x < width - 1 && y > 0 && label_buf[(y - 1) * width + (x + 1)] > 0) {
                neighbors[n_count++] = label_buf[(y - 1) * width + (x + 1)];
            }

            if (n_count == 0) {
                // 新标签
                if (next_label < MAX_LABELS) {
                    label_buf[y * width + x] = next_label++;
                }
            } else {
                // 使用最小邻居标签
                uint16_t min_label = neighbors[0];
                for (uint8_t i = 1; i < n_count; i++) {
                    if (neighbors[i] < min_label) {
                        min_label = neighbors[i];
                    }
                }
                label_buf[y * width + x] = min_label;

                // 合并所有邻居
                for (uint8_t i = 0; i < n_count; i++) {
                    uf_union(min_label, neighbors[i]);
                }
            }
        }
    }

    // === 第二遍扫描: 统计连通域属性 ===
    // 临时统计数组
    typedef struct {
        uint32_t sum_x;
        uint32_t sum_y;
        uint16_t x_min, y_min, x_max, y_max;
        uint16_t area;
        bool valid;
} blob_stat_t;

    static blob_stat_t stats[MAX_LABELS];

    for (uint16_t i = 0; i < MAX_LABELS; i++) {
        stats[i].valid = false;
        stats[i].area = 0;
        stats[i].sum_x = 0;
        stats[i].sum_y = 0;
        stats[i].x_min = 0xFFFF;
        stats[i].y_min = 0xFFFF;
        stats[i].x_max = 0;
        stats[i].y_max = 0;
    }

    for (uint16_t y = 0; y < height; y++) {
        for (uint16_t x = 0; x < width; x++) {
            uint16_t lbl = label_buf[y * width + x];
            if (lbl == 0) continue;

            uint16_t root = uf_find(lbl);
            if (root >= MAX_LABELS) continue;

            stats[root].valid = true;
            stats[root].area++;
            stats[root].sum_x += x;
            stats[root].sum_y += y;
            if (x < stats[root].x_min) stats[root].x_min = x;
            if (y < stats[root].y_min) stats[root].y_min = y;
            if (x > stats[root].x_max) stats[root].x_max = x;
            if (y > stats[root].y_max) stats[root].y_max = y;
        }
    }

    // 筛选有效连通域
    uint8_t blob_count = 0;
    for (uint16_t i = 1; i < MAX_LABELS && blob_count < max_blobs; i++) {
        if (!stats[i].valid) continue;

        uint16_t w = stats[i].x_max - stats[i].x_min + 1;
        uint16_t h = stats[i].y_max - stats[i].y_min + 1;
        float aspect = (w > 0) ? (float)h / (float)w : 0;

        // 面积筛选
        if (stats[i].area < BLOB_AREA_MIN || stats[i].area > BLOB_AREA_MAX) continue;
        // 宽度筛选
        if (w < BLOB_WIDTH_MIN || w > BLOB_WIDTH_MAX) continue;
        // 高度筛选
        if (h < BLOB_HEIGHT_MIN || h > BLOB_HEIGHT_MAX) continue;
        // 长宽比筛选 (灯条为竖直长条)
        if (aspect < BLOB_ASPECT_MIN || aspect > BLOB_ASPECT_MAX) continue;

        blobs[blob_count].x_min = stats[i].x_min;
        blobs[blob_count].y_min = stats[i].y_min;
        blobs[blob_count].x_max = stats[i].x_max;
        blobs[blob_count].y_max = stats[i].y_max;
        blobs[blob_count].area = stats[i].area;
        blobs[blob_count].width = w;
        blobs[blob_count].height = h;
        blobs[blob_count].cx = stats[i].sum_x / stats[i].area;
        blobs[blob_count].cy = stats[i].sum_y / stats[i].area;
        blob_count++;
    }

    return blob_count;
}

bool pair_blobs(const blob_t *blobs, uint8_t blob_count,
                uint16_t img_center_x, uint16_t img_center_y,
                target_data_t *result) {
    if (blob_count < 2) return false;

    int16_t best_cx = 0, best_cy = 0;
    uint16_t best_dist = 0xFFFF;
    bool found = false;

    // 遍历所有可能的灯条对
    for (uint8_t i = 0; i < blob_count - 1; i++) {
        for (uint8_t j = i + 1; j < blob_count; j++) {
            const blob_t *a = &blobs[i];
            const blob_t *b = &blobs[j];

            // Y 坐标差检查
            uint16_t y_diff = (a->cy > b->cy) ? (a->cy - b->cy) : (b->cy - a->cy);
            if (y_diff > PAIR_Y_DIFF_MAX) continue;

            // 水平距离检查
            uint16_t x_dist = (a->cx > b->cx) ? (a->cx - b->cx) : (b->cx - a->cx);
            if (x_dist < PAIR_X_DIST_MIN || x_dist > PAIR_X_DIST_MAX) continue;

            // 高度比检查
            float h_ratio = (a->height > b->height) ?
                           (float)a->height / (float)b->height :
                           (float)b->height / (float)a->height;
            if (h_ratio > PAIR_HEIGHT_RATIO) continue;

            // 计算配对中心点 (相对图像中心的偏移)
            int16_t cx = (int16_t)((a->cx + b->cx) / 2) - (int16_t)img_center_x;
            int16_t cy = (int16_t)((a->cy + b->cy) / 2) - (int16_t)img_center_y;

            // 选择距离图像中心最近的配对
            uint16_t dist = abs(cx) + abs(cy);
            if (dist < best_dist) {
                best_dist = dist;
                best_cx = cx;
                best_cy = cy;
                found = true;
            }
        }
    }

    if (found) {
        result->target_x = best_cx;
        result->target_y = best_cy;
        result->detected = 1;
    }

    return found;
}

uint32_t image_process(const uint8_t *frame, uint16_t width, uint16_t height,
                       target_data_t *result) {
    uint32_t start_us = micros();

    result->target_x = 0;
    result->target_y = 0;
    result->detected = 0;

    // 步骤1: HSV 转换 + 二值化
    uint32_t t1 = micros();
    hsv_threshold(frame, width, height, binary_buf);
    uint32_t t2 = micros();

    // 步骤2: 形态学开运算
    morph_open(binary_buf, ROI_W, ROI_H);
    uint32_t t3 = micros();

    // 步骤3: 连通域标记
    blob_t blobs[MAX_BLOBS];
    uint8_t blob_count = find_blobs(binary_buf, ROI_W, ROI_H, blobs, MAX_BLOBS);
    uint32_t t4 = micros();

    // 步骤4: 灯条配对
    if (blob_count >= 2) {
        uint16_t cx = ROI_W / 2;
        uint16_t cy = ROI_H / 2;
        pair_blobs(blobs, blob_count, cx, cy, result);
    }

    uint32_t total_us = micros() - start_us;

    // 调试输出耗时
    #if DEBUG_PRINT_TIME
    Serial.printf("耗时: HSV=%dus 形态学=%dus 连通域=%dus 总计=%dus\n",
                  t2 - t1, t3 - t2, t4 - t3, total_us);
    #endif

    return total_us;
}
```

- [ ] **Step 3: 验证连通域算法逻辑**

确认两次扫描法的标签分配和 Union-Find 合并正确。

- [ ] **Step 4: 验证灯条配对规则**

确认 Y 差、X 距离、高度比约束正确实现。

---

### Task 7: Arduino 主文件 (guidance_vision.ino)

**Files:**
- Create: `guidance_vision.ino`

- [ ] **Step 1: 创建 guidance_vision.ino**

```cpp
#include "config.h"
#include "camera_config.h"
#include "hsv_lut.h"
#include "image_process.h"
#include "uart_protocol.h"
#include "serial_debug.h"

// === Core 1 处理任务句柄 ===
TaskHandle_t process_task_handle = NULL;

// === 帧同步标志 ===
volatile bool frame_ready = false;
volatile camera_fb_t *current_frame = NULL;

// === 帧率统计 ===
static uint32_t frame_count = 0;
static uint32_t fps_timer = 0;
static float current_fps = 0;

// === 目标数据 (Core 1 写入, Core 0 读取) ===
static target_data_t target_result;
static SemaphoreHandle_t result_mutex = NULL;

/**
 * Core 1 图像处理任务
 * 持续运行，等待新帧，处理并输出目标坐标
 */
void process_task(void *param) {
    image_process_init();

    while (true) {
        // 等待新帧
        if (frame_ready && current_frame != NULL) {
            // 处理图像
            target_data_t local_result;
            uint32_t process_time = image_process(
                current_frame->buf,
                current_frame->width,
                current_frame->height,
                &local_result
            );

            // 更新结果 (带互斥锁)
            if (xSemaphoreTake(result_mutex, portMAX_DELAY) == pdTRUE) {
                target_result = local_result;
                xSemaphoreGive(result_mutex);
            }

            frame_ready = false;

            // 打印处理耗时
            debug_print_timing(0, 0, process_time);
        }

        // 短暂延时避免空转
        vTaskDelay(1);
    }
}

/**
 * Arduino 初始化
 */
void setup() {
    // 初始化调试串口
    debug_init();

    // 初始化摄像头
    if (!camera_init()) {
        Serial.println("摄像头初始化失败，系统停止");
        while (1) delay(1000);
    }

    // 初始化 UART
    uart_init();

    // 创建互斥锁
    result_mutex = xSemaphoreCreateMutex();

    // 在 Core 1 启动图像处理任务
    xTaskCreatePinnedToCore(
        process_task,       // 任务函数
        "ImageProcess",     // 任务名称
        TASK_STACK_SIZE,    // 栈大小
        NULL,               // 参数
        1,                  // 优先级
        &process_task_handle,
        TASK_CORE_PROCESS   // 运行在 Core 1
    );

    Serial.println("系统初始化完成，开始运行");
    fps_timer = millis();
}

/**
 * Arduino 主循环 (Core 0)
 * 负责帧采集 + UART 发送
 */
void loop() {
    // 采集一帧
    camera_fb_t *fb = camera_capture();
    if (fb == NULL) {
        delay(1);
        return;
    }

    // 传递给 Core 1 处理
    current_frame = fb;
    frame_ready = true;

    // 读取处理结果并发送 UART
    target_data_t send_data;
    if (xSemaphoreTake(result_mutex, 0) == pdTRUE) {
        send_data = target_result;
        xSemaphoreGive(result_mutex);

        // 发送 UART 帧
        uart_send_target(&send_data);

        // 调试输出
        debug_print_target(&send_data);
    }

    // 帧率统计
    frame_count++;
    if (millis() - fps_timer >= 1000) {
        current_fps = (float)frame_count * 1000.0f / (millis() - fps_timer);
        debug_print_fps(current_fps);
        frame_count = 0;
        fps_timer = millis();
    }

    // 释放帧缓冲
    camera_release(fb);
}
```

- [ ] **Step 2: 验证双核同步**

确认互斥锁保护 target_result，帧标志 frame_ready 正确同步。

- [ ] **Step 3: 完整编译检查**

在 Arduino IDE 中选择 XIAO ESP32S3 开发板，编译确认无错误。

---

## 实现顺序

1. **Task 1**: config.h - 所有参数集中定义
2. **Task 2**: camera_config.h - 摄像头初始化
3. **Task 3**: hsv_lut.h - HSV 颜色转换
4. **Task 4**: uart_protocol - UART 通信
5. **Task 5**: serial_debug - 调试输出
6. **Task 6**: image_process - 图像处理核心（最复杂）
7. **Task 7**: guidance_vision.ino - 主文件，集成所有模块

## 验证方法

由于是嵌入式项目，无法在 PC 上直接运行测试。验证方法：

1. **编译验证**: Arduino IDE 编译无错误/警告
2. **串口监控**: 通过 USB 串口查看 FPS、检测结果、耗时
3. **实际测试**: 对准绿色 LED 灯条，观察 target_x/target_y 输出
4. **UART 抓包**: 逻辑分析仪验证帧格式和校验和

## 性能目标

| 指标 | 目标值 |
|------|--------|
| 帧率 | 100+ FPS |
| 处理延迟 | < 5ms/帧 |
| HSV 转换 | < 2ms |
| 连通域分析 | < 2ms |
| UART 发送 | < 1ms |
| 总延迟 | < 10ms (采集+处理+发送) |
