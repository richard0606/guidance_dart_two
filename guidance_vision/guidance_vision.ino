/**
 * @file guidance_vision.ino
 * @brief RM 装甲板检测系统 - 主文件（双核架构）
 *
 * 系统入口，负责初始化各模块并协调双核流水线：
 *   Core 0（Arduino loop）：摄像头帧采集 + UART 结果发送 + 调试输出
 *   Core 1（FreeRTOS task）：图像处理流水线（HSV 分割、形态学、连通域、配对）
 *
 * 数据流向：
 *   Core 0 采集帧 → 设置 frame_ready 标志 → Core 1 处理帧并写入 target_result
 *   → Core 0 读取 target_result 并通过 UART 发送给主控
 *
 * 使用互斥锁（mutex）保护共享的 target_result，避免竞态条件。
 *
 * 硬件平台：XIAO ESP32S3 Sense
 */

#include "config.h"
#include "camera_config.h"
#include "hsv_lut.h"
#include "image_process.h"
#include "uart_protocol.h"
#include "serial_debug.h"

// ============================================================
// 全局变量
// ============================================================

/** @brief Core 1 图像处理任务句柄，用于任务管理 */
TaskHandle_t process_task_handle = NULL;

/** @brief 帧就绪标志：Core 0 采集完帧后置 true，Core 1 处理完后置 false */
volatile bool frame_ready = false;

/** @brief 帧处理完成标志：Core 1 读取完帧缓冲后置 true，Core 0 释放帧后置 false */
volatile bool frame_processed = false;

/** @brief Core 1 任务健康标志：任务正常运行时为 true，初始化失败或异常时为 false */
volatile bool process_task_healthy = false;

/** @brief 当前帧缓冲区指针：Core 0 写入，Core 1 读取 */
volatile camera_fb_t *current_frame = NULL;

/** @brief 帧计数器：用于统计帧率 */
static uint32_t frame_count = 0;

/** @brief 帧率计时器：记录上次打印 FPS 的时间戳（毫秒） */
static uint32_t fps_timer = 0;

/** @brief 当前帧率值（帧/秒） */
static float current_fps = 0.0f;

/** @brief 共享目标检测结果：Core 1 写入，Core 0 读取 */
static target_data_t target_result = {0, 0, 0};

/** @brief 互斥锁：保护 target_result 的读写访问 */
static SemaphoreHandle_t result_mutex = NULL;

/**
 * @brief Core 1 图像处理任务
 *
 * 运行在 Core 1 上的 FreeRTOS 任务，负责图像处理流水线：
 *   1. 初始化图像处理模块（仅执行一次）
 *   2. 循环等待 Core 0 设置 frame_ready 标志
 *   3. 对当前帧执行图像处理
 *   4. 通过互斥锁安全地更新共享的 target_result
 *   5. 清除 frame_ready 标志，通知 Core 0 可以采集下一帧
 *
 * @param param FreeRTOS 任务参数（未使用）
 */
void process_task(void *param) {
    /* 初始化图像处理模块（分配缓冲区等），仅执行一次 */
    if (image_process_init() != 0) {
        Serial.println("[FATAL] 图像处理缓冲区分配失败，Core 1 停机");
        process_task_healthy = false;
        vTaskDelete(NULL);  /* 删除自身任务 */
        return;
    }
    process_task_healthy = true;

    while (true) {
        /* 等待 Core 0 通知有新帧可用 */
        if (frame_ready && current_frame != NULL) {
            /* 执行图像处理流水线：HSV 分割 → 形态学 → 连通域 → 配对 */
            target_data_t local_result;
            image_process(current_frame->buf, current_frame->width,
                          current_frame->height, &local_result);

            /* 帧缓冲已读取完毕，通知 Core 0 可以安全释放 */
            frame_processed = true;

            /* 通过互斥锁安全地将结果写入共享变量 */
            if (xSemaphoreTake(result_mutex, portMAX_DELAY) == pdTRUE) {
                target_result = local_result;
                xSemaphoreGive(result_mutex);
            }

            /* 处理完成，清除帧就绪标志 */
            frame_ready = false;
        }

        /* 让出 CPU 时间，避免忙等待导致看门狗超时 */
        vTaskDelay(1);
    }
}

/**
 * @brief Arduino 初始化函数
 *
 * 系统上电后执行一次，完成以下初始化步骤：
 *   1. 调试串口初始化
 *   2. 摄像头初始化（失败则停机）
 *   3. UART 通信初始化
 *   4. 创建互斥锁
 *   5. 创建 Core 1 图像处理任务
 */
void setup() {
    /* 步骤 1：初始化调试串口（USB Serial） */
    debug_init();

    /* 步骤 2：初始化摄像头，失败则进入死循环 */
    if (!camera_init()) {
        Serial.println("摄像头初始化失败，系统停机");
        while (true) {
            delay(1000);  /* 死循环等待复位 */
        }
    }

    /* 步骤 3：初始化 UART 串口（用于发送检测结果给主控） */
    uart_init();

    /* 步骤 4：创建互斥锁，保护 target_result 的读写 */
    result_mutex = xSemaphoreCreateMutex();
    if (result_mutex == NULL) {
        Serial.println("互斥锁创建失败，系统停机");
        while (true) {
            delay(1000);
        }
    }

    /* 步骤 5：创建 Core 1 图像处理任务 */
    xTaskCreatePinnedToCore(
        process_task,           /* 任务函数 */
        "ImageProcess",         /* 任务名称 */
        TASK_STACK_SIZE,        /* 栈大小（字节） */
        NULL,                   /* 任务参数 */
        1,                      /* 任务优先级 */
        &process_task_handle,   /* 任务句柄 */
        TASK_CORE_PROCESS       /* 绑定到 Core 1 */
    );

    /* 记录帧率计时起始点 */
    fps_timer = millis();

    Serial.println("系统初始化完成");
}

/**
 * @brief Arduino 主循环（运行在 Core 0）
 *
 * 每次循环执行以下步骤：
 *   1. 采集一帧图像
 *   2. 等待上一帧处理完成（防止帧缓冲被提前释放）
 *   3. 通知 Core 1 有新帧可用
 *   4. 尝试读取 Core 1 的处理结果（非阻塞）
 *   5. 如果有新结果，通过 UART 发送给主控并打印调试信息
 *   6. 统计帧率，每秒打印一次 FPS
 *   7. 释放帧缓冲区
 */
void loop() {
    /* 步骤 0：检查 Core 1 处理任务是否存活 */
    if (!process_task_healthy) {
        delay(1000);  /* 处理任务已死，降低循环频率避免日志刷屏 */
        return;
    }

    /* 步骤 1：采集一帧图像 */
    camera_fb_t *fb = camera_capture();
    if (fb == NULL) {
        /* 采集失败，短暂等待后重试 */
        delay(1);
        return;
    }

    /* 步骤 2：等待上一帧处理完成后再覆盖帧指针（防止 Core 1 还在读取时被覆盖） */
    while (!frame_processed && frame_ready) {
        delayMicroseconds(10);
    }

    /* 步骤 3：将帧指针传递给 Core 1 并设置帧就绪标志 */
    current_frame = fb;
    frame_processed = false;
    frame_ready = true;

    /* 步骤 4：尝试获取互斥锁（非阻塞），读取 Core 1 的处理结果 */
    target_data_t local_result;
    bool got_result = false;

    if (xSemaphoreTake(result_mutex, 0) == pdTRUE) {
        local_result = target_result;
        xSemaphoreGive(result_mutex);
        got_result = true;
    }

    /* 步骤 5：如果有新结果，发送并打印调试信息 */
    if (got_result) {
        uart_send_target(&local_result);
        debug_print_target(&local_result);
    }

    /* 步骤 6：帧率统计，每秒更新一次 */
    frame_count++;
    uint32_t now = millis();
    if (now - fps_timer >= 1000) {
        current_fps = (float)frame_count * 1000.0f / (float)(now - fps_timer);
        debug_print_fps(current_fps);
        frame_count = 0;
        fps_timer = now;
    }

    /* 步骤 7：释放帧缓冲区，归还给摄像头驱动 */
    camera_release(fb);
}
