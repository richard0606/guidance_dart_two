# CLAUDE.md

## 项目概述

RM 飞镖末段视觉制导系统 - 基于 XIAO ESP32S3 Sense 的装甲板灯条检测模块。

通过 HSV 颜色提取 + 连通域分析检测绿色 LED 灯条，输出目标坐标经 UART 发送给 STM32H743。

## 硬件平台

- **MCU**: XIAO ESP32S3 Sense (双核 Xtensa LX7, 240MHz)
- **摄像头**: OV2640, QVGA 320x240, RGB565, 100+ FPS
- **通信**: UART 115200 bps → STM32H743

## 文件结构

| 文件 | 职责 |
|------|------|
| `guidance_vision.ino` | 主文件，双核调度，Core0 采集+发送，Core1 处理 |
| `config.h` | 全局参数（HSV阈值、面积范围、UART配置等） |
| `camera_config.h` | OV2640 初始化，手动曝光/增益设置 |
| `hsv_lut.h` | RGB565→HSV 转换，绿色检测函数 |
| `image_process.h/.cpp` | 图像处理核心：HSV分割→形态学→连通域→灯条配对 |
| `uart_protocol.h/.cpp` | UART 帧打包+校验+发送 |
| `serial_debug.h/.cpp` | 串口调试输出（FPS、目标、耗时） |

## 双核架构

- **Core 0** (Arduino loop): 摄像头帧采集 + UART 发送 + 调试输出
- **Core 1** (FreeRTOS task): HSV 转换 + 连通域分析 + 灯条配对
- 帧同步: `frame_ready` / `frame_processed` 标志 + 互斥锁保护 `target_result`

## 关键参数

- **目标颜色**: 绿色 LED (HSV: H35-85, S80-255, V60-255)
- **检测距离**: 6-10 米
- **ROI**: 中心 240x200 区域
- **连通域筛选**: 面积 8-500px, 长宽比 1:2~1:12
- **灯条配对**: Y差<10px, X距 20-100px, 高度比<1.5

## UART 帧格式 (10字节)

```
[0xAA][0x55][X_L][X_H][Y_L][Y_H][DET][XOR][0x0D][0x0A]
```

## 编译

Arduino IDE → 选择 XIAO ESP32S3 开发板 → 编译上传

## 调试

USB 串口 115200 bps 查看: FPS、目标坐标、处理耗时、连通域数量
