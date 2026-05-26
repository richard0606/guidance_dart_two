所有模块已完成。项目包含 10 个源文件：

文件	功能
config.h	全局参数（42个可调参数）
camera_config.h	OV2640 初始化，手动曝光300/增益0
hsv_lut.h	RGB565→HSV 转换，绿色检测
uart_protocol.h + .cpp	UART 10字节帧协议
serial_debug.h + .cpp	串口调试输出
image_process.h + .cpp	核心处理：HSV→形态学→连通域→配对
guidance_vision.ino	主文件，双核调度
关键特性:

双核并行：Core0 采集+发送，Core1 处理
帧缓冲安全同步（frame_ready + frame_processed 标志）
整数运算 HSV 转换（无浮点）
Union-Find 连通域标记
ROI 裁剪减少 25% 计算量
灯条配对输出 target_x/target_y
下一步: 在 Arduino IDE 中选择 XIAO ESP32S3 开发板编译上传，通过 USB 串口监控调试输出。

## 可能会需要编译c文件