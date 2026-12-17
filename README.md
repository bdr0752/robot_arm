# robot_arm

STM32H723VGTx 机械臂固件。工程按 rmpp 的应用、公共库和板卡目录组织，保留 C11/C++11、Keil ARMCC5 和原有 CubeMX 外设配置。

| 路径 | 内容 |
| --- | --- |
| [app/robot_arm](app/robot_arm) | `board.cmake` 选择板卡，`app.c` 负责控制循环，`vofa.cpp` 负责调试通信 |
| [lib/bsp](lib/bsp) | UART、RS485、计时器、中断锁、RGB 和 WS2812 公共头文件 |
| [boards/stm32h723vgtx/bsp](boards/stm32h723vgtx/bsp) | 硬件实现、板级头文件及工具链入口 |
| [boards/stm32h723vgtx](boards/stm32h723vgtx) | CubeMX、HAL、CMSIS、启动文件、链接脚本、Keil 工程 |
| [lib/motor](lib/motor) | 飞特舵机总线、协议和运动封装 |
| [lib/robot](lib/robot) | 速度环、位置外环和重力补偿 |
| [lib/pid](lib/pid)、[lib/math](lib/math)、[lib/rgb](lib/rgb) | PID、数学工具和灯珠颜色缓存 |
| [tests](tests) | 主机测试及 HAL 替身 |

启动顺序为 `main.c` → `HAL_Init()` → `SystemClock_Config()` → `bsp_init()` → `App_Run()`。
机械臂应用会向 ID 1～4 发送关闭扭矩、设置 PWM 模式和清零 PWM 的命令，随后运行重力控制。上板前需确认机构、负载和停止方式。

## 构建

从根目录运行。旧工程第一次迁移时可用 CMake 3.24 及以上版本的 `cmake --fresh --preset Debug` 刷新缓存。

```powershell
cmake --preset Debug
cmake --build --preset Debug
cmake --preset Release
cmake --build --preset Release
./tests/run.ps1
```

固件位于 `build/<配置>/robot_arm.elf`。主机测试使用 MinGW GCC/G++。Keil 入口为 [robot_arm.uvprojx](boards/stm32h723vgtx/MDK-ARM/robot_arm.uvprojx)，外设配置为 [robot_arm.ioc](boards/stm32h723vgtx/robot_arm.ioc)。

根目录通过 `RMPP_APP` 选择应用，当前只提供 `robot_arm`。新增应用时在 `app/<名称>` 中提供 `board.cmake`、`CMakeLists.txt` 和 `app.h`，实现 `App_Run()`。Keil 的文件列表单独维护。公共库沿用原工程的 `PID.c`，未同时编译备用 `PID.cpp`。

CubeMX 重新生成后检查板级 CMake、链接脚本的 `.dma_buffer`、Keil 自定义分组和 `main.c` 用户区。详见 [BSP 使用说明](boards/stm32h723vgtx/bsp/README.md)。
