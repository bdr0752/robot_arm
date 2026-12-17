# STM32H723VGTx BSP

公共接口位于 `lib/bsp`，本目录保存对应实现。板级入口为 `include/board/bsp.h`。时钟初始化后调用一次 `bsp_init()`，依次初始化 GPIO、DMA、USART3、USART1、计时器、WS2812、RS485 和串口接收。

沿用 rmpp-master 的 `lib/bsp` 和 `boards/mc02/bsp` 结构。Timer、IrqLock 和 Rgb 参考对应源码，调整了 ARMCC5 兼容写法。Timer 通过 `HAL_IncTick` 扩展 DWT 周期计数，保留 HAL 毫秒计数。板级 DWT 短延时供 WS2812 使用。UART 按本板通道配置实现，不使用动态分配。

```cpp
#include "bsp/uart.hpp"
#include "bsp/rs485.hpp"
#include "bsp/timer.hpp"
#include "bsp/rgb.hpp"

void Receive(const uint8_t *data, uint16_t size);

// 仅在未使用 VOFA 时替换 USART1 回调。
Uart(1).set_rx_callback(Receive);
bool started = Uart(1).send(data, size);
// USART3 发送须经过 BSP::RS485::Transmit(data, size)。
```

`start_receive()` 在接收已启动时返回 true。未知编号、空指针、零长度或超长发送会返回 false。
`Timer::restart()` 返回自上次重启以来的秒数，首次从计时器初始化起算。
`Rgb().set(0.0f, 1.0f, 0.0f)` 更新板载灯珠，`set_hsv` 使用归一化 HSV 分量。

每路串口仅注册一个接收回调；重复注册替换原回调。回调运行在中断中，数据只在
回调期间有效，使用者须在回调中处理或复制；`data == 0` 表示接收错误。
普通 DMA 的空闲、写满事件均交付数据并重启接收，半满事件忽略。
使用者不要在回调内发送、等待或自行重启 DMA。

## 职责与约定

UART 收发均使用 DMA。发送先复制到内部缓冲区，再启动 `HAL_UART_Transmit_DMA()`，
立即返回：`true` 表示启动成功，`false` 表示忙、长度无效或 HAL 启动失败。
UART1 每次最多 256 字节，UART3 最多 260 字节；调用返回后原缓冲区可以修改或释放。
`can_send()` 查询通道是否空闲。没有发送队列，忙时由调用者稍后重试，禁止并发调用。
RS485 在 UART TC 完成回调中切回接收；不要改成在 DMA 搬运完成时切换。
USART3 的发送完成回调由 RS485 使用，应用不要覆盖它。
回调用函数指针，每路只有一个使用者，不引入动态分配、回调列表或运行时间统计。

`ft_servo_protocol → lib/motor/ft_servo_bus.cpp → BSP::RS485 / UART3`。
舵机总线保留同步请求应答接口：最多等待 100 ms 发送完成，再等待 20 ms 应答并检查长度；
请求之间不再额外停止、重启接收 DMA；接收回调负责重启，启动失败立即返回总线错误。
这两处等待在驱动层，UART 启动接口本身不等待。无应答发送返回成功仅表示 DMA 已启动，
下一次发送需等待 `Uart(3).can_send()` 为 true。协议层负责帧校验。
VOFA 使用 UART1 回调复制数据，主循环解析文本，不访问 DMA 缓冲区或接收标志。

## 验证

在仓库根目录运行 `./tests/run.ps1`。主机测试使用 HAL 替身，不能验证 DMA 实际放置、串口时序或灯珠波形。
GNU 链接脚本将 `.dma_buffer` 放在 RAM_D2，Keil 使用自己的内存配置。若打开 D-Cache，需重新检查 DMA 一致性。
普通 DMA 回调与重启之间存在空窗。WS2812 发送期间屏蔽中断，发送后等待 1 ms 锁存。
