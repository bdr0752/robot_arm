#include "board/bsp.h"
#include "board/init.hpp"
#include "bsp/rs485.hpp"
#include "bsp/ws2812.hpp"
#include "bsp/uart.hpp"
#include "usart.h"
#include "gpio.h"
#include "dma.h"

/** @brief 时钟配置后初始化板载外设和 BSP。@param 无 @retval 无 */
extern "C" void bsp_init(void)
{
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_USART3_UART_Init();
    MX_USART1_UART_Init();
    timer_init();
    BSP::WS2812::Init();
    BSP::RS485::Init();
    Uart(1).start_receive();
    Uart(3).start_receive();
}
