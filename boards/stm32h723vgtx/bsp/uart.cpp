#include "bsp/uart.hpp"
#include "usart.h"
#include <string.h>

namespace {
struct UartContext {
    int id;
    UART_HandleTypeDef *huart;
    uint8_t *rx;
    uint16_t rx_capacity;
    uint8_t *tx;
    uint16_t tx_capacity;
    volatile bool busy;
    Uart::RxCallback receive;
    Uart::TxCallback complete;
};

#define DMA_BUFFER __attribute__((section(".dma_buffer"), aligned(32)))
DMA_BUFFER uint8_t rx1[128];
DMA_BUFFER uint8_t tx1[256];
DMA_BUFFER uint8_t rx3[32];
DMA_BUFFER uint8_t tx3[260];

UartContext contexts[] = {
    {1, &huart1, rx1, sizeof(rx1), tx1, sizeof(tx1), false, 0, 0},
    {3, &huart3, rx3, sizeof(rx3), tx3, sizeof(tx3), false, 0, 0}
};

/** @brief 按编号查找通道。@param id 串口编号。@retval 未配置时返回空指针。 */
UartContext *find(int id) {
    for (size_t i = 0; i < sizeof(contexts) / sizeof(contexts[0]); ++i)
        if (contexts[i].id == id)
            return &contexts[i];
    return 0;
}

/** @brief 按 HAL 句柄查找通道。@param huart 串口句柄。@retval 未配置时返回空指针。 */
UartContext *find(UART_HandleTypeDef *huart) {
    for (size_t i = 0; i < sizeof(contexts) / sizeof(contexts[0]); ++i)
        if (contexts[i].huart == huart)
            return &contexts[i];
    return 0;
}
}

/** @brief 启动或保持 DMA 空闲接收。@param 无 @retval 接收已启动。 */
bool Uart::start_receive() const {
    UartContext *c = find(id);
    if (!c) return false;
    if (c->huart->RxState == HAL_UART_STATE_BUSY_RX) return true;
    if (HAL_UARTEx_ReceiveToIdle_DMA(c->huart, c->rx, c->rx_capacity) != HAL_OK)
        return false;
    __HAL_DMA_DISABLE_IT(c->huart->hdmarx, DMA_IT_HT);
    return true;
}

/** @brief 停止接收。@param 无 @retval 无 */
void Uart::stop_receive() const {
    UartContext *c = find(id);
    if (c) HAL_UART_AbortReceive(c->huart);
}

/** @brief 查询发送状态。@param 无 @retval 通道存在且空闲。 */
bool Uart::can_send() const {
    const UartContext *c = find(id);
    return c && !c->busy;
}

/** @brief 复制后启动 DMA。@param data 数据。@param size 字节数。@retval 是否启动成功。 */
bool Uart::send(const uint8_t *data, size_t size) const {
    UartContext *c = find(id);
    if (!c || c->busy || !data || !size || size > c->tx_capacity) return false;
    c->busy = true;
    memcpy(c->tx, data, size);
    if (HAL_UART_Transmit_DMA(c->huart, c->tx, static_cast<uint16_t>(size)) == HAL_OK)
        return true;
    c->busy = false;
    return false;
}

/** @brief 设置接收回调。@param callback 空指针取消注册。@retval 无 */
void Uart::set_rx_callback(RxCallback callback) const {
    UartContext *c = find(id);
    if (c) c->receive = callback;
}

/** @brief 设置发送完成回调。@param callback 空指针取消注册。@retval 无 */
void Uart::set_tx_callback(TxCallback callback) const {
    UartContext *c = find(id);
    if (c) c->complete = callback;
}

/** @brief UART TC 后释放发送状态并通知 RS485。@param huart 串口句柄。@retval 无 */
extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    UartContext *c = find(huart);
    if (!c) return;
    c->busy = false;
    if (c->complete) c->complete();
}

/** @brief 交付空闲或写满事件并重启接收。@param huart 串口句柄。@param size 字节数。@retval 无 */
extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size) {
    UartContext *c = find(huart);
    if (!c || HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT) return;
    if (c->receive) {
        if (size <= c->rx_capacity) c->receive(c->rx, size);
        else c->receive(0, 0);
    }
    Uart(c->id).start_receive();
}

/** @brief 恢复接收，保留仍在进行的发送。@param huart 串口句柄。@retval 无 */
extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    UartContext *c = find(huart);
    if (!c) return;
    if (c->busy && huart->gState != HAL_UART_STATE_BUSY_TX)
        HAL_UART_TxCpltCallback(huart);
    Uart(c->id).stop_receive();
    if (c->receive) c->receive(0, 0);
    Uart(c->id).start_receive();
}
