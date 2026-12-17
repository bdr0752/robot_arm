#pragma once

#include <stddef.h>
#include <stdint.h>

class Uart {
    const int id;

public:
    typedef void (*RxCallback)(const uint8_t *, uint16_t);
    typedef void (*TxCallback)();

    /** @brief 选择板载串口。@param id 串口编号。@retval 无 */
    explicit Uart(int id) : id(id) {}

    bool start_receive() const;
    void stop_receive() const;
    bool can_send() const;
    bool send(const uint8_t *data, size_t size) const;
    // 每路一个回调，重复注册替换。接收数据仅在中断回调期间有效。
    void set_rx_callback(RxCallback callback) const;
    void set_tx_callback(TxCallback callback) const;
};
