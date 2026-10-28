#include "ft_servo_protocol.h"
#include "ft_servo_bus.h"

#include <assert.h>
#include <string.h>

static uint8_t phase_before;
static uint8_t phase_after;
static uint8_t read_status;
static FtServoBusResult read_result;
static unsigned call_count;

/**
  * @brief  检查实际协议请求，模拟相位读取和写入应答。
  * @param  tx: 待校验的请求帧。
  * @param  tx_length: 请求长度。
  * @param  rx: 应答输出缓冲区。
  * @param  rx_length: 期望应答长度。
  * @retval 指定读取结果或写入成功。
  */
FtServoBusResult ft_servo_bus_exchange(uint8_t *tx, uint16_t tx_length,
                                      uint8_t *rx, uint16_t rx_length)
{
    const uint8_t request[] = {0xFF, 0xFF, 6, 4, 2, 0x12, 1, 0xE0};
    const uint8_t ack[] = {0xFF, 0xFF, 6, 2, 0, 0xF7};

    if (call_count++ == 0U) {
        assert(tx_length == sizeof(request) && rx_length == 7U);
        assert(memcmp(tx, request, sizeof(request)) == 0);
        if (read_result != FT_SERVO_BUS_OK) {
            return read_result;
        }
        uint8_t response[] = {0xFF, 0xFF, 6, 3, read_status, phase_before, 0};
        response[6] = (uint8_t)~(6U + 3U + read_status + phase_before);
        memcpy(rx, response, sizeof(response));
    } else {
        uint8_t write[] = {0xFF, 0xFF, 6, 4, 3, 0x12, phase_after, 0};
        write[7] = (uint8_t)~(6U + 4U + 3U + 0x12U + phase_after);
        assert(call_count == 2U);
        assert(tx_length == sizeof(write) && rx_length == sizeof(ack));
        assert(memcmp(tx, write, sizeof(write)) == 0);
        memcpy(rx, ack, sizeof(ack));
    }
    return FT_SERVO_BUS_OK;
}

/**
  * @brief  验证单圈切换保留其他位，以及读取失败时不写入。
  * @retval 0 为通过。
  */
int main(void)
{
    uint8_t status = 0xFFU;
    read_result = FT_SERVO_BUS_OK;

    phase_before = 0xFEU;
    phase_after = 0xEEU;
    assert(ft_servo_set_single_turn(6U, 1U, &status) == FT_SERVO_OK);
    assert(call_count == 2U && status == 0U);

    call_count = 0U;
    phase_before = 0x01U;
    phase_after = 0x11U;
    assert(ft_servo_set_single_turn(6U, 0U, NULL) == FT_SERVO_OK);
    assert(call_count == 2U);

    call_count = 0U;
    read_result = FT_SERVO_BUS_TIMEOUT;
    assert(ft_servo_set_single_turn(6U, 1U, &status) == FT_SERVO_TIMEOUT);
    assert(call_count == 1U && status == 0xFFU);

    call_count = 0U;
    read_result = FT_SERVO_BUS_OK;
    read_status = 2U;
    assert(ft_servo_set_single_turn(6U, 1U, &status) == FT_SERVO_OK);
    assert(call_count == 1U && status == 2U);

    call_count = 0U;
    assert(ft_servo_set_single_turn(6U, 2U, &status) == FT_SERVO_BAD_ARGUMENT);
    assert(ft_servo_set_single_turn(FT_SCS_BROADCAST_ID, 1U, &status)
           == FT_SERVO_BAD_ARGUMENT);
    assert(call_count == 0U);
    return 0;
}
