#include "bsp/rgb.hpp"
#include "ws2812.h"

/** @brief 限幅并量化颜色。@param value 归一化分量。@retval 8 位分量。 */
static uint8_t component(float value) {
    if (!(value > 0.0f)) return 0;
    if (value >= 1.0f) return 255;
    return static_cast<uint8_t>(value * 255.0f + 0.5f);
}

/** @brief 更新板载灯珠。@param red 红色。@param green 绿色。@param blue 蓝色。@retval 无 */
void Rgb::set(float red, float green, float blue) const {
    Ws2812Color color = {component(red), component(green), component(blue)};
    ws2812_set_pixel(0, color);
    ws2812_show();
}
