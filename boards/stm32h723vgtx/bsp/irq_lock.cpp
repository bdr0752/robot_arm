#include "bsp/irq_lock.hpp"
#include "stm32h7xx_hal.h"

// 关中断作用域：保存并恢复 PRIMASK，嵌套时只有最外层重新开中断
IrqLock::IrqLock()
    : primask(__get_PRIMASK()) {
    __disable_irq();
}

IrqLock::~IrqLock() {
    __set_PRIMASK(primask);
}
