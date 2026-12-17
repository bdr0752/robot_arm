add_subdirectory("../cmake/stm32cubemx" stm32cubemx)

add_library(rmpp_bsp OBJECT
    bsp.cpp
    irq_lock.cpp
    timer.cpp
    rgb.cpp
    rs485.cpp
    uart.cpp
    ws2812.cpp
)
target_include_directories(rmpp_bsp PUBLIC include)
