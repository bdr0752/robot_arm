add_library(rmpp_lib OBJECT
    math/alg_basic.cpp
    motor/ft_servo_bus.cpp
    motor/ft_Servo.c
    motor/ft_servo_protocol.c
    pid/PID.c
    rgb/ws2812.cpp
    robot/gravity_compensation.c
    robot/servo_angle_loop.c
    robot/servo_speed_loop.c
)
target_include_directories(rmpp_lib PUBLIC . math motor pid rgb robot)
