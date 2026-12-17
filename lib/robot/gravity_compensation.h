#ifndef GRAVITY_COMPENSATION_H
#define GRAVITY_COMPENSATION_H

#define GRAVITY_JOINT_COUNT 6U

#ifdef __cplusplus
extern "C" {
#endif

/* 用于调试监视的累计连杆角，单位度，竖直为零。
 * 当前仅下标 1、2、3 有效；0、4、5 保留为零，不代表已计算实际姿态。
 */
extern volatile float actual_angle[GRAVITY_JOINT_COUNT];

/* 数组下标对应舵机 ID 0～5，ID 0 为竖直 yaw 轴，补偿输出固定为零。
 * 按约定的简化模型递推 PWM，不计算质心、力臂及不同舵机间的力矩比例。
 * 输入为各舵机局部关节角，单位弧度，沿用各关节已标定的零位和方向。
 * ID 1、2、3 在函数内部累计为相对竖直的连杆角，仅 ID 1 的局部角反向计入。
 * ID 4、5 保持原输入，暂不增加姿态换算；补偿使用 sin(arm_angle)。
 * 不读取舵机、不切换模式、不发送输出，也不进行输出限幅。
 */
void GravityCompensation_Calculate(const float angle[GRAVITY_JOINT_COUNT],
                                   float pwm[GRAVITY_JOINT_COUNT]);

#ifdef __cplusplus
}

#endif

void Gravity_Control(float pwm[GRAVITY_JOINT_COUNT]);
#endif
