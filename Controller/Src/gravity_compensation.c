#include "gravity_compensation.h"
#include "ft_servo_protocol.h"

#include <math.h>

/* 仅用于观察 ID 1、2、3 的累计实际角度，补偿计算仍使用弧度。 */
volatile float actual_angle[GRAVITY_JOINT_COUNT] = {0};

/* 本级新增的水平补偿 PWM，下标对应舵机 ID，正负号须统一补偿方向。
 * 若 H[i] 是统一水平姿态下各关节实测的总保持 PWM，则本简化模型取：
 * horizontal_pwm[5] = H[5]；horizontal_pwm[i] = H[i] - H[i + 1]（i 为 1～4）。
 * 当前仅 ID 4 填入补偿参数，其余为零；ID 0 不参与重力补偿。
 */
static const float horizontal_pwm[GRAVITY_JOINT_COUNT] = {
    0.0f,   /* ID 0：底座 yaw。 */
    350.0f, /* ID 1。 */
    230.2f, /* ID 2。 */
    110.8f, /* ID 3。 */
    76.4f,  /* ID 4。 */
    0.0f    /* ID 5：末端。 */
};

/**
 * @brief  从末端向底座递推，计算简化的开环重力补偿 PWM。
 * @param  angle 六个局部关节角，单位弧度，沿用各关节已标定的零位和方向。
 * @param  pwm 六个补偿 PWM 原始值；未限幅，发送前由调用者分别限幅。
 * @retval 无。
 * @note   输入输出数组均须有效且至少包含六项。ID 1、2、3 按现有零位
 *         累计为相对竖直的连杆角，仅 ID 1 的局部角反向计入；ID 4、5
 * 保持原输入。 本级水平补偿乘 sin(arm_angle)，再叠加末端一侧的未限幅输出。
 */
void GravityCompensation_Calculate(const float angle[GRAVITY_JOINT_COUNT],
                                   float pwm[GRAVITY_JOINT_COUNT]) {
  float next_pwm = 0.0f;
  float arm_angle[GRAVITY_JOINT_COUNT];

  for (uint8_t i = 0U; i < GRAVITY_JOINT_COUNT; ++i) {
    arm_angle[i] = angle[i];
  }

  /* 平行轴关节累计：仅 ID 1 的局部角反向计入，输入数组保持不变。 */
  arm_angle[1] = -angle[1];
  arm_angle[2] = arm_angle[1] + angle[2];
  arm_angle[3] = arm_angle[2] + angle[3];

  for (uint8_t i = 1U; i <= 3U; ++i) {
    actual_angle[i] = arm_angle[i] * 57.2957795f;
  }

  for (int i = GRAVITY_JOINT_COUNT - 1; i > 0; --i) {
    /* ID 4 与 ID 3 轴垂直，暂不叠加这一段输出。 */
    float next_component = (i == 3) ? 0.0f : next_pwm;

    pwm[i] = horizontal_pwm[i] * sinf(arm_angle[i]) + next_component;

    next_pwm = pwm[i];
  }

  pwm[0] = 0.0f;
}

/**
 * @brief  批量下发六个关节的重力补偿 PWM。
 * @param  pwm 补偿输出数组，下标对应舵机 ID 0～5。
 * @retval 无。
 */
void Gravity_Control(float pwm[GRAVITY_JOINT_COUNT]) {
  FtServoPwmCommand commands[GRAVITY_JOINT_COUNT];

  for (uint8_t i = 0U; i < GRAVITY_JOINT_COUNT; ++i) {
    float output = pwm[i];

    if (output > 1000.0f)
      output = 1000.0f;
    if (output < -1000.0f)
      output = -1000.0f;

    commands[i].id = i;
    commands[i].pwm = (int16_t)output;
    if (i == 1U) {
      commands[i].pwm = -commands[i].pwm;
    }
  }

  ft_servo_sync_write_pwm(commands, GRAVITY_JOINT_COUNT);
}
