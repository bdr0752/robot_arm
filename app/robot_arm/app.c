#include "app.h"
#include "ft_Servo.h"
#include "ft_servo_defs.h"
#include "ft_servo_protocol.h"
#include "ft_servo_types.h"
#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_uart.h"
#include "vofa.h"
#include "ws2812.h"
#include <stdint.h>
#include <stdbool.h>
#include "servo_speed_loop.h"
#include <string.h>
#include <math.h>
#include "servo_angle_loop.h"
#include "gravity_compensation.h"

static volatile FtServoResult r_mode;
// static volatile FtServoResult r_position;
static volatile FtServoResult r_torque;
static volatile FtServoResult r_setmiddle;

const Struct_PID_Config *speed_config = &(Struct_PID_Config){
    .K_P = 6.0f,
    .K_I = 2.5f,
    .K_D = 0.05f,
    .K_F = 9.5f,
    .Out_Min = -1000.0f,
    .Out_Max = 1000.0f,
    .I_Out_Min = -500.0f,
    .I_Out_Max = 500.0f,
    .D_Filter_Enable = true,
    .D_Filter_Time = 0.01f,
    .Error_Period = 0.0f,
};

const Struct_PID_Config *config = &(Struct_PID_Config){
    .K_P = 0.4f,
    .K_I =0.0f,
    .K_D = 0.0001f,
    .K_F = 0.0f,
    .Out_Min = -32767.0f,
    .Out_Max = 32767.0f,
    .I_Out_Min = -32767.0f,
    .I_Out_Max = 32767.0f,
    .D_Filter_Enable = true,
    .D_Filter_Time = 0.01f,
    .Error_Period = 65536.0f,
};

ServoSpeedLoop *loop = &(ServoSpeedLoop){
    .id = 0x05U,
    .target_speed = 0.0f,
    .measured_speed = 0,
    .pwm = 0
};

ServoAngleLoop *angle_loop = &(ServoAngleLoop){
    .speed_loop = 0,
    .target_position = 0.0f,
    .measured_position = 0.0f,
    .target_speed = 0.0f
};

float Channel[5] = {0};
// static volatile float target_speed = 25.0f;
static volatile int16_t target_position = 0;
uint32_t time_now = 0.0f;
uint32_t time_last = 0.0f;
float Kp = 0.4f;
float Ki = 0.0f;
float Kd = 0.0001f;
float Kf = 0.0f;
int16_t measured_speed = 0;
int16_t measured_position = 0;
int16_t pwm = 0;
float error = 0.0f;

float P_OUT = 0.0f;
float I_OUT = 0.0f;
float D_OUT = 0.0f;
float F_OUT = 0.0f;
uint16_t raw_position = 0;
int16_t position = 0;
float Angle = 0.0f;

float measured_angle = 0.0f;

volatile float target_angle = 0.0f; /* 调试器修改的最终目标，单位度。 */

float reference_angle = 0.0f;     /* 斜坡生成的参考角度。 */
float ramp_speed = 360.0f;         /* 示例：参考速度上限，单位度/秒。 */

// static uint16_t current = 0;
uint8_t current_status = 0xFFU;
FtServoResult read_result;

float gravity_angle[GRAVITY_JOINT_COUNT] = {0};
float gravity_output[GRAVITY_JOINT_COUNT] = {0};
static volatile float angle = 0;

/**
 * @brief  按限定速度，将参考位置推进到最终目标。
 * @param  Reference: 上一周期的参考位置。
 * @param  Target: 最终目标，与 Reference 使用相同单位。
 * @param  Speed: 变化速度幅值，单位为位置单位/秒，必须大于零。
 * @param  D_T: 本周期时间，单位秒，必须大于零。
 * @retval 本周期参考位置，不会越过最终目标。
 */
static inline float PositionRamp_Update(float Reference, float Target,
                                 float Speed, float D_T)
{
    float difference = Target - Reference;
    float step = Speed * D_T;

    if (difference > step) {
        return Reference + step;
    }

    if (difference < -step) {
        return Reference - step;
    }

    return Target;
}

/**
 * @brief 初始化机械臂应用并持续执行控制循环，调用前须完成板级初始化。
 * @param 无
 * @retval 无，正常运行时不返回。
 */
void App_Run(void)
{
  //  ping_first  = ft_servo_ping(3U, &status_first);
//  ping_second = ft_servo_ping(3U, &status_second);

//  BspUartManager *Debug_Uart = Bsp_Board_DebugUart();
//  Bsp_Uart_SetRxCallback(Debug_Uart, Vofa_RxCallback);
  Vofa_Init();

  ServoSpeedLoop_Init(loop, 0x01, speed_config);
  ServoAngleLoop_Init(angle_loop, loop, config);

  ws2812_init();
  ws2812_set_pixel(0U, (Ws2812Color){.red = 0U, .green = 255U, .blue = 0U});
  ws2812_show();

  HAL_Delay(100);

  uint8_t status = 0;

  uint8_t torque_status = 0xFFU;
  // uint8_t pid_status = 0xFFU;
  uint8_t pwm_status = 0xFFU;
  uint8_t raw_position_status = 0xFFU;

  // float D_T = 0.0f;

  // // /* ID 3：读取一次初始位置，并用位置模式保持。 */
  // for(int id = 2;id <= 3;id++){
  // ft_servo_set_torque(id, 0U, &torque_status);
  // ft_servo_set_mode(id, FT_SMS_MODE_POSITION, &status);
  // ft_servo_read_position(id, &raw_position, &raw_position_status);
  // ft_servo_write_word(id, FT_SMS_REG_GOAL_POS_L, raw_position, &status);
  // ft_servo_set_torque(id, 1U, &torque_status);
  // }
  // r_torque = ft_servo_set_torque(loop->id, 0U, &torque_status);
  // r_mode = ft_servo_set_mode(loop->id, FT_SMS_MODE_PWM, &status);
  // ft_servo_write_pwm(loop->id, 0, &pwm_status);
  // r_torque = ft_servo_set_torque(loop->id, 1U, &torque_status);

  /* 初始化 ID 1～4，关闭扭矩、切换到 PWM 模式并清零输出。 */
  for (uint8_t id = 1U; id <= 4U; ++id) {
    r_torque = ft_servo_set_torque(id, 0U, &torque_status);
    r_mode = ft_servo_set_mode(id, FT_SMS_MODE_PWM, &status);
    ft_servo_write_pwm(id, 0, &pwm_status);
    // r_torque = ft_servo_set_torque(id, 1U, &torque_status);
  }
  // r_setmiddle = ft_servo_calibrate_offset(0x05, &status);
  time_last = HAL_GetTick();

//  uint8_t torque_value = 0xFFU;
//  uint8_t read_status = 0xFFU;

//    read_result = ft_servo_read_byte(
//    loop->id, FT_SMS_REG_TORQUE_ENABLE,
//    &torque_value, &read_status);

  while (1) {
//    Channel[0] = (float)loop->measured_speed;
//    Channel[1] = (float)loop->pid.Config.K_P;
//    Channel[2] = (float)loop->pid.Config.K_I;
//    Channel[3] = (float)loop->pid.Config.K_D;
//    Channel[4] = target_speed;

    time_now = HAL_GetTick();

    // D_T = (float)(time_now - time_last);
    // if(D_T >= 10.0f){
    //   time_last = time_now;
    //   angle_loop->pid.Config.K_P = Kp;
    //   angle_loop->pid.Config.K_I = Ki;
    //   angle_loop->pid.Config.K_D = Kd;
    //   angle_loop->pid.Config.K_F = Kf;

    //   float dt_s= D_T/1000.0f;

    //   reference_angle = PositionRamp_Update(reference_angle, target_angle, ramp_speed, dt_s);
    //   target_position = (int16_t)(reference_angle / 0.087f);

    //   read_result = ServoAngleLoop_Update(angle_loop,target_position,dt_s,&pid_status);
    //   // read_result = ft_servo_read_position(loop->id, &(angle_loop->raw_position), &pid_status);

    //   raw_position = angle_loop->raw_position;
    //   measured_position = angle_loop->measured_position;

    //   error = angle_loop->pid.Error;
    //   P_OUT = angle_loop->pid.P_Out;
    //   I_OUT = angle_loop->pid.I_Out;
    //   D_OUT = angle_loop->pid.D_Out;
    //   F_OUT = angle_loop->pid.F_OUT;
    //   measured_angle = (float)measured_position * 0.087f;
    //   target_angle = target_angle + 0.2f;

    // }
//    Vofa_Send(Channel, 5U);

    // ft_servo_write_pwm(loop->id, pwm, &pwm_status);

    // ft_servo_read_position(loop->id, &raw_position, &raw_position_status);
    // position = raw_position -2048;
    // Angle = (float)position *0.087;
    // ft_servo_write_pwm(loop->id, pwm, &pwm_status);

    // ft_servo_read_current(loop->id, &current, &current_status);

    /* 读取 ID 1～4 的局部角度，沿用现有 2048 零位及正方向。 */
    for (uint8_t id = 1U; id <= 4U; ++id) {
      ft_servo_read_position(id, &raw_position, &raw_position_status);

      position = raw_position & 0x7FFFU;
      if (raw_position & 0x8000U) {
        position = -position;
      }

      Angle = ((float)position - 2048.0f) * 0.087f;
      gravity_angle[id] = Angle * 0.01745329252f;
    }

    GravityCompensation_Calculate(gravity_angle, gravity_output);
    angle = actual_angle[3];

    /* 本次仅测试 ID 3、4，清除向 ID 1、2 递推的输出。 */
    // gravity_output[1] = 0.0f;

    Gravity_Control(gravity_output);
    HAL_Delay(20);

  }
}
