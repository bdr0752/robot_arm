#ifndef FT_SERVO_DEFS_H
#define FT_SERVO_DEFS_H

/* FT-SCS 协议指令码 */
#define FT_SCS_INST_PING          0x01U
#define FT_SCS_INST_READ          0x02U
#define FT_SCS_INST_WRITE         0x03U
#define FT_SCS_INST_REG_WRITE     0x04U
#define FT_SCS_INST_REG_ACTION    0x05U
#define FT_SCS_INST_SYNC_READ     0x82U
#define FT_SCS_INST_SYNC_WRITE    0x83U
#define FT_SCS_BROADCAST_ID       0xFEU

/* SMS/STS 舵机寄存器地址 */
#define FT_SMS_REG_MODEL_L        0x03U
#define FT_SMS_REG_ID             0x05U
#define FT_SMS_REG_BAUD_RATE      0x06U
#define FT_SMS_REG_MIN_ANGLE_L    0x09U
#define FT_SMS_REG_MAX_ANGLE_L    0x0BU
#define FT_SMS_REG_PHASE          0x12U
/* SMS 相位 BIT4：0 为单圈角度反馈，1 为全角度反馈。 */
#define FT_SMS_PHASE_FULL_ANGLE   0x10U
#define FT_SMS_REG_CW_DEAD        0x1AU
#define FT_SMS_REG_CCW_DEAD       0x1BU
#define FT_SMS_REG_OFFSET_L       0x1FU
#define FT_SMS_REG_MODE           0x21U
/* 飞特 SMS/STS 应用层例程的模式寄存器取值。 */
#define FT_SMS_MODE_POSITION      0x00U
#define FT_SMS_MODE_WHEEL         0x01U
#define FT_SMS_MODE_PWM           0x02U
#define FT_SMS_REG_TORQUE_ENABLE  0x28U
#define FT_SMS_REG_ACC            0x29U
#define FT_SMS_REG_GOAL_POS_L     0x2AU
#define FT_SMS_REG_GOAL_TIME_L    0x2CU
/* PWM 开环模式复用 0x2C，幅值 0～1000，BIT10 为方向位。 */
#define FT_SMS_REG_GOAL_PWM_L     FT_SMS_REG_GOAL_TIME_L
#define FT_SMS_REG_GOAL_SPEED_L   0x2EU
#define FT_SMS_REG_LOCK           0x37U
#define FT_SMS_REG_PRESENT_POS_L  0x38U
#define FT_SMS_REG_PRESENT_SPEED_L 0x3AU
#define FT_SMS_REG_PRESENT_LOAD_L 0x3CU
#define FT_SMS_REG_PRESENT_VOLTAGE 0x3EU
#define FT_SMS_REG_PRESENT_TEMPERATURE 0x3FU
#define FT_SMS_REG_MOVING         0x42U
#define FT_SMS_REG_PRESENT_CUR_L  0x45U

#endif
