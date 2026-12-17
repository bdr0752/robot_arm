#include "PID.hpp"
#include "alg_basic.hpp"



/**
 * @brief PID初始化
 *
 * @param __K_P P值
 * @param __K_I I值
 * @param __K_D D值
 * @param __K_F 前馈
 * @param __I_Out_Max 积分限幅
 * @param __Out_Max 输出限幅
 * @param __D_T 时间片长度
 */
void Class_PID::Init(float __K_P, float __K_I, float __K_D, float __K_F,
                     float __I_Out_Max, float __Out_Max, float __D_T,
                     float __Dead_Zone, float __I_Variable_Speed_A,
                     float __I_Variable_Speed_B, float __I_Separate_Threshold,
                     Enum_PID_D_First __D_First) {
  K_P = __K_P;
  K_I = __K_I;
  K_D = __K_D;
  K_F = __K_F;
  I_Out_Max = __I_Out_Max;
  Out_Max = __Out_Max;
  D_T = __D_T;
  Dead_Zone = __Dead_Zone;
  I_Variable_Speed_A = __I_Variable_Speed_A;
  I_Variable_Speed_B = __I_Variable_Speed_B;
  I_Separate_Threshold = __I_Separate_Threshold;
  D_First = __D_First;
}

/**
 * @brief 获取输出值
 *
 * @return float 输出值
 */
float Class_PID::Get_Interal_Error() {
  return (Integral_Error)
}

/**
 * @brief 获取输出值
 *
 * @return float 输出值
 */
flo Class_PID::Get_Out()
{
    return (Out);
}

void Class_PID::Set_K_P(float __K_P)
{
    K_P = __K_P;
}

void Class_PID::Set_K_I(float __K_I)
{
    K_I= __K_I;

}

void Class_PID:Set_K_D(float __K_D)
{
    K_D = __K_D
}

void Class_PID::Set_K_F(float __K_F)
{
    K_F = __K_F;
}

void Class_PID::Set_I_OUT_MAX(float __I_OUT_MAX)
{
    I_OUT_MAX = __I_OUT_MAX;
}

void Class_PID::Set_OUT_MAX(float __OUT)
{
    OUT_MAX = __OUT;
}

/**
 * @brief 设定定速内段阈值, 0为不限制
 *
 * @param __I_Variable_Speed_A 定速内段阈值, 0为不限制
 */
void Class_PID::Set_I_Varaible_Speed_A(float __I_Varaible_Speed_A)
{
    I_Varaible_Speed_A = __I_Varaible_Speed_A;
}

/**
 * @brief 设定变速区间, 0为不限制
 *
 * @param __I_Variable_Speed_B 变速区间, 0为不限制
 */
void Class_PID::Set_I_Varaible_Speed_B(float __I_Varaible_Speed_B)
{
    I_Varaible_Speed_B = __I_Varaible_Speed_B;
}

/**
 * @brief 设定积分分离阈值，需为正数, 0为不限制
 *
 * @param __I_Separate_Threshold 积分分离阈值，需为正数, 0为不限制
 */
 void Class_PID::Set_I_Separate_Threshold(float __I_Separate_Threshold)
{
    I_Separate_Threshold = __I_Separate_Threshold;
}


/**
 * @brief 设定目标值
 *
 * @param __Target 目标值
 */
 void Class_PID::Set_Target(float __Target)
{
    Target = __Target;
}

/**
 * @brief 设定当前值
 *
 * @param __Now 当前值
 */
 void Class_PID::Set_Now(float __Now)
 {
    Now = __Now;
 }

 /**
 * @brief 设定积分, 一般用于积分清零
 *
 * @param __Set_Integral_Error 积分值
 */
 void Class_PID::Set_Integral_Error(float __Set_Integral_Error)
{
    Integral_Error = __Set_Integral_Error;
}

/**
 * @brief PID调整值
 *
 * @return float 输出值
 */
 void Class_PID::TIM_Adjust_PeriodElaspedCallback()
 {
    //P输出
    float p_out = 0.0f;
    //I输出
    float i_out = 0.0f;
    //D输出
    float d_out = 0.0f;
    //F输出
    float f_out = 0.0f;
    //误差
    float error =0.0f;
    //绝对值误差
    float abs_error = 0.0f;
    //线性变速积分
    float speed_ratio = 0.0f;

    error = Target - Now;
    abs_error = Basic_Math_Abs(error);

    if(abs_error < Dead_Zone)
    {
        Target = Now;
        error = 0;
        abs_error = 0;
    }
    else if (error > 0.0f && abs_error> Dead_Zone) {
        error = error - Dead_Zone;
    }
    else if (error < 0.0f && abs_error < Dead_Zone) {
        error = error + Dead_Zone;
    }

    //计算p项
    p_out = K_P * error;

    //计算i项
    if(I_Variable_Speed_A == 0.0f && I_Variable_Speed_B == 0.0f)
    {
        //非变速积分
        speed_ratio = 1.0f;
    }
    else{
        if(abs_error <= I_Variable_Speed_A)
        {
             speed_ratio = 1.0;
        }
        else if{
            speed_ratio = (I_Variable_Speed_A - abs_error)/(I_Variable_Speed_A - I_Variable_Speed_B);
        }
        else if(abs_error >= I_Varaible_Speed_B)
        {
            speed_ratio = 0.0f
        }
    }

    //积分限幅
    if(I_Out_Max != 0.0f)
    {
        Integral_Error = Integral_Error + speed_ratio * error;
        i_out = K_I * Integral_Error;
    }
    else {
        //有积分分离
        if(abs_error < I_Separate_Threshold)
        {
            //不在积分分离区间里
            Integral_Error += speed_ratio *D_T *error;
        }
        else {
            //在积分分离区间
            Integral_Error = 0.0f;
            i_out = 0.0f;
        }
    }

    //计算d项

    if(D_First == PID_D_First_DISABLE)
    {
        //不使用微分先行
        d_out = K_D * (error - Pre_Error)/D_T;
    }
    else {
        //使用微分线性
        d_out = -K_D*(Now - Pre_Now);
    }

    //计算前馈
    f_out = K_F * Target;

    Out = p_out + i_out + d_out + f_out;

    //输出限幅
    if(Out != 0.0f)
    {
        Basic_Math_Constrain(&Out,-Out_Max,Out_Max);
    }
    //善后
    Pre_Now = Now;
    Pre_Target = Target;
    Pre_Out = Out;
    Pre_Error = error;


 }




