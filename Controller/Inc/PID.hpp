#ifndef __PID_HPP__
#define __PID_HPP__



/**
 * @brief 微分先行
 *
 */
enum Enum_PID_D_First
{
    PID_D_First_DISABLE = 0,
    PID_D_First_ENABLE,
};

/**
 * @brief Reusable, PID算法
 *
 */
 class Class_PID
{
    public:
    




    protected:
    //初始化相关常量

    //计时器周期
    float D_T;
    //死区
    float Dead_Zone;
    //微分线性
    Enum_PID_D_First D_First;

    //常量

    //内部变量

    //之前的当前值
    float Pre_Now = 0.0f;
    //之前的目标值
    float Pre_Target = 0.0f;
    //之前的输出值
    float Pre_Out = 0.0f;
    //前向误差
    float Pre_Error = 0.0f;

    //读变量

    //输出值
    float Out = 0.0f;

    //写变量

    //PID的P
    float K_P = 0.0f;
    //PID的I
    float K_I = 0.0f;
    //PID的D
    float K_D = 0.0f;
    //PID的前馈
    float K_F = 0.0f;

    //积分限幅，0为不限幅
    float I_Out_Max = 0.0f;
    //输出限幅，0为不限幅
    float Out_Max = 0.0f;

    //变速积分定速内断阈值，0为不限制
    float I_Variable_Speed_A = 0.0f;
    //变速积分变速区间，0为不限制
    float I_Variable_Speed_B = 0.0f;
    //积分分离阈值，需为正数，0为不限制
    float I_Separate_Threshold = 0.0f;

    //目标值
    float Target = 0.0f;
    //当前值
    float Now = 0.0f;


    //读写变量

    //积分值
    float Integral_Error = 0.0f;

    //内部函数
};







}
#endif




