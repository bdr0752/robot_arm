# PID、速度环与角度环

## 文件与调用

- `lib/pid/PID.h`、`lib/pid/PID.c`：独立 PID 算法，不依赖 HAL 或舵机通信。
- `servo_speed_loop.h`、`servo_speed_loop.c`：读取速度、调用 PID、下发 PWM。
- `servo_angle_loop.h`、`servo_angle_loop.c`：读取位置、计算相对位置，外环输出目标速度，复用现有速度环。
- `PID_Init()` 保存参数，`PID_Reset()` 清除计算历史，`PID_Adjust()` 执行一次计算。
- `ServoSpeedLoop_Init()` 绑定 ID 与 PID 参数；上层设置 PWM 模式、扭矩后，周期调用 `ServoSpeedLoop_Update()`。

速度环使用带符号的速度寄存器原始值，不换算 RPM。调用间隔以秒传入 PID；使用 DMA 收发并同步等待应答，不在中断中调用，同一总线串行访问。未实现自动停机或模式切换。

## 命名与计算顺序

沿用参考例程的命名格式：`K_P`、`K_I`、`K_D` 为增益，`Target`、`Now` 为目标与反馈，`Pre_Now` 为上次反馈，`D_T` 为采样间隔。C 结构体为 `Struct_PID_Config` 与 `Struct_PID`。`I_Out_Min/Max` 限制积分项输出，`D_Filter_Time` 为微分低通时间常数。

计算依次为比例项、积分项、微分项、线性前馈、抗饱和与总输出限幅、历史更新。`K_F * Target` 为前馈，`F_OUT` 保存本轮前馈；饱和判断包含前馈。饱和时禁止积分继续向饱和方向增加；微分针对测量值，避免目标阶跃冲击。首个样本的微分输出为零。

`D_Filter_Enable = true` 时，根据 `D_Filter_Time` 对微分进行低通滤波；为 `false` 时直接使用原始微分，忽略滤波时间常数。启用时，时间常数须为有限非负数；设为 0 同样使用原始微分。未指定 `D_Filter_Enable` 的零初始化配置默认关闭滤波。修改后可调用 `PID_Reset()` 清除旧历史。

可监视 `pid.Target`、`Now`、`Error`、`P_Out`、`I_Out`、`D_Out` 和 `Out`。速度环依次读取反馈、直接计算 PID、发送 PWM，不复制或整份回写 PID 对象。PID 计算后立即更新历史，PWM 写入失败时不回退；`loop.pwm` 表示计算输出，发送结果仍需检查返回值和状态字节。读取失败时不计算 PID。

原来的 `PidConfig`、`PidController` 和 `Pid_Init/Reset/Update` 已替换为以上名称，调用代码和测试同步更新。PID 参数和周期由实际通信时间、负载及反馈确定，没有已验证的默认参数。

## 角度串级环

外环输入为相对位置原始值。当前实现先解析位置符号位，再减去代码中的 2048。该常量不代表已验证的机械零点。外环输出目标速度，内环计算 PWM。外环 K_F 必须为零。

```c
bool initialized = ServoAngleLoop_Init(&angle_loop, loop, &angle_pid_config);
// 初始化成功、PWM 模式和扭矩确认后，在控制周期内调用。
FtServoResult result = ServoAngleLoop_Update(
    &angle_loop, target_position, dt_seconds, &pid_status);
```

同时检查返回值和状态字节。该调用已经更新速度环，同周期不要再次调用速度环。通信失败不会自动清除旧 PWM。算法没有机械行程保护、角度标定映射或多圈回绕处理。

在仓库根目录运行 `./tests/run.ps1`。主机测试只验证算法和模拟通信，闭环稳定性需在实物上验证。
