#include "control.h"
#include "encoder.h"
#include "motor.h"
#include "stm32f1xx_hal.h"
#include "tracking.h"
#include "app_state.h"

#include <stdint.h>
#include <string.h>

/*控制环节拍*/
#define CONTROL_SPEED_MS			20U		/*速度环、转向环、PWM 输出周期*/
#define CONTROL_TRACK_MS			50U		/*循迹 PD 周期*/
#define CONTROL_SCAN_MS				10U		/*灰度扫描与终点/脱线判定周期*/

#define CONTROL_PWM_MAX				100.0f	/*电机 PWM 上限*/
#define CONTROL_RAMP_SPEED_STEP			3.0f	/*每 20ms 目标最多变化 3*/
#define CONTROL_RAMP_STEER_STEP			10.0f	


/*方向符号：实车方向不对时只改这两个宏，不要改下面的逻辑*/
#define CONTROL_MIX_SIGN			1.0f	/*差分混控方向，车越跑越偏时改成 -1.0f*/
#define CONTROL_TRACK_SIGN			1.0f	/*循迹偏差方向，转向跟着反时改成 -1.0f*/

/*蓝牙滑杆是整数，增益按 ÷100 换算：滑杆 250 = 2.50，滑杆 5 = 0.05
  若小程序滑杆步距能设成 0.01、能直接发小数，把这里改成 1.0f*/
#define BT_GAIN_SCALE				1.0f

/*遥控满杆时的目标值：只由这两个宏决定，
  不再乘 BaseSpeed 和循迹限幅，避免改一个参数把遥控量程也带歪*/
#define REMOTE_SPEED_FULL			60.0f	/*满杆目标速度，单位：计数/20ms，对应摇杆值 100*/
#define REMOTE_STEER_FULL			40.0f	/*满杆转向目标，单位：差分计数/20ms，对应摇杆值 100*/

/*行程换算：轮径 65mm，周长 204.2mm，每圈 13×4×20.4 ≈ 1061 个计数
  1 计数 = 204.2 / 1061 = 0.1925mm（0.01925cm），跑一圈 614cm 约 3.19 万计数*/
#define CONTROL_MM_PER_COUNT		0.1925f

/*三个 PID 结构体变量*/
PID_t SpeedPID;
PID_t SteerPID;
PID_t TrackPID;

/*可调参数：主循环写、中断读，全部 volatile*/
static volatile float Ctl_BaseSpeed = 60.0f;	/*基础速度，单位：编码器计数 / 20ms*/
static volatile uint16_t Ctl_LostMs = 2500U;		/*脱线超时，单位 ms*/
static volatile uint16_t Ctl_StopDistCm = 601U;	/*停车行程，单位 cm，0 = 不按行程停车*/
static volatile int8_t Ctl_RemoteSpeedBase = 0;	/*遥控基础速度，0~100 的百分比，由滑杆给*/
static volatile int8_t Ctl_RemoteLV = 0;		/*遥控前后量，-100~100*/
static volatile int8_t Ctl_RemoteRH = 0;		/*遥控左右量，-100~100*/

/*测试模式的开环占空比，三个都是 0~100，由蓝牙滑杆给*/
static volatile int8_t Ctl_TestBase = 0;		/*两轮公共底座*/
static volatile int8_t Ctl_TestLeft = 0;		/*左轮额外加量*/
static volatile int8_t Ctl_TestRight = 0;		/*右轮额外加量*/

/*控制环内部状态*/
static float Ctl_AvgSpeed;			/*平均速度*/
static float Ctl_DiffSpeed;			/*差分速度*/
static float Ctl_DistCnt;			/*累计行程，单位：编码器计数（两轮平均）*/
static int32_t Ctl_RightCount;		/*右轮累计脉冲数，纯诊断用*/
static float Ctl_SpeedRamp;			/*速度目标斜坡值*/
static float Ctl_SteerRamp;			/*转向目标斜坡值*/
static float Ctl_TrackOut;			/*循迹环输出，作为转向环目标*/
static float Ctl_TrackLastError;	/*循迹环上一次偏差，用于 PD 的 D 项*/
static int16_t Ctl_PWM[2];			/*最近一次输出的左右 PWM，供调试打印*/
static int16_t Ctl_TrackError;		/*最近一次有效偏差，供调试打印*/
static int16_t Ctl_ScanError = TRACKING_ERROR_INVALID;	/*最近一次扫描的原始偏差，可能为 INVALID*/
static uint8_t Ctl_TrackState;		/*最近一次循迹判定结果*/
static uint8_t Sensor[TRACKING_CHANNEL_NUM];

static uint16_t Ctl_Tick20;
static uint16_t Ctl_Tick50;
static uint16_t Ctl_TickScan;
static uint16_t Ctl_LostCnt;

/*内部函数声明*/
static void Control_Loop10ms(void);
static void Control_Loop20ms(void);
static void Control_Loop50ms(void);
static void Control_GetGoal(float *Speed, float *Steer);
static void Control_RampTo(float *Cur, float Target, float Step);
static void Control_NaturalStop(StopReason Reason);

/**
  * @brief  控制环初始化，在 main 中、开启定时中断之前调用
  */
void Control_Init(void)
{
	/*速度环：PI，输出平均 PWM，PID 增益先给 0，由用户整定*/
	SpeedPID.Kp = 1.4f;
	SpeedPID.Ki = 0.05f;
	SpeedPID.Kd = 0.0f;
	SpeedPID.OutMax = CONTROL_PWM_MAX;
	SpeedPID.OutMin = -CONTROL_PWM_MAX;
	SpeedPID.ErrorIntMax = 1200.0f;
	SpeedPID.ErrorIntMin = -1200.0f;
	SpeedPID.OutOffset = 13.0f;
	PID_Init(&SpeedPID);

	/*转向环：PI，输出差分 PWM*/
	SteerPID.Kp = 3.0f;
	SteerPID.Ki = 0.05f;
	SteerPID.Kd = 0.0f;
	SteerPID.OutMax = 80.0f;
	SteerPID.OutMin = -80.0f;
	SteerPID.ErrorIntMax = 1000.0f;
	SteerPID.ErrorIntMin = -1000.0f;
	SteerPID.OutOffset = 0.0f;
	PID_Init(&SteerPID);

	/*循迹环：PD，只借用结构体存参数与限幅，计算在本文件手写*/
	TrackPID.Kp = 5.5f;
	TrackPID.Ki = 0.0f;
	TrackPID.Kd = 5.0f;
	TrackPID.OutMax = 50.0f;	/*差分目标限幅，实测满速约 176 计数/20ms，取约 23% 作最大打舵量*/
	TrackPID.OutMin = -50.0f;
	TrackPID.ErrorIntMax = 0.0f;
	TrackPID.ErrorIntMin = 0.0f;
	TrackPID.OutOffset = 0.0f;
	PID_Init(&TrackPID);

	Ctl_AvgSpeed = 0.0f;
	Ctl_DiffSpeed = 0.0f;
	Ctl_SpeedRamp = 0.0f;
	Ctl_SteerRamp = 0.0f;
	Ctl_TrackOut = 0.0f;
	Ctl_TrackLastError = 0.0f;
	Ctl_PWM[0] = 0;
	Ctl_PWM[1] = 0;
	Ctl_TrackError = 0;
	Ctl_TrackState = TRACKING_RUN;
	Ctl_Tick20 = 0U;
	Ctl_Tick50 = 0U;
	Ctl_LostCnt = 0U;

	Motor_Brake();
}

/**
  * @brief  1ms 节拍，在 TIM1 更新中断里调用
  * @note   10ms 先算：终点/脱线判定要用最新一拍；
  *         50ms 次之：循迹 PD 用 10ms 存下的偏差；
  *         20ms 最后：转向环用本拍最新的转向目标。
  *         三者最坏情况会在同一毫秒撞车，合计约 80us，占 1ms 的 8%
  */
void Control_Tick(void)
{
	Ctl_TickScan++;
	if (Ctl_TickScan >= CONTROL_SCAN_MS)
	{
		Ctl_TickScan = 0U;
		Control_Loop10ms();
	}

	Ctl_Tick50++;
	if (Ctl_Tick50 >= CONTROL_TRACK_MS)
	{
		Ctl_Tick50 = 0U;
		Control_Loop50ms();
	}

	Ctl_Tick20++;
	if (Ctl_Tick20 >= CONTROL_SPEED_MS)
	{
		Ctl_Tick20 = 0U;
		Control_Loop20ms();
	}
}

/**
  * @brief  20ms 控制环：采样速度、速度环 PI、转向环 PI、混控、输出 PWM
  */
static void Control_Loop20ms(void)
{
	float GoalSpeed;
	float GoalSteer;
	float Left;
	float Right;

	/*20ms 采样一次的计数，换算成平均速度与差分速度*/
	Ctl_AvgSpeed = ((float)Encoder_GetSpeed(ENCODER_LEFT) + (float)Encoder_GetSpeed(ENCODER_RIGHT)) * 0.5f;
	Ctl_DiffSpeed = (float)Encoder_GetSpeed(ENCODER_LEFT) - (float)Encoder_GetSpeed(ENCODER_RIGHT);

	/*累计行程：把这一拍两轮的平均计数累加，得到走过的总计数
	  用平均值而不是两轮相加，是因为转弯时一快一慢，平均值才是车中心线走的路程
	  只在运行中累加，停下后计数归零速度也归零，不会继续长*/
	if (g_run_flag != 0U)
	{
		Ctl_DistCnt += Ctl_AvgSpeed;
	}

	/*右轮累计脉冲数：纯诊断用，用来核对"轮子转一圈到底是多少个脉冲"
	  不受运行状态限制，手拨轮子也会累加，所以在 INIT/TEST 下也能用它标定编码器*/
	Ctl_RightCount += Encoder_GetSpeed(ENCODER_RIGHT);

	/*不在测试模式就清开环值，防止切模式后残留的占空比突然窜车*/
	if (g_mode != MODE_TEST)
	{
		TestOutput_Clear();
	}

	/*不允许输出动力时：不写目标、不调 PID、不设 PWM，直接刹车*/
	if (g_run_flag == 0U)
	{
		Ctl_PWM[0] = 0;
		Ctl_PWM[1] = 0;
		Motor_Brake();
		return;
	}

	/*测试模式：绕开速度环、转向环、循迹环，直接输出开环占空比*/
	if (g_mode == MODE_TEST)
	{
		int16_t Base = (int16_t)Ctl_TestBase;
		int16_t PwmLeft = Base + (int16_t)Ctl_TestLeft;
		int16_t PwmRight = Base + (int16_t)Ctl_TestRight;

		if (PwmLeft > 100)	{PwmLeft = 100;}
		if (PwmRight > 100)	{PwmRight = 100;}

		Ctl_PWM[0] = PwmLeft;
		Ctl_PWM[1] = PwmRight;

		Motor_SetPWM(MOTOR_LEFT, Ctl_PWM[0]);
		Motor_SetPWM(MOTOR_RIGHT, Ctl_PWM[1]);
		return;
	}

	Control_GetGoal(&GoalSpeed, &GoalSteer);
	Control_RampTo(&Ctl_SpeedRamp, GoalSpeed, CONTROL_RAMP_SPEED_STEP);
	Control_RampTo(&Ctl_SteerRamp, GoalSteer, CONTROL_RAMP_STEER_STEP);

	/*速度环 PI：控平均速度*/
	SpeedPID.Target = Ctl_SpeedRamp;
	SpeedPID.Actual = Ctl_AvgSpeed;
	PID_Update(&SpeedPID);

	/*转向环 PI：控差分速度，实际值取 左 - 右*/
	SteerPID.Target = Ctl_SteerRamp;
	SteerPID.Actual = Ctl_DiffSpeed;
	PID_Update(&SteerPID);

	/*混控：平均 + 差分/2、平均 - 差分/2，实测差分正好等于转向环输出*/
	Left = SpeedPID.Out + CONTROL_MIX_SIGN * SteerPID.Out * 0.5f;
	Right = SpeedPID.Out - CONTROL_MIX_SIGN * SteerPID.Out * 0.5f;

	if (Left > CONTROL_PWM_MAX)		{Left = CONTROL_PWM_MAX;}
	if (Left < -CONTROL_PWM_MAX)	{Left = -CONTROL_PWM_MAX;}
	if (Right > CONTROL_PWM_MAX)	{Right = CONTROL_PWM_MAX;}
	if (Right < -CONTROL_PWM_MAX)	{Right = -CONTROL_PWM_MAX;}

	Ctl_PWM[0] = (int16_t)Left;
	Ctl_PWM[1] = (int16_t)Right;

	Motor_SetPWM(MOTOR_LEFT, Ctl_PWM[0]);
	Motor_SetPWM(MOTOR_RIGHT, Ctl_PWM[1]);
}

/**
  * @brief  10ms 循迹扫描：灰度采样、脱线判定、按行程停车
  * @note   终点判定已经完全不用灰度传感器：弯道上三路同时压线是常态，
  *         "三路"这个判据区分不出启停线和弯道，所以停车只用行程。
  *         停止命令发出的瞬间行程就冻结，但车还会往前滑 2~3cm，
  *         因此 StopDist 要比"A 点上的读数"小 2~3cm，具体靠实测调。
  */
static void Control_Loop10ms(void)
{
	uint8_t State;
	int16_t Error;

	Tracking_ReadAll(Sensor);
	State = Tracking_Check(Sensor);
	Error = Tracking_GetError(Sensor);

	Ctl_TrackState = State;
	Ctl_ScanError = Error;

	/*脱线保护与行程停车：只在循迹模式、正在运行时生效*/
	if ((g_state == STATE_RUNNING) && (g_run_flag != 0U) && (g_mode == MODE_TRACK))
	{
		/*脱线保护：连续脱线超过 LostMs 就停车，防止车冲出赛道*/
		if (State == TRACKING_LOST)
		{
			Ctl_LostCnt++;
			if ((uint32_t)Ctl_LostCnt * CONTROL_SCAN_MS >= (uint32_t)Ctl_LostMs)
			{
				Control_NaturalStop(STOP_LOST_LINE);
			}
		}
		else
		{
			Ctl_LostCnt = 0U;
		}

		/*行程停车：走过 StopDist 就停。滑杆填 0 表示不启用*/
		if ((Ctl_StopDistCm > 0U) &&
		    (Control_GetDistanceCm() >= (uint32_t)Ctl_StopDistCm))
		{
			Control_NaturalStop(STOP_FINISH);
		}
	}
	else
	{
		Ctl_LostCnt = 0U;
	}
}

/**
  * @brief  50ms 循迹 PD：把 10ms 扫描得到的最新偏差换算成转向环目标
  * @note   偏差无效时保持上一次的转向目标，让车继续按原方向找线
  */
static void Control_Loop50ms(void)
{
	float Err;
	float Out;

	/*循迹 PD：输出 = Kp * 偏差 + Kd * 偏差变化量，结果限幅后作为转向环目标*/
	if ((g_mode == MODE_TRACK) && (Ctl_ScanError != TRACKING_ERROR_INVALID))
	{
		Err = CONTROL_TRACK_SIGN * (float)Ctl_ScanError;
		Out = TrackPID.Kp * Err + TrackPID.Kd * (Err - Ctl_TrackLastError);
		Ctl_TrackLastError = Err;

		if (Out > TrackPID.OutMax)			{Out = TrackPID.OutMax;}
		else if (Out < TrackPID.OutMin)		{Out = TrackPID.OutMin;}

		Ctl_TrackOut = Out;
		Ctl_TrackError = Ctl_ScanError;
	}
}

/**
  * @brief  根据模式给出速度目标与转向目标
  */
static void Control_GetGoal(float *Speed, float *Steer)
{
	if (g_mode == MODE_TRACK)
	{
		*Speed = Ctl_BaseSpeed;
		*Steer = Ctl_TrackOut;
	}
	else if (g_mode == MODE_REMOTE)
	{
		int16_t SpeedCmd = (int16_t)Ctl_RemoteSpeedBase + (int16_t)Ctl_RemoteLV;

		/*滑杆给底座，摇杆在这个底座上叠加，合计再钳到 ±100*/
		if (SpeedCmd > 100)		{SpeedCmd = 100;}
		if (SpeedCmd < -100)	{SpeedCmd = -100;}

		*Speed = (float)SpeedCmd * REMOTE_SPEED_FULL / 100.0f;
		*Steer = (float)Ctl_RemoteRH * REMOTE_STEER_FULL / 100.0f;
	}
	else
	{
		*Speed = 0.0f;
		*Steer = 0.0f;
	}
}

/**
  * @brief  目标值斜坡，避免起步、切换模式时目标突变
  */
static void Control_RampTo(float *Cur, float Target, float Step)
{
	if (*Cur < Target)
	{
		*Cur += Step;
		if (*Cur > Target) {*Cur = Target;}
	}
	else if (*Cur > Target)
	{
		*Cur -= Step;
		if (*Cur < Target) {*Cur = Target;}
	}
}

/**
  * @brief  自然结束：由中断调用，只写标志并刹车，不修改 g_state
  */
static void Control_NaturalStop(StopReason Reason)
{
	g_run_flag = 0U;
	Motor_Brake();
	g_run_time_ms = HAL_GetTick() - g_run_start_tick;
	g_stop_reason = Reason;		/*最后写，主循环以此为准*/
}

/**
  * @brief  速度环复位，进入 RUNNING 时调用
  */
void SpeedLoop_ResetIntegral(void)
{
	SpeedPID.ErrorInt = 0.0f;
	SpeedPID.Error0 = 0.0f;
	SpeedPID.Error1 = 0.0f;
	SpeedPID.Actual1 = SpeedPID.Actual;
	SpeedPID.Out = 0.0f;
}

/**
  * @brief  转向环复位，进入 RUNNING 时调用
  */
void SteerLoop_ResetIntegral(void)
{
	SteerPID.ErrorInt = 0.0f;
	SteerPID.Error0 = 0.0f;
	SteerPID.Error1 = 0.0f;
	SteerPID.Actual1 = SteerPID.Actual;
	SteerPID.Out = 0.0f;
}

/**
  * @brief  循迹环复位，进入 RUNNING 时调用
  */
void TrackLoop_ResetLastError(void)
{
	Ctl_TrackLastError = 0.0f;
	Ctl_TrackOut = 0.0f;
	Ctl_LostCnt = 0U;
}

/**
  * @brief  速度目标从当前实际速度开始爬升，避免起步冲击
  */
void SpeedTarget_RampFromCurrent(void)
{
	uint32_t Primask;

	Primask = __get_PRIMASK();
	__disable_irq();
	Ctl_SpeedRamp = Ctl_AvgSpeed;
	__set_PRIMASK(Primask);
}

/**
  * @brief  转向目标从 0 开始爬升
  */
void SteerTarget_RampFromZero(void)
{
	Ctl_SteerRamp = 0.0f;
}

/**
  * @brief  蓝牙参数修改指令，主循环调用
  * @param  Name 滑杆名称
  * @param  Value 滑杆值
  * @retval 1 表示参数名已识别并写入，0 表示不认识的参数
  * @note   写 float 前关闭定时器中断，写完立即恢复
  */
uint8_t Control_SetParam(const char *Name, float Value)
{
	uint32_t Primask;

	if (Name == NULL)
	{
		return 0U;
	}

	/*遥控基础速度：0~100 的百分比，运行时也能改，不受下面的 0~99.9 增益约束*/
	if (strcmp(Name, "RemoteSpeed") == 0)
	{
		if (Value < 0.0f)	{Value = 0.0f;}
		if (Value > 100.0f)	{Value = 100.0f;}

		Primask = __get_PRIMASK();
		__disable_irq();
		Ctl_RemoteSpeedBase = (int8_t)Value;
		__set_PRIMASK(Primask);
		return 1U;
	}

	/*脱线超时单独限幅，单位是 ms，不受下面的 0~99.9 约束*/
	if (strcmp(Name, "LostMs") == 0)
	{
		if (Value < 50.0f)		{Value = 50.0f;}
		if (Value > 5000.0f)	{Value = 5000.0f;}

		Primask = __get_PRIMASK();
		__disable_irq();
		Ctl_LostMs = (uint16_t)Value;
		__set_PRIMASK(Primask);
		return 1U;
	}

	/*停车行程单独限幅，单位是 cm，0 = 不按行程停车，也不受下面的 0~99.9 约束*/
	if (strcmp(Name, "StopDist") == 0)
	{
		if (Value < 0.0f)		{Value = 0.0f;}
		if (Value > 2000.0f)	{Value = 2000.0f;}

		Primask = __get_PRIMASK();
		__disable_irq();
		Ctl_StopDistCm = (uint16_t)Value;
		__set_PRIMASK(Primask);
		return 1U;
	}

	/*基础速度是整数计数值，不做比例换算*/
	if (strcmp(Name, "BaseSpeed") == 0)
	{
		if (Value < 0.0f)	{Value = 0.0f;}
		if (Value > 99.0f)	{Value = 99.0f;}

		Primask = __get_PRIMASK();
		__disable_irq();
		Ctl_BaseSpeed = Value;
		__set_PRIMASK(Primask);
		return 1U;
	}

	/*剩下的都是增益，滑杆发整数，按 BT_GAIN_SCALE 换算成真实值*/
	Value *= BT_GAIN_SCALE;

	if (Value < 0.0f)		{Value = 0.0f;}
	if (Value > 99.99f)		{Value = 99.99f;}

	Primask = __get_PRIMASK();
	__disable_irq();

	if (strcmp(Name, "TrackKp") == 0)		{TrackPID.Kp = Value;}
	else if (strcmp(Name, "TrackKd") == 0)	{TrackPID.Kd = Value;}
	else if (strcmp(Name, "SpeedKp") == 0)	{SpeedPID.Kp = Value;}
	else if (strcmp(Name, "SpeedKi") == 0)	{SpeedPID.Ki = Value;}
	else if (strcmp(Name, "SteerKp") == 0)	{SteerPID.Kp = Value;}
	else if (strcmp(Name, "SteerKi") == 0)	{SteerPID.Ki = Value;}
	else
	{
		__set_PRIMASK(Primask);
		return 0U;
	}

	__set_PRIMASK(Primask);
	return 1U;
}

/**
  * @brief  写入遥控摇杆量，只在 MODE_REMOTE + RUNNING 时由蓝牙解析层调用
  */
void Control_SetRemote(int8_t LV, int8_t RH)
{
	uint32_t Primask;

	Primask = __get_PRIMASK();
	__disable_irq();
	Ctl_RemoteLV = LV;
	Ctl_RemoteRH = RH;
	__set_PRIMASK(Primask);
}

float Control_GetAvgSpeed(void)
{
	return Ctl_AvgSpeed;
}

float Control_GetDiffSpeed(void)
{
	return Ctl_DiffSpeed;
}

/**
  * @brief  取本次运行累计走过的实际行程
  * @retval 行程，单位 cm
  * @note   数的是编码器脉冲，不是对速度做积分，所以不会随时间漂移；
  *         误差只剩打滑和画龙这两项物理因素，约 ±3%
  */
uint32_t Control_GetDistanceCm(void)
{
	return (uint32_t)(Ctl_DistCnt * (CONTROL_MM_PER_COUNT / 10.0f));
}

/**
  * @brief  取右轮累计脉冲数，用于标定"转一圈到底多少脉冲"
  * @retval 上电（或上次清零）以来的右轮累计计数，可为负
  */
int32_t Control_GetRightCount(void)
{
	return Ctl_RightCount;
}

/**
  * @brief  清零行程与诊断计数，在 EnterRunning 里调用
  */
void Control_ResetDistance(void)
{
	Ctl_DistCnt = 0.0f;
	Ctl_RightCount = 0;
}

float Control_GetTrackError(void)
{
	return (float)Ctl_TrackError;
}

float Control_GetTrackOut(void)
{
	return Ctl_TrackOut;
}

float Control_GetBaseSpeed(void)
{
	return Ctl_BaseSpeed;
}

uint8_t Control_GetTrackState(void)
{
	return Ctl_TrackState;
}

int16_t Control_GetPWM(uint8_t n)
{
	if (n > 1U)
	{
		return 0;
	}
	return Ctl_PWM[n];
}

uint8_t Control_GetSensor(uint8_t n)
{
	if (n >= TRACKING_CHANNEL_NUM)
	{
		return 0;
	}
	return Sensor[n];
}

int32_t Control_GetWheelSpeed(uint8_t n)
{
	return Encoder_GetSpeed(n);
}

/**
  * @brief  把三个开环占空比清 0
  * @note   进 RUNNING 前、离开测试模式时都要调用，防止残留值窜车
  */
void TestOutput_Clear(void)
{
	Ctl_TestBase = 0;
	Ctl_TestLeft = 0;
	Ctl_TestRight = 0;
}

/**
  * @brief  测试模式滑杆，只在 MODE_TEST 下识别
  * @param  Name  滑杆名：TestPWM / TestL / TestR
  * @param  Value 0~100，超出直接钳位
  * @retval 1 表示是本函数负责的滑杆，0 表示不是（交给 Control_SetParam）
  */
uint8_t Control_SetTestParam(const char *Name, int Value)
{
	if (g_mode != MODE_TEST)
	{
		return 0U;
	}

	if (Value < 0)		{Value = 0;}
	if (Value > 100)	{Value = 100;}

	if (strcmp(Name, "TestPWM") == 0)	{Ctl_TestBase = (int8_t)Value;		return 1U;}
	if (strcmp(Name, "TestL") == 0)		{Ctl_TestLeft = (int8_t)Value;		return 1U;}
	if (strcmp(Name, "TestR") == 0)		{Ctl_TestRight = (int8_t)Value;		return 1U;}

	return 0U;
}

int8_t Control_GetTestBase(void)
{
	return Ctl_TestBase;
}

int8_t Control_GetTestLeft(void)
{
	return Ctl_TestLeft;
}

int8_t Control_GetTestRight(void)
{
	return Ctl_TestRight;
}
