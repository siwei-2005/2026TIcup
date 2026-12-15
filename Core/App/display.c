#include "display.h"
#include "OLED.h"
#include "app_state.h"
#include "control.h"
#include "tracking.h"

/*屏幕为 4 行 x 16 列，每个字符 8x16 点阵，软件 I2C 写 1 格约 1.4ms*/
#define DISPLAY_LINE_NUM			4U
#define DISPLAY_COL_NUM				16U

/*每轮主循环最多写几格，4 格约 5.6ms，保证不会长时间占住主循环*/
#define DISPLAY_CELLS_PER_TICK		4U

/*屏上现状与期望内容的差值缓冲，只写不一致的格*/
static char Display_Shown[DISPLAY_LINE_NUM][DISPLAY_COL_NUM];
static char Display_Target[DISPLAY_LINE_NUM][DISPLAY_COL_NUM];

/*内部函数声明*/
static void Display_BuildTest(void);

/**
  * @brief  设置某一行的目标内容，不足 16 列自动补空格（补空格即擦除旧内容）
  * @param  Line 行号，0~3
  */
static void Display_SetLine(uint8_t Line, const char *Str)
{
	uint8_t i;
	uint8_t End = 0U;

	if (Line >= DISPLAY_LINE_NUM)
	{
		return;
	}

	/*遇到字符串结束标志后，本行剩余列全部填空格，用来擦掉更早的旧内容*/
	for (i = 0U; i < DISPLAY_COL_NUM; i++)
	{
		if ((End != 0U) || (Str[i] == '\0'))
		{
			End = 1U;
			Display_Target[Line][i] = ' ';
		}
		else
		{
			Display_Target[Line][i] = Str[i];
		}
	}
}

/**
  * @brief  把数值格式化成 5 字符定宽：2 位整数 + 小数点 + 2 位小数
  * @note   例如 0.05 -> " 0.05"，2.5 -> " 2.50"，12.34 -> "12.34"
  *         先限幅再显示，绝不会把高位吞掉
  */
static void Display_PutNum2(char *Dst, float Value)
{
	int32_t V;

	V = (int32_t)(Value * 100.0f + ((Value >= 0.0f) ? 0.5f : -0.5f));

	if (V < 0)			{V = 0;}
	if (V > 9999)		{V = 9999;}

	Dst[0] = (V >= 1000) ? (char)('0' + V / 1000) : ' ';
	Dst[1] = (char)('0' + (V / 100) % 10);
	Dst[2] = '.';
	Dst[3] = (char)('0' + (V / 10) % 10);
	Dst[4] = (char)('0' + V % 10);
}

/**
  * @brief  单值参数行，例如 "KP: 2.50"
  */
static void Display_BuildParamLine(char *Dst, const char *Name, float Value)
{
	Dst[0] = Name[0];
	Dst[1] = Name[1];
	Dst[2] = ':';
	Display_PutNum2(&Dst[3], Value);
	Dst[8] = '\0';
}

/**
  * @brief  双值参数行，例如 "KP: 2.50 4.00"
  * @note   左列是速度环，右列是转向环
  */
static void Display_BuildParamPairLine(char *Dst, const char *Name, float SpeedValue, float SteerValue)
{
	Dst[0] = Name[0];
	Dst[1] = Name[1];
	Dst[2] = ':';
	Display_PutNum2(&Dst[3], SpeedValue);
	Dst[8] = ' ';
	Display_PutNum2(&Dst[9], SteerValue);
	Dst[14] = '\0';
}

/**
  * @brief  格式化时间行："TIME:" + 3 位整数 + "." + 1 位小数 + "s"
  * @param  Ms 时间，单位 ms
  * @note   0.1s 精度，最长 999.9s
  */
static void Display_BuildTime(char *Dst, uint32_t Ms)
{
	uint32_t T;
	uint32_t Ip;
	uint8_t Dec;

	T = Ms / 100U;
	if (T > 9999U)	{T = 9999U;}
	Ip = T / 10U;
	Dec = (uint8_t)(T % 10U);

	Dst[0] = 'T';
	Dst[1] = 'I';
	Dst[2] = 'M';
	Dst[3] = 'E';
	Dst[4] = ':';
	Dst[5] = (Ip >= 100U) ? (char)('0' + Ip / 100U) : ' ';
	Dst[6] = (char)('0' + (Ip / 10U) % 10U);
	Dst[7] = (char)('0' + Ip % 10U);
	Dst[8] = '.';
	Dst[9] = (char)('0' + Dec);
	Dst[10] = 's';
	Dst[11] = '\0';
}

/**
  * @brief  格式化行程行："DIST:" + 3 位整数 + "cm"
  * @param  Cm 行程，单位 cm
  * @note   最长 999cm，跑一圈约 614cm，够用
  */
static void Display_BuildDist(char *Dst, uint32_t Cm)
{
	if (Cm > 999U)	{Cm = 999U;}

	Dst[0] = 'D';
	Dst[1] = 'I';
	Dst[2] = 'S';
	Dst[3] = 'T';
	Dst[4] = ':';
	Dst[5] = (Cm >= 100U) ? (char)('0' + Cm / 100U) : ' ';
	Dst[6] = (char)('0' + (Cm / 10U) % 10U);
	Dst[7] = (char)('0' + Cm % 10U);
	Dst[8] = 'c';
	Dst[9] = 'm';
	Dst[10] = '\0';
}

/**
  * @brief  格式化速度段："V:" + 整数，从 Dst 起始位置开始写
  */
static void Display_BuildSpeedLine(char *Dst)
{
	int32_t V;

	V = (int32_t)(Control_GetBaseSpeed() + 0.5f);
	if (V < 0)		{V = 0;}
	if (V > 99)		{V = 99;}

	Dst[0] = 'V';
	Dst[1] = ':';
	if (V >= 10)
	{
		Dst[2] = (char)('0' + V / 10);
		Dst[3] = (char)('0' + V % 10);
		Dst[4] = '\0';
	}
	else
	{
		Dst[2] = (char)('0' + V);
		Dst[3] = '\0';
	}
}

/**
  * @brief  "KD: 8.00 V:20"，速度跟在 KD 后面
  */
static void Display_BuildKDVLine(char *Dst)
{
	Dst[0] = 'K';
	Dst[1] = 'D';
	Dst[2] = ':';
	Display_PutNum2(&Dst[3], TrackPID.Kd);
	Dst[8] = ' ';
	Display_BuildSpeedLine(&Dst[9]);
}

/**
  * @brief  INIT 状态界面
  * @note   循迹：第 2~4 行 KP / KI / KD，速度跟在 KD 后面
  *         遥控：第 2~4 行 KP / KI / KD，左列速度环、右列转向环
  *         空白：只有模式名
  */
static void Display_BuildInit(void)
{
	char Line[16];

	if (g_mode == MODE_TRACK)
	{
		Display_SetLine(0, "TRACK MODE");

		Display_BuildParamLine(Line, "KP", TrackPID.Kp);
		Display_SetLine(1, Line);

		Display_BuildParamLine(Line, "KI", TrackPID.Ki);
		Display_SetLine(2, Line);

		Display_BuildKDVLine(Line);
		Display_SetLine(3, Line);
	}
	else if (g_mode == MODE_REMOTE)
	{
		Display_SetLine(0, "REMOTE MODE");

		Display_BuildParamPairLine(Line, "KP", SpeedPID.Kp, SteerPID.Kp);
		Display_SetLine(1, Line);

		Display_BuildParamPairLine(Line, "KI", SpeedPID.Ki, SteerPID.Ki);
		Display_SetLine(2, Line);

		Display_BuildParamPairLine(Line, "KD", SpeedPID.Kd, SteerPID.Kd);
		Display_SetLine(3, Line);
	}
	else if (g_mode == MODE_TEST)
	{
		Display_BuildTest();
	}
	else
	{
		Display_SetLine(0, "BLANK MODE");

		Display_SetLine(1, "");
		Display_SetLine(2, "");
		Display_SetLine(3, "");
	}
}

/**
  * @brief  生成"标签 + 3 位右对齐数值"，如 "PWM   50" / "LEFT  100"
  * @note   标签固定占 5 格，数值固定占 3 格，拖动滑杆时字不会跳位
  */
static void Display_BuildTestLine(char *Dst, const char *Label, int8_t Value)
{
	uint8_t i;
	uint8_t Done = 0U;
	uint8_t V;

	for (i = 0U; i < 5U; i++)					/*标签最多 5 格，不足补空格*/
	{
		if ((Done == 0U) && (Label[i] == '\0'))
		{
			Done = 1U;
		}
		Dst[i] = (Done != 0U) ? ' ' : Label[i];
	}

	V = (Value < 0) ? 0U : (uint8_t)Value;
	if (V > 100U)	{V = 100U;}

	Dst[5] = (V >= 100U) ? (char)('0' + V / 100U) : ' ';
	Dst[6] = (V >= 10U)  ? (char)('0' + V / 10U % 10U) : ' ';
	Dst[7] = (char)('0' + V % 10U);
	Dst[8] = '\0';
}

/**
  * @brief  生成"左右轮加量合成一行"，如 "L 30 R 30"
  * @note   两个值都 3 位右对齐，拖动滑杆时字不跳位；总长 9 格
  */
static void Display_BuildLR(char *Dst, int8_t Left, int8_t Right)
{
	uint8_t V;

	V = (Left < 0) ? 0U : (uint8_t)Left;
	if (V > 100U)	{V = 100U;}

	Dst[0] = 'L';
	Dst[1] = (V >= 100U) ? '1' : ' ';
	Dst[2] = (V >= 10U)  ? (char)('0' + V / 10U % 10U) : ' ';
	Dst[3] = (char)('0' + V % 10U);

	Dst[4] = ' ';

	V = (Right < 0) ? 0U : (uint8_t)Right;
	if (V > 100U)	{V = 100U;}

	Dst[5] = 'R';
	Dst[6] = (V >= 100U) ? '1' : ' ';
	Dst[7] = (V >= 10U)  ? (char)('0' + V / 10U % 10U) : ' ';
	Dst[8] = (char)('0' + V % 10U);

	Dst[9] = '\0';
}

/**
  * @brief  生成 8 路灰度原始读数，如 "10011000"，第 0 路在最左
  * @note   1 = 识别到黑线。这里显示的是未经任何滤波的采样值，
  *         用来判断阈值是否合适、有没有单路误触发
  */
static void Display_BuildSensor(char *Dst)
{
	uint8_t i;

	for (i = 0U; i < TRACKING_CHANNEL_NUM; i++)
	{
		Dst[i] = (Control_GetSensor(i) != 0U) ? '1' : '0';
	}
	Dst[TRACKING_CHANNEL_NUM] = '\0';
}

/**
  * @brief  格式化右轮累计脉冲行："R:" + 符号位 + 6 位右对齐整数
  * @note   例如 1061 -> "R:   1061"，最长 10 字符
  */
static void Display_BuildRightCount(char *Dst)
{
	int32_t V;
	uint8_t i;

	V = Control_GetRightCount();

	Dst[0] = 'R';
	Dst[1] = ':';

	if (V < 0)
	{
		Dst[2] = '-';
		V = -V;
	}
	else
	{
		Dst[2] = ' ';
	}

	for (i = 0U; i < 6U; i++)
	{
		Dst[8U - i] = (char)('0' + (V % 10));
		V /= 10;
	}

	/*高位多余的 0 换成空格，只保留最低位那一个 0*/
	for (i = 3U; i < 8U; i++)
	{
		if (Dst[i] != '0')	{break;}
		Dst[i] = ' ';
	}

	Dst[9] = '\0';
}

/**
  * @brief  测试模式界面：三个开环滑杆 + 8 路灰度原始读数
  * @note   运行中第 1 行显示右轮累计脉冲数，用来标定"轮子转一圈是多少个脉冲"：
  *         手拨右轮整好一圈，看这个数就行
  */
static void Display_BuildTest(void)
{
	char Line[16];
	if (g_state==STATE_RUNNING)
	{
		Display_BuildRightCount(Line);
		Display_SetLine(0, Line);
	}
	else
	{
		Display_SetLine(0, "TEST MODE");
	}
	

	Display_BuildTestLine(Line, "PWM", Control_GetTestBase());
	Display_SetLine(1, Line);

	Display_BuildLR(Line, Control_GetTestLeft(), Control_GetTestRight());
	Display_SetLine(2, Line);

	Display_BuildSensor(Line);
	Display_SetLine(3, Line);
}

/**
  * @brief  RUNNING 状态界面
  * @note   运行中只留"运行中"和计时，其余参数行全部清空，
  *         进入 RUNNING 时多写约 45 格（≈63ms），分成十几轮主循环完成
  */
static void Display_BuildRunning(void)
{
	char Line[16];

	/*测试模式：屏幕只显示三个开环滑杆的值*/
	if (g_mode == MODE_TEST)
	{
		Display_BuildTest();
		return;
	}

	Display_SetLine(0, "RUNNING");
	Display_BuildTime(Line, HAL_GetTick() - g_run_start_tick);
	Display_SetLine(1, Line);

	Display_SetLine(2, "");
	if (g_mode == MODE_TRACK)
	{
		for (uint8_t i = 0U; i < TRACKING_CHANNEL_NUM; i++)
		{
			Display_Target[2][i] = (Control_GetSensor(i) ? '1' : '0');
		}
	}

	/*第 4 行实时显示已跑行程，用来标定赛道长度*/
	Display_BuildDist(Line, Control_GetDistanceCm());
	Display_SetLine(3, Line);
}

/**
  * @brief  END 状态界面
  * @note   第 1 行运行结束，第 2 行锁存时间，第 3 行原因，第 4 行最终行程
  */
static void Display_BuildEnd(void)
{
	char Line[16];

	Display_SetLine(0, "FINISHED");

	Display_BuildTime(Line, g_run_time_ms);
	Display_SetLine(1, Line);

	switch (g_stop_reason)
	{
		case STOP_FINISH:
			Display_SetLine(2, "REACH GOAL");
			break;

		case STOP_LOST_LINE:
			Display_SetLine(2, "LOST LINE");
			Display_SetLine(3, "");
			break;

		case STOP_MANUAL:
			Display_SetLine(2, "MANUAL");
			break;

		case STOP_TIMEOUT:
			Display_SetLine(2, "TIMEOUT");
			break;

		default:
			Display_SetLine(2, "");
			break;
	}

	/*第 4 行显示最终行程，用于复盘标定*/
	Display_BuildDist(Line, Control_GetDistanceCm());
	Display_SetLine(3, Line);
}

/**
  * @brief  显示初始化，在 OLED_Init() 之后调用
  * @note   OLED_Init() 末尾已经清屏，这里只把"屏上现状"同步成全空格
  */
void Display_Init(void)
{
	uint8_t i;
	uint8_t j;

	for (i = 0U; i < DISPLAY_LINE_NUM; i++)
	{
		for (j = 0U; j < DISPLAY_COL_NUM; j++)
		{
			Display_Shown[i][j] = ' ';
			Display_Target[i][j] = ' ';
		}
	}

	Display_Refresh();
}

/**
  * @brief  按当前状态生成整屏目标内容，主循环每轮调用
  */
void Display_Refresh(void)
{
	switch (g_state)
	{
		case STATE_INIT:
			Display_BuildInit();
			break;

		case STATE_RUNNING:
			Display_BuildRunning();
			break;

		case STATE_END:
			Display_BuildEnd();
			break;

		default:
			break;
	}
}

/**
  * @brief  显示刷新，每轮最多写 DISPLAY_CELLS_PER_TICK 格就返回
  * @note   只写"目标"与"屏上现状"不一致的格；变短的行由补空格自动擦除
  */
void Display_Tick(void)
{
	uint8_t Line;
	uint8_t Col;
	uint8_t n = 0U;

	for (Line = 0U; Line < DISPLAY_LINE_NUM; Line++)
	{
		for (Col = 0U; Col < DISPLAY_COL_NUM; Col++)
		{
			if (Display_Shown[Line][Col] != Display_Target[Line][Col])
			{
				OLED_ShowChar((uint8_t)(Line + 1U), (uint8_t)(Col + 1U), Display_Target[Line][Col]);
				Display_Shown[Line][Col] = Display_Target[Line][Col];

				n++;
				if (n >= DISPLAY_CELLS_PER_TICK)
				{
					return;
				}
			}
		}
	}
}