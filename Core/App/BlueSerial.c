#include "BlueSerial.h"
#include "control.h"
#include "usart.h"
#include <stdio.h>
#include <stdarg.h>
#include "Encoder.h"
#include "Control.h"
#include "PID.h"

char BlueSerial_RxPacket[100];
uint8_t BlueSerial_RxFlag;

static uint8_t RxState = 0;
static uint8_t pRxPacket = 0;
static uint8_t BlueSerial_RxData = 0;

void BlueSerial_Init(void)
{
	RxState = 0;
	pRxPacket = 0;
	BlueSerial_RxFlag = 0;

	HAL_UART_Receive_IT(&huart2, &BlueSerial_RxData, 1);
}

void BlueSerial_SendByte(uint8_t Byte)
{
	HAL_UART_Transmit(&huart2, &Byte, 1, HAL_MAX_DELAY);
}

void BlueSerial_SendArray(uint8_t *Array, uint16_t Length)
{
	HAL_UART_Transmit(&huart2, Array, Length, HAL_MAX_DELAY);
}

void BlueSerial_SendString(char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i ++)
	{
		BlueSerial_SendByte(String[i]);
	}
}

uint32_t BlueSerial_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;
	while (Y --)
	{
		Result *= X;
	}
	return Result;
}

void BlueSerial_SendNumber(uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i ++)
	{
		BlueSerial_SendByte(Number / BlueSerial_Pow(10, Length - i - 1) % 10 + '0');
	}
}

void BlueSerial_Printf(char *format, ...)
{
	char String[100];
	va_list arg;
	va_start(arg, format);
	vsprintf(String, format, arg);
	va_end(arg);
	BlueSerial_SendString(String);
}

/*====================== 蓝牙监控（原 testPrint 升级版）======================
  用法：滑杆发 [slider,MonSel,值]，0~9 选预设，0 表示关闭，
        换值时下一帧就生效，任何状态（含 RUNNING）都能改，不用重启。

  ★ 打印表：MonSel 与打印内容的对应关系
  ┌──────┬──────┬────────────────────────────────────────────┐
  │MonSel│通道数│ 打印内容                                   │
  ├──────┼──────┼────────────────────────────────────────────┤
  │  0   │  -   │ 关闭，串口一个字节都不发                   │
  │  1   │  2   │ 速度目标、速度实际          （默认，调速度环）│
  │  2   │  3   │ 速度目标、速度实际、速度输出               │
  │  3   │  2   │ 转向目标、转向实际          （调转向环）    │
  │  4   │  3   │ 转向目标、转向实际、转向输出               │
  │  5   │  2   │ 循迹偏差、循迹输出          （调循迹环）    │
  │  6   │  2   │ 左 PWM、右 PWM              （看真实输出）  │
  │  7   │  2   │ 左速度、右速度              （测试模式用）  │
  │  8   │  4   │ 速度目标、速度实际、转向目标、转向实际      │
  │  9   │ 12   │ 全部通道                                    │
  └──────┴──────┴────────────────────────────────────────────┘

  ★ 打印的数值一律 ×10（nano 库不支持 %f），看的时候除以 10。
    通道编号与取值：
     编号   内容        取值                      单位
      0    速度目标    SpeedPID.Target   ×10     计数/20ms
      1    速度实际    SpeedPID.Actual   ×10     计数/20ms
      2    速度输出    SpeedPID.Out      ×10     占空比 %
      3    转向目标    SteerPID.Target   ×10     差分计数/20ms
      4    转向实际    SteerPID.Actual   ×10     差分计数/20ms
      5    转向输出    SteerPID.Out      ×10     差分占空比 %
      6    循迹偏差    Control_GetTrackError() ×10   权重 −7~+7
      7    循迹输出    Control_GetTrackOut()   ×10   差分目标
      8    左 PWM      Control_GetPWM(0)       ×10   占空比 %
      9    右 PWM      Control_GetPWM(1)       ×10   占空比 %
     10    左速度      Control_GetWheelSpeed(0) ×10  计数/20ms
     11    右速度      Control_GetWheelSpeed(1) ×10  计数/20ms

  ★ 发送周期 = 30 + 12 × 通道数（ms），通道越多发得越慢，自动避开串口堵塞。
=========================================================================*/

#define MON_CH_NUM		12U
#define MON_BIT(n)		((uint16_t)1U << (n))

/*预设表：每个 MonSel 对应一组通道*/
static const uint16_t MonPreset[10] =
{
	0U,															/*0 关闭*/
	MON_BIT(0)  | MON_BIT(1),									/*1 速度目标+实际*/
	MON_BIT(0)  | MON_BIT(1)  | MON_BIT(2),						/*2 速度目标+实际+输出*/
	MON_BIT(3)  | MON_BIT(4),									/*3 转向目标+实际*/
	MON_BIT(3)  | MON_BIT(4)  | MON_BIT(5),						/*4 转向目标+实际+输出*/
	MON_BIT(6)  | MON_BIT(7),									/*5 循迹偏差+输出*/
	MON_BIT(8)  | MON_BIT(9),									/*6 左右 PWM*/
	MON_BIT(10) | MON_BIT(11),									/*7 左右速度*/
	MON_BIT(0)  | MON_BIT(1)  | MON_BIT(3)  | MON_BIT(4),		/*8 速度+转向*/
	MON_BIT(0)  | MON_BIT(1)  | MON_BIT(2)  | MON_BIT(3)  |
	MON_BIT(4)  | MON_BIT(5)  | MON_BIT(6)  | MON_BIT(7)  |
	MON_BIT(8)  | MON_BIT(9)  | MON_BIT(10) | MON_BIT(11),		/*9 全部*/
};

static volatile uint32_t MonMs;		/*1ms 计数，TIM1 中断里累加*/
static uint32_t MonLast;			/*上次发送时刻*/
static uint8_t MonSel = 1U;			/*默认 1：速度目标+实际*/

void BlueSerial_tick(void)
{
	MonMs++;
}

void BlueSerial_SetMonitor(uint8_t Sel)
{
	if (Sel > 9U)
	{
		Sel = 0U;
	}

	MonSel = Sel;
}

uint8_t BlueSerial_GetMonitor(void)
{
	return MonSel;
}

/*取单个通道的值，全部 ×10*/
static int32_t Mon_Value(uint8_t ch)
{
	switch (ch)
	{
		case 0:		return (int32_t)(SpeedPID.Target * 10.0f);
		case 1:		return (int32_t)(SpeedPID.Actual * 10.0f);
		case 2:		return (int32_t)(SpeedPID.Out * 10.0f);
		case 3:		return (int32_t)(SteerPID.Target * 10.0f);
		case 4:		return (int32_t)(SteerPID.Actual * 10.0f);
		case 5:		return (int32_t)(SteerPID.Out * 10.0f);
		case 6:		return (int32_t)(Control_GetTrackError() * 10.0f);
		case 7:		return (int32_t)(Control_GetTrackOut() * 10.0f);
		case 8:		return (int32_t)Control_GetPWM(0) * 10;
		case 9:		return (int32_t)Control_GetPWM(1) * 10;
		case 10:	return Control_GetWheelSpeed(0) * 10;
		case 11:	return Control_GetWheelSpeed(1) * 10;
		default:	return 0;
	}
}

void BlueSerial_MonitorTick(void)
{
	char Frame[120];
	uint16_t Mask;
	uint16_t Len;
	uint8_t Count = 0U;
	uint8_t i;

	if (MonSel == 0U)
	{
		return;
	}

	Mask = MonPreset[MonSel];

	for (i = 0U; i < MON_CH_NUM; i++)
	{
		if ((Mask & MON_BIT(i)) != 0U)
		{
			Count++;
		}
	}

	if (Count == 0U)
	{
		return;
	}

	/*周期 = 30 + 12×通道数，帧越长发得越慢*/
	if ((uint32_t)(MonMs - MonLast) < (uint32_t)(30U + 12U * Count))
	{
		return;
	}
	MonLast = MonMs;

	Len = (uint16_t)sprintf(Frame, "[plot");

	for (i = 0U; i < MON_CH_NUM; i++)
	{
		if ((Mask & MON_BIT(i)) != 0U)
		{
			Len += (uint16_t)sprintf(&Frame[Len], ",%ld", (long)Mon_Value(i));
		}
	}

	sprintf(&Frame[Len], "]\r\n");

	BlueSerial_SendString(Frame);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART2)
	{
		uint8_t RxData = BlueSerial_RxData;

		if (RxState == 0)
		{
			if (RxData == '[' && BlueSerial_RxFlag == 0)
			{
				RxState = 1;
				pRxPacket = 0;
			}
		}
		else if (RxState == 1)
		{
			if (RxData == ']')
			{
				RxState = 0;
				BlueSerial_RxPacket[pRxPacket] = '\0';
				BlueSerial_RxFlag = 1;
			}
			else
			{
				BlueSerial_RxPacket[pRxPacket] = RxData;
				pRxPacket ++;
			}
		}

		HAL_UART_Receive_IT(&huart2, &BlueSerial_RxData, 1);
	}
}