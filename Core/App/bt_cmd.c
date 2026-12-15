#include "bt_cmd.h"
#include "BlueSerial.h"
#include "app_state.h"
#include "control.h"
#include "display.h"

#include <stdlib.h>
#include <string.h>

/*调试用：把收到的每一帧原样回发到接收区，确认小程序到底发了什么
  平时保持 0，排查蓝牙问题时临时改成 1*/
#define BT_ECHO_PACKET		0

/*江协小程序按键包：按下 [key,名称,down]，松开 [key,名称,up]
  勾选“数据包使用短格式”时变成 [k,名称,d] / [k,名称,u]
  这里只在“按下”时触发，避免一次按键触发两次*/
static uint8_t Bt_IsPress(const char *Action)
{
	if (Action == NULL)					{return 1U;}
	if (strcmp(Action, "down") == 0)	{return 1U;}
	if (strcmp(Action, "d") == 0)		{return 1U;}
	if (strcmp(Action, "0") == 0)		{return 1U;}

	return 0U;
}

/*摇杆数值限幅到 -100~100，防止小程序把最大值改大后溢出成反方向*/
static int8_t Bt_Clamp100(const char *Str)
{
	int v = atoi(Str);

	if (v > 100)	{v = 100;}
	if (v < -100)	{v = -100;}

	return (int8_t)v;
}

/**
  * @brief  蓝牙数据包解析与分流，主循环每轮调用一次
  * @note   数据包格式（方括号为帧头帧尾，不在 RxPacket 内）：
  *         [key,SW1,down] / [k,SW1,d]
  *         [slider,TrackKp,250] / [s,TrackKp,250]
  *         [joystick,左横,左纵,右横,右纵] / [j,左横,左纵,右横,右纵]
  */
void BtCmd_Process(void)
{
	char *Tag;
	char *Name;
	char *Value;

	if (BlueSerial_RxFlag == 0U)
	{
		return;
	}

#if (BT_ECHO_PACKET != 0)
	/*strtok 会把逗号改成结束符，所以回显必须放在解析之前*/
	BlueSerial_Printf("[rx,%s]\r\n", BlueSerial_RxPacket);
#endif

	Tag = strtok(BlueSerial_RxPacket, ",");

	if (Tag != NULL)
	{
		if ((strcmp(Tag, "key") == 0) || (strcmp(Tag, "k") == 0))
		{
			/*第一类：按键控制指令，任何状态都有效*/
			Name = strtok(NULL, ",");
			Value = strtok(NULL, ",");

			if ((Name != NULL) && (Bt_IsPress(Value) != 0U))
			{
				uint8_t Key = 0U;

				if (strcmp(Name, "SW1") == 0)		{Key = KEY_SWITCH;}
				else if (strcmp(Name, "SW2") == 0)	{Key = KEY_EXEC;}
				else if (strcmp(Name, "SW4") == 0)	{Key = KEY_EXIT;}

				if (Key != 0U)
				{
					StateMachine_HandleKey(Key);
				}
			}
		}
		else if ((strcmp(Tag, "slider") == 0) || (strcmp(Tag, "s") == 0))
		{
			Name = strtok(NULL, ",");
			Value = strtok(NULL, ",");

			if ((Name != NULL) && (Value != NULL))
			{
				if (strcmp(Name, "MonSel") == 0)
				{
					/*监控选择：任何状态都有效，切了下一帧就生效*/
					BlueSerial_SetMonitor((uint8_t)atoi(Value));
					Display_Refresh();
				}
				else if (Control_SetTestParam(Name, atoi(Value)) != 0U)
				{
					/*测试模式三个开环滑杆，只在 MODE_TEST 下被识别，RUNNING 也能改*/
					Display_Refresh();
				}
				else if (strcmp(Name, "RemoteSpeed") == 0)
				{
					/*遥控基础速度：任何状态都有效，运行时也能改，值会一直保留*/
					Control_SetParam(Name, (float)atof(Value));
					Display_Refresh();
				}
				else if (g_state != STATE_RUNNING)
				{
					Control_SetParam(Name, (float)atof(Value));

					if (g_state == STATE_INIT)
					{
						Display_Refresh();
					}
				}
			}
		}
		else if ((strcmp(Tag, "joystick") == 0) || (strcmp(Tag, "j") == 0))
		{
			/*第二类：遥控指令，只在 MODE_REMOTE + RUNNING 生效，其他情况丢弃*/
			char *Field[4];
			uint8_t Num = 0U;

			while (Num < 4U)
			{
				char *p = strtok(NULL, ",");

				if (p == NULL)
				{
					break;
				}

				Field[Num] = p;
				Num++;
			}

			if ((g_mode == MODE_REMOTE) && (g_state == STATE_RUNNING))
			{
				int8_t LY = 0;
				int8_t RX = 0;

				if (Num >= 4U)
				{
					/*[joystick,左横,左纵,右横,右纵]
					  只认左摇杆纵向控前后、右摇杆横向控左右，
					  左摇杆横向和右摇杆纵向直接忽略*/
					LY = Bt_Clamp100(Field[1]);
					RX = Bt_Clamp100(Field[2]);
				}
				else if (Num >= 2U)
				{
					/*单摇杆兜底：只要第 2 个纵向控前后*/
					LY = Bt_Clamp100(Field[1]);
				}

				Control_SetRemote(LY, RX);
			}
		}
	}

	/*处理完必须清标志，否则后续数据包全部被丢弃*/
	BlueSerial_RxFlag = 0U;
}