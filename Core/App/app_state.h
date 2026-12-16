#ifndef __APP_STATE_H
#include "main.h"

#define __APP_STATE_H


#include "key.h"



/*系统状态*/
typedef enum
{
	STATE_INIT = 0,
	STATE_RUNNING,
	STATE_END,
} SysState;

/*系统模式*/
typedef enum
{
	MODE_TRACK = 0,
	MODE_REMOTE,
	MODE_TEST,			/*测试模式：绕开所有 PID，直接用滑杆给开环占空比*/
	MODE_COUNT,			/*模式个数，不是模式，只给按键取模用*/
} SysMode;

/*结束原因*/
typedef enum
{
	STOP_NONE = 0,
	STOP_FINISH,
	STOP_LOST_LINE,
	STOP_MANUAL,
	STOP_TIMEOUT,
} StopReason;

/*键值：物理按键与蓝牙按键共用同一套键值*/
#define KEY_SWITCH		KEY_SW1		/*1：切换键*/
#define KEY_EXEC		KEY_SW2		/*2：执行键*/
#define KEY_EXIT		KEY_SW4		/*4：退出键*/

/*全局状态量，中断与主循环共享，全部 volatile*/
extern volatile SysState g_state;
extern volatile SysMode g_mode;
extern volatile uint8_t g_run_flag;
extern volatile StopReason g_stop_reason;
extern volatile uint32_t g_run_start_tick;
extern volatile uint32_t g_run_time_ms;

void EnterRunning(void);
void StateMachine_HandleKey(uint8_t Key);
void StateMachine_Tick(void);

#endif
