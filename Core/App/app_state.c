#include "app_state.h"
#include "control.h"
#include "display.h"
#include "motor.h"

/*全局状态量，中断只读，主循环负责写*/
volatile SysState g_state = STATE_INIT;
volatile SysMode g_mode = MODE_TRACK;
volatile uint8_t g_run_flag = 0U;
volatile StopReason g_stop_reason = STOP_NONE;
volatile uint32_t g_run_start_tick = 0U;
volatile uint32_t g_run_time_ms = 0U;

/**
  * @brief  进入 RUNNING 前的统一清理
  * @note   所有进入 RUNNING 的路径都必须调用本函数，不得各自写清理逻辑
  */
void EnterRunning(void)
{
	g_stop_reason = STOP_NONE;
	g_run_start_tick = HAL_GetTick();
	g_run_time_ms = 0U;
	Control_ResetDistance();

	SpeedLoop_ResetIntegral();
	SteerLoop_ResetIntegral();
	TrackLoop_ResetLastError();

	/*测试模式的开环占空比也要清 0，否则一进 RUNNING 车就窜出去*/
	TestOutput_Clear();

	SpeedTarget_RampFromCurrent();
	SteerTarget_RampFromZero();

	g_run_flag = 1U;
}

/**
  * @brief  运行中的手动终止
  * @note   先停输出并刹车，最后写 g_stop_reason，主循环以 g_stop_reason 为准
  */
static void StateMachine_StopManual(void)
{
	g_run_flag = 0U;
	Motor_Brake();
	g_stop_reason = STOP_MANUAL;
	g_run_time_ms = HAL_GetTick() - g_run_start_tick;
	g_state = STATE_END;
	Display_Refresh();
}

/**
  * @brief  按键处理，只在主循环上下文调用
  * @param  Key 键值 1/2/4，物理按键与蓝牙按键完全同权
  */
void StateMachine_HandleKey(uint8_t Key)
{
	switch (g_state)
	{
		case STATE_INIT:
			switch (Key)
			{
				case KEY_SWITCH:						/*切换键：下一个模式，状态保持 INIT*/
					g_mode = (SysMode)((g_mode + 1U) % MODE_COUNT);
					Display_Refresh();
					break;

				case KEY_EXEC:							/*执行键：进入 RUNNING*/
					EnterRunning();
					g_state = STATE_RUNNING;
					Display_Refresh();
					break;

				case KEY_EXIT:							/*退出键：忽略*/
					break;

				default:
					break;
			}
			break;

		case STATE_RUNNING:
			switch (Key)
			{
				case KEY_SWITCH:						/*切换键：终止运行进 END，不切模式*/
					StateMachine_StopManual();
					break;

				case KEY_EXEC:							/*执行键：原地重启，状态保持 RUNNING*/
					g_run_flag = 0U;
					Motor_Brake();
					EnterRunning();
					g_state = STATE_RUNNING;
					Display_Refresh();
					break;

				case KEY_EXIT:							/*退出键：终止运行进 END*/
					StateMachine_StopManual();
					break;

				default:
					break;
			}
			break;

		case STATE_END:
			switch (Key)
			{
				case KEY_SWITCH:						/*切换键：忽略*/
					break;

				case KEY_EXEC:							/*执行键：重新跑*/
					EnterRunning();
					g_state = STATE_RUNNING;
					Display_Refresh();
					break;

				case KEY_EXIT:							/*退出键：回 INIT，清原因、清显示、参数保留*/
					g_stop_reason = STOP_NONE;
					g_state = STATE_INIT;
					Display_Refresh();
					break;

				default:
					break;
			}
			break;

		default:
			break;
	}
}

/**
  * @brief  状态机轮询，主循环每轮调用一次
  * @note   自然结束由中断置 g_stop_reason，这里只把状态改为 END 并刷新显示
  */
void StateMachine_Tick(void)
{
	if ((g_state == STATE_RUNNING) && (g_stop_reason != STOP_NONE))
	{
		g_state = STATE_END;
		Display_Refresh();
	}
}