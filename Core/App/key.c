#include "key.h"
#include "gpio.h"

volatile uint8_t Key_Num;

void Key_Init(void)
{
	Key_Num = 0;
}

uint8_t Key_GetNum(void)
{
	uint8_t Temp;

	if (Key_Num)
	{
		Temp = Key_Num;
		Key_Num = 0;
		return Temp;
	}
	return 0;
}

uint8_t Key_GetState(void)
{
	if (HAL_GPIO_ReadPin(sw1_GPIO_Port, sw1_Pin) == GPIO_PIN_RESET)
	{
		return KEY_SW1;
	}
	if (HAL_GPIO_ReadPin(sw2_GPIO_Port, sw2_Pin) == GPIO_PIN_RESET)
	{
		return KEY_SW2;
	}
	if (HAL_GPIO_ReadPin(sw4_GPIO_Port, sw4_Pin) == GPIO_PIN_RESET)
	{
		return KEY_SW4;
	}
	return 0;
}

void Key_Tick(void)
{
	static uint8_t Count;
	static uint8_t CurrState, PrevState;

	Count++;
	if (Count >= 20)
	{
		Count = 0;

		PrevState = CurrState;
		CurrState = Key_GetState();

		if (CurrState == 0 && PrevState != 0)
		{
			Key_Num = PrevState;
		}
	}
}