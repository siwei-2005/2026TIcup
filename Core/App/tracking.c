#include "tracking.h"
#include "gpio.h"

#define TRACKING_SETTLE_US      1
#define TRACKING_SAMPLE_NUM     5

static const int16_t Tracking_Weight[TRACKING_CHANNEL_NUM] = {-7, -5, -3, -1, 1, 3, 5, 7};

static void Tracking_DelayUs(uint32_t us)
{
	uint32_t i;

	for (i = 0; i < us * 72; i++)
	{
		__NOP();
	}
}

void Tracking_Init(void)
{
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
	Tracking_DelayUs(TRACKING_SETTLE_US);
}

void Tracking_ReadAll(uint8_t *Sensor)
{
	uint8_t Channel;
	uint8_t i;
	uint8_t Sample;

	for (Channel = 0; Channel < TRACKING_CHANNEL_NUM; Channel++)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, (Channel & 0x04) ? GPIO_PIN_SET : GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, (Channel & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, (Channel & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET);
		Tracking_DelayUs(TRACKING_SETTLE_US);

		Sample = 0;
		for(i = 0; i < TRACKING_SAMPLE_NUM; i++)
		{
			Sample |= (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_SET) ? 1 : 0;
		}
		Sensor[Channel] = Sample;
	}
}

int16_t Tracking_GetError(const uint8_t *Sensor)
{
	uint8_t Channel;
	int32_t Sum = 0;
	int32_t WeightSum = 0;

	for (Channel = 0; Channel < TRACKING_CHANNEL_NUM; Channel++)
	{
		if (Sensor[Channel])
		{
			Sum += Tracking_Weight[Channel];
			WeightSum++;
		}
	}

	/*一路都没有信号时不能除，否则中断里会触发除零异常*/
	if (WeightSum == 0)
	{
		return TRACKING_ERROR_INVALID;
	}

	return (int16_t)(Sum / WeightSum);
}

uint8_t Tracking_Check(const uint8_t *Sensor)
{
	uint8_t Channel;
	uint8_t ActiveNum = 0;

	for (Channel = 0; Channel < TRACKING_CHANNEL_NUM; Channel++)
	{
		if (Sensor[Channel])
		{
			ActiveNum++;
		}
	}

	if (ActiveNum == 0)
	{
		return TRACKING_LOST;
	}
	if (ActiveNum >= TRACKING_END_NUM)
	{
		return TRACKING_STOP;
	}
	return TRACKING_RUN;
}

