#include "encoder.h"
#include "tim.h"

#define ENCODER_SAMPLE_MS     20

static int32_t Encoder_LastCount[2];
static volatile int32_t Encoder_Speed[2];
static uint32_t Encoder_Tick;

uint16_t Encoder_ReadCount(uint8_t n)
{
	TIM_HandleTypeDef *htim;

	htim = (n == ENCODER_LEFT) ? &htim4 : &htim3;
	return (uint16_t)__HAL_TIM_GET_COUNTER(htim);
}

void Encoder_Init(void)
{
	Encoder_LastCount[ENCODER_LEFT]  = Encoder_ReadCount(ENCODER_LEFT);
	Encoder_LastCount[ENCODER_RIGHT] = Encoder_ReadCount(ENCODER_RIGHT);
	Encoder_Speed[ENCODER_LEFT]  = 0;
	Encoder_Speed[ENCODER_RIGHT] = 0;
	Encoder_Tick = 0;

	HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
}

void Encoder_Update(void)
{
	uint16_t NowCount;

	Encoder_Tick++;
	if (Encoder_Tick < ENCODER_SAMPLE_MS)
	{
		return;
	}
	Encoder_Tick = 0;

	NowCount = Encoder_ReadCount(ENCODER_LEFT);
	Encoder_Speed[ENCODER_LEFT] = (int16_t)(uint16_t)(NowCount - (uint16_t)Encoder_LastCount[ENCODER_LEFT]);
	Encoder_LastCount[ENCODER_LEFT] = NowCount;

	NowCount = Encoder_ReadCount(ENCODER_RIGHT);
	Encoder_Speed[ENCODER_RIGHT] = (int16_t)(uint16_t)(NowCount - (uint16_t)Encoder_LastCount[ENCODER_RIGHT]);
	Encoder_LastCount[ENCODER_RIGHT] = NowCount;
}

int32_t Encoder_GetSpeed(uint8_t n)
{
	if (n > ENCODER_RIGHT)
	{
		return 0;
	}
	return Encoder_Speed[n];
}