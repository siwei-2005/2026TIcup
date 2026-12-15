#ifndef __TRACKING_H
#define __TRACKING_H

#include "main.h"

#define TRACKING_CHANNEL_NUM    8
#define TRACKING_END_NUM        4

#define TRACKING_RUN            0
#define TRACKING_STOP           1
#define TRACKING_LOST           2

/*8 路全部没有信号时，偏差无意义，返回该值*/
#define TRACKING_ERROR_INVALID  (-999)

uint8_t Tracking_Check(const uint8_t *Sensor);

void Tracking_Init(void);
void Tracking_ReadAll(uint8_t *Sensor);
int16_t Tracking_GetError(const uint8_t *Sensor);

#endif