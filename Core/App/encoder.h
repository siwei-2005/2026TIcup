#ifndef __ENCODER_H
#define __ENCODER_H

#include "main.h"

#define ENCODER_LEFT      0
#define ENCODER_RIGHT     1

uint16_t Encoder_ReadCount(uint8_t n);
void Encoder_Init(void);
void Encoder_Update(void);
int32_t Encoder_GetSpeed(uint8_t n);

#endif