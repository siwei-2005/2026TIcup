#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"
#include "tim.h"

#define MOTOR_LEFT     0
#define MOTOR_RIGHT    1

void Motor_Init(void);
void Motor_SetPWM(uint8_t n, int16_t PWM);
void Motor_Brake(void);

#endif