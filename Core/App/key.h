#ifndef __KEY_H
#define __KEY_H

#include "main.h"

#define KEY_SW1     1
#define KEY_SW2     2
#define KEY_SW4     4


void Key_Init(void);
void Key_Tick(void);
uint8_t Key_GetState(void);
uint8_t Key_GetNum(void);

#endif