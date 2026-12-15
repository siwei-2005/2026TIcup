#ifndef __BLUE_SERIAL_H
#define __BLUE_SERIAL_H

#include "main.h"

extern char BlueSerial_RxPacket[];
extern uint8_t BlueSerial_RxFlag;

void BlueSerial_Init(void);
void BlueSerial_SendByte(uint8_t Byte);
void BlueSerial_SendArray(uint8_t *Array, uint16_t Length);
void BlueSerial_SendString(char *String);
void BlueSerial_SendNumber(uint32_t Number, uint8_t Length);
void BlueSerial_Printf(char *format, ...);

void BlueSerial_tick(void);					/*1ms 调一次，只累加监控计时*/

void BlueSerial_SetMonitor(uint8_t Sel);	/*0=关闭，1~9=预设，见 BlueSerial.c 顶部打印表*/
uint8_t BlueSerial_GetMonitor(void);
void BlueSerial_MonitorTick(void);			/*主循环每轮调用，内部自己节流*/

#endif