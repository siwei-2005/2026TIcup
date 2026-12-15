#ifndef __CONTROL_H
#define __CONTROL_H

#include "main.h"
#include "PID.h"

/*三个控制环的 PID 结构体变量，参数默认全 0，由用户逐个整定*/
extern PID_t SpeedPID;		/*速度环：PI，控平均速度，输出平均 PWM*/
extern PID_t SteerPID;		/*转向环：PI，控差分速度，输出差分 PWM*/
extern PID_t TrackPID;		/*循迹环：PD，控灰度偏差，输出转向目标*/

void Control_Init(void);
void Control_Tick(void);					/*1ms 调一次，内部做 20ms / 50ms 分频*/

void SpeedLoop_ResetIntegral(void);
void SteerLoop_ResetIntegral(void);
void TrackLoop_ResetLastError(void);
void SpeedTarget_RampFromCurrent(void);
void SteerTarget_RampFromZero(void);

uint8_t Control_SetParam(const char *Name, float Value);	/*返回 1 表示已识别*/
void Control_SetRemote(int8_t LV, int8_t RH);

/*测试模式：三个开环占空比（0~100），左 = 基 + 左加，右 = 基 + 右加，超 100 钳位*/
uint8_t Control_SetTestParam(const char *Name, int Value);	/*返回 1 表示已识别*/
void TestOutput_Clear(void);								/*三个开环值全部清 0*/
int8_t Control_GetTestBase(void);
int8_t Control_GetTestLeft(void);
int8_t Control_GetTestRight(void);

float Control_GetAvgSpeed(void);
float Control_GetDiffSpeed(void);
float Control_GetTrackError(void);
float Control_GetTrackOut(void);
float Control_GetBaseSpeed(void);
uint32_t Control_GetDistanceCm(void);						/*本次运行累计行程，单位 cm*/
int32_t Control_GetRightCount(void);						/*右轮累计脉冲数，用于标定*/
void Control_ResetDistance(void);							/*行程清零，进 RUNNING 时调*/
uint8_t Control_GetTrackState(void);
int16_t Control_GetPWM(uint8_t n);
uint8_t Control_GetSensor(uint8_t n);
int32_t Control_GetWheelSpeed(uint8_t n);					/*0=左轮 1=右轮*/

#endif