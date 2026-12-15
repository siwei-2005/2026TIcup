#ifndef __DISPLAY_H
#define __DISPLAY_H

#include "main.h"

void Display_Init(void);		/*开机调用一次，依赖 OLED_Init() 末尾的清屏*/
void Display_Refresh(void);		/*按 g_state / g_mode 重新生成整屏目标内容*/
void Display_Tick(void);		/*主循环每轮调用，每轮最多写 4 格，约 5.6ms*/

#endif