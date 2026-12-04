/*
 * Irtracking.h
 *
 *  Created on: Nov 23, 2026
 *      Author: lenovo
 */

#ifndef INC_IRTRACKING_H_
#define INC_IRTRACKING_H_

/*
 * 循迹触发线色选择：
 *   1 = 白线触发（黑底白线赛道）
 *   0 = 黑线触发（白底黑线赛道，原设定）
 *
 * 注意：下面的 Get 函数返回值语义保持不变 —— 0 表示"压线（有效）"，
 * 1 表示"未压线"。因此 main.c 中所有循迹判断无需修改，
 * 只需切换本宏即可在黑线/白线之间切换。
 */
#define TRACK_ACTIVE_WHITE  0

void Irtracking_Init(void);
void running(void);                 /* 基础循迹运动（实现在 Irtracking.c） */
uint8_t Mid_Irtracking_Get0(void);
uint8_t Left_Irtracking_Get1(void);
uint8_t Right_Irtracking_Get1(void);
uint8_t Left_Irtracking_Get2(void);
uint8_t Right_Irtracking_Get2(void);
uint8_t Left_Irtracking_Get3(void);
uint8_t Right_Irtracking_Get3(void);


#endif /* INC_IRTRACKING_H_ */
