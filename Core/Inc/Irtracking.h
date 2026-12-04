/*
 * Irtracking.h
 *
 *  Created on: Nov 23, 2026
 *      Author: lenovo
 */

#ifndef INC_IRTRACKING_H_
#define INC_IRTRACKING_H_

#include <stdint.h>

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

/* 快照是已归一化的电平，按车头从左到右排列：0 压线，1 未压线。 */
typedef struct {
    uint8_t l3, l2, l1, mid, r1, r2, r3;
} IrTrackSnapshot;

typedef enum {
    LINE_FOLLOW_PROFILE_NORMAL,
    LINE_FOLLOW_PROFILE_SLOW
} LineFollowerProfile;

typedef struct {
    int8_t left_pwm;
    int8_t right_pwm;
    uint8_t valid;
} LineFollowerCommand;

/* 不读硬件或比赛状态。无压线时 valid 为 0，调用方负责丢线策略。 */
LineFollowerCommand LineFollower_Update(const IrTrackSnapshot *snapshot,
                                        LineFollowerProfile profile);
LineFollowerProfile LineFollower_ProfileForRoad(uint8_t road_id);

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
