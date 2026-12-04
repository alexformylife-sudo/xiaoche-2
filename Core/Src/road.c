#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stm32f1xx_hal.h"                  // Device header
#include "Delay.h"
#include "Oled.h"
#include "motor.h"
#include "Key.h"
#include "Servo.h"
#include "Irtracking.h"
#include "Sonic.h"
#include "Vision.h"


/* 以下变量都在 main.c 中定义，这里只声明引用，避免重复定义 */
extern uint8_t KeyNum;
extern int8_t Speed;
extern float Angle;
extern uint8_t block; 	//判断物块是否被抓取，未抓取置0，抓取置1
extern uint8_t road;   //判断在第几路段
extern uint8_t stop;
extern int test;
extern int Vplace;     //视觉确定位置(1~6)，收到有效视觉帧后更新


typedef struct {
    uint32_t r1_entered_at_ms;
    uint8_t r1_entry_recorded;
    uint8_t r2_entry_reverse_done;
    uint8_t r5_has_valid_echo;
} MissionContext;

/* 保留原单轮生命周期：首次进入后记录，真正的新一轮仍从复位开始。 */
static MissionContext s_mission;
volatile uint8_t g_placement_used_fallback;

static uint8_t track_all(void)
{
    return Left_Irtracking_Get3() == 0 && Left_Irtracking_Get2() == 0 &&
           Left_Irtracking_Get1() == 0 && Mid_Irtracking_Get0() == 0 &&
           Right_Irtracking_Get1() == 0 && Right_Irtracking_Get2() == 0 &&
           Right_Irtracking_Get3() == 0;
}

static uint8_t track_pickup_center(void)
{
    return Left_Irtracking_Get1() == 0 && Mid_Irtracking_Get0() == 0 &&
           Right_Irtracking_Get1() == 0;
}

// 第一段：保留已经使用的 20 秒兼容门限。
void road_1(void)
{
    if (Motor_GetStopReason() != MOTOR_STOP_NONE) return;
    if (s_mission.r1_entry_recorded == 0U) {
        s_mission.r1_entered_at_ms = HAL_GetTick();
        s_mission.r1_entry_recorded = 1U;
    }
    running();
    if (Motor_GetStopReason() == MOTOR_STOP_NONE &&
        (uint32_t)(HAL_GetTick() - s_mission.r1_entered_at_ms) > 20000U) {
        Motor_Stop();
        road = 2;
    }
}

// 第二段：进入时倒车一次。两次姿态判断失败都只继续寻找。
void road_2(void)
{
    if (Motor_GetStopReason() != MOTOR_STOP_NONE) return;
    if (s_mission.r2_entry_reverse_done == 0U) {
        s_mission.r2_entry_reverse_done = 1U;
        Motor_SetSpeed1(-10);
        Motor_SetSpeed2(-10);
        Delay_ms(1000);
    }
    if (Motor_GetStopReason() != MOTOR_STOP_NONE) return;
    running();
    if (Motor_GetStopReason() != MOTOR_STOP_NONE ||
        Left_Irtracking_Get2() != 0 || Right_Irtracking_Get2() != 0 ||
        track_pickup_center() == 0U) return;
    Delay_ms(100);
    if (Motor_GetStopReason() != MOTOR_STOP_NONE || track_pickup_center() == 0U) return;

    block_get();
    if (Motor_GetStopReason() == MOTOR_STOP_NONE && block == 1) {
        running();
        Servo_SetAngle2(69);
        if (Motor_GetStopReason() == MOTOR_STOP_NONE) road = 3;
    }
}

//路段三 放置物块
void road_3(void)
{
	int target;
	if (Motor_GetStopReason() != MOTOR_STOP_NONE) return;
	if (block != 1U) {
		/* No verified rejoin point: do not report a completed placement. */
		Motor_LatchStop(MOTOR_STOP_PLACEMENT);
		return;
	}
	running();
	if (Motor_GetStopReason() != MOTOR_STOP_NONE) return;
	if (block == 1)
	{
		if (Left_Irtracking_Get3() == 0 && Left_Irtracking_Get2() == 0 &&
		    Left_Irtracking_Get1() == 0 && Mid_Irtracking_Get0() == 0 &&
		    Right_Irtracking_Get1() == 0 && Right_Irtracking_Get2() == 0 &&
		    Right_Irtracking_Get3() == 0)
		{
			Motor_Stop();
			Delay_ms(100);
			if (Motor_GetStopReason() != MOTOR_STOP_NONE) return;
			if (Left_Irtracking_Get3() == 0 && Left_Irtracking_Get2() == 0 &&
			    Left_Irtracking_Get1() == 0 && Mid_Irtracking_Get0() == 0 &&
			    Right_Irtracking_Get1() == 0 && Right_Irtracking_Get2() == 0 &&
			    Right_Irtracking_Get3() == 0)
			{
				Motor_Stop();
				Delay_ms(20);
				if (Motor_GetStopReason() != MOTOR_STOP_NONE) return;
				target = Vplace;
				g_placement_used_fallback = (target < 1 || target > 6);
				if (g_placement_used_fallback != 0U) target = 3;
				if (target == 1)
				{
					Motor_SetSpeed1(-15);
					Motor_SetSpeed2(15);
					Delay_ms(300);
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(15);
					Delay_ms(300);
					block_release();
					Delay_ms(720);
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(15);
					Delay_ms(300);
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(-15);
					Delay_ms(300);
				}
				if (target == 2)
				{
					Motor_SetSpeed1(-15);
					Motor_SetSpeed2(15);
					Delay_ms(150);
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(15);
					Delay_ms(300);
					block_release();
					Delay_ms(720);
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(15);
					Delay_ms(300);
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(-15);
					Delay_ms(150);
				}
				if (target == 3)
				{
					Motor_SetSpeed1(-15);
					Motor_SetSpeed2(15);
					Delay_ms(50);
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(15);
					Delay_ms(150);
					block_release();
					Delay_ms(720);
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(15);
					Delay_ms(150);
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(-15);
					Delay_ms(50);
				}
				if (target == 4)
				{
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(-15);
					Delay_ms(400);
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(15);
					Delay_ms(150);
					block_release();
					Delay_ms(720);
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(15);
					Delay_ms(150);
					Motor_SetSpeed1(-15);
					Motor_SetSpeed2(15);
					Delay_ms(300);
				}
				if (target == 5)
				{
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(-15);
					Delay_ms(200);
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(15);
					Delay_ms(150);
					block_release();
					Delay_ms(720);
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(15);
					Delay_ms(150);
					Motor_SetSpeed1(-15);
					Motor_SetSpeed2(15);
					Delay_ms(200);
				}
				if (target == 6)
				{
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(-15);
					Delay_ms(100);
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(15);
					Delay_ms(150);
					block_release();
					Delay_ms(720);
					Motor_SetSpeed1(15);
					Motor_SetSpeed2(15);
					Delay_ms(150);
					Motor_SetSpeed1(-15);
					Motor_SetSpeed2(15);
					Delay_ms(100);
				}

			}
			else
			{
				return;  /* cross not stable: stay in the placement-search stage */
			}
		}
		else
		{
			return;      /* cross not seen: continue following on next dispatch */
		}
	}
	if (Motor_GetStopReason() == MOTOR_STOP_NONE && block == 0U)
	{
		road = 4;   /* sequence done; no independent physical-success sensor */
	}
}

//路段四 到超声波
void road_4(void)
{
	running();
	if(Left_Irtracking_Get3() == 0 && Left_Irtracking_Get2() == 0 &&
		    Left_Irtracking_Get1() == 0 && Mid_Irtracking_Get0() == 0 &&
		    Right_Irtracking_Get1() == 0 && Right_Irtracking_Get2() == 0 &&
		    Right_Irtracking_Get3() == 0)
	{
		Motor_Stop();
		road+=1;
	}

}



//路段5 超声波
void road_5(void)
{
    uint8_t no_line;
    if (Motor_GetStopReason() != MOTOR_STOP_NONE) return;
    no_line = Left_Irtracking_Get1() == 1 && Right_Irtracking_Get1() == 1 &&
              Left_Irtracking_Get2() == 1 && Right_Irtracking_Get2() == 1 &&
              Left_Irtracking_Get3() == 1 && Right_Irtracking_Get3() == 1 &&
              Mid_Irtracking_Get0() == 1;
    if (no_line != 0U) {
        if (sonic_road() != 0U) s_mission.r5_has_valid_echo = 1U;
    } else {
        running();
        if (s_mission.r5_has_valid_echo != 0U && Motor_GetStopReason() == MOTOR_STOP_NONE) {
            s_mission.r5_has_valid_echo = 0U;
            road = 6;
        }
    }
}

//路段六 锐角转弯
void road_6(void)
{
	 if (Motor_GetStopReason() != MOTOR_STOP_NONE) return;
	 running();
	    	  //两个锐角弯
	    	  if(Left_Irtracking_Get1()==0 && Mid_Irtracking_Get0()==0 && Right_Irtracking_Get1()==0 && Right_Irtracking_Get2()==1 &&Right_Irtracking_Get3()==0)
	    	  {
	    		  Motor_SetSpeed1(15);
	    		  Motor_SetSpeed2(-15);
	    		  Delay_ms(300);
	    	  }
	    	  if(Right_Irtracking_Get1()==0 && Mid_Irtracking_Get0()==0 && Left_Irtracking_Get1()==0 && Left_Irtracking_Get2()==1 &&Left_Irtracking_Get3()==0)
			  {
	    		  Motor_SetSpeed1(-15);
	    		  Motor_SetSpeed2(15);
	    		  Delay_ms(300);
			  }
	    	  //直角转弯
	    	  if(Left_Irtracking_Get1()==0 && Mid_Irtracking_Get0()==0 && Right_Irtracking_Get1()==0 && Right_Irtracking_Get2()==0 &&Right_Irtracking_Get3()==0)
	    	  {
	    		  Motor_SetSpeed1(15);
	    		  Motor_SetSpeed2(-10);
	    		  Delay_ms(150);
			if (Motor_GetStopReason() == MOTOR_STOP_NONE) road += 1;
	    	  }
}

//路段八 停止
void road_7(void)
{
    if (Motor_GetStopReason() != MOTOR_STOP_NONE) return;
    running();
    if (Motor_GetStopReason() == MOTOR_STOP_NONE && track_all() != 0U) {
        Delay_ms(100);
        if (Motor_GetStopReason() == MOTOR_STOP_NONE && track_all() != 0U) {
            /* The same finish marker now produces a persistent, terminal stop. */
            Motor_LatchStop(MOTOR_STOP_FINISH);
        }
    }
}

/*
 * road.c
 *
 *  Created on: Nov 26, 2026
 *      Author: lenovo
 */


