#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stm32f1xx_hal.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "Motor.h"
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


//第一段 识别
void road_1(void)
{

	 static uint32_t t_enter = 0;    /* 首次进入本段的时刻，用于时间门限 */
	 running();
	    /* 首次进入记时 */
	    if (t_enter == 0U) t_enter = HAL_GetTick();


	   if (HAL_GetTick() - t_enter > 20000U )
	         {
               Motor_Stop();
	            road += 1;
	        }
}


//路段二  抓取物块
void road_2(void)
{
	Motor_SetSpeed1(-10);
	Motor_SetSpeed2(-10);
	Delay_ms(1000);
			  running();
			  if(Left_Irtracking_Get2()==0 && Left_Irtracking_Get1()==0 && Mid_Irtracking_Get0()==0 && Right_Irtracking_Get1()==0&& Right_Irtracking_Get2()==0)
			  {
				  Delay_ms(100);
				  if(Left_Irtracking_Get1()==0 && Mid_Irtracking_Get0()==0 && Right_Irtracking_Get1()==0)
				  {
					  block_get();
					  if(block==1)
					  			  {
					  				  running();
					  				  Servo_SetAngle2(69);
					  	     	  }
				  }
			  }
			  else
			  {
				  running();
				  road+=1;
				  return;
			  }

			  if(block==1) road+=1;   /* 夹取完成才进入下一段 */
}



//路段三 放置物块
void road_3(void)
{
	running();
	if (Vplace == 0)
	{
		Vplace = 3;   /* 视觉未给圈位时的兜底 */
	}
	if (block == 1)
	{
		if (Left_Irtracking_Get3() == 0 && Left_Irtracking_Get2() == 0 &&
		    Left_Irtracking_Get1() == 0 && Mid_Irtracking_Get0() == 0 &&
		    Right_Irtracking_Get1() == 0 && Right_Irtracking_Get2() == 0 &&
		    Right_Irtracking_Get3() == 0)
		{
			Motor_Stop();
			Delay_ms(100);
			if (Left_Irtracking_Get3() == 0 && Left_Irtracking_Get2() == 0 &&
			    Left_Irtracking_Get1() == 0 && Mid_Irtracking_Get0() == 0 &&
			    Right_Irtracking_Get1() == 0 && Right_Irtracking_Get2() == 0 &&
			    Right_Irtracking_Get3() == 0)
			{
				Motor_Stop();
				Delay_ms(20);
				if (Vplace == 1)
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
				if (Vplace == 2)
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
				if (Vplace == 3)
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
				if (Vplace == 4)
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
				if (Vplace == 5)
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
				if (Vplace == 6)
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
				running();
				road+=1;
				return;
			}

		}
		else
		{
			running();
			road+=1;
			return;
		}
	}
	else
	{
		running();
		road+=1;
	    return;
	}
	if (block == 0)
	{
		road += 1;   /* 物块释放完成才进入下一段 */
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
	 /* 0=压线，1=未压线；全 1 表示进入无黑线超声波区 */
	    	  uint8_t no_line = (Left_Irtracking_Get1() == 1 && Right_Irtracking_Get1() == 1 &&
	    	                     Left_Irtracking_Get2() == 1 && Right_Irtracking_Get2() == 1 &&
	    	                     Left_Irtracking_Get3() == 1 && Right_Irtracking_Get3() == 1 &&
	    	                     Mid_Irtracking_Get0() == 1);
	    	  if(no_line)
	    	  {
	    		  sonic_road();      /* 无黑线：靠超声波循墙 */
	    	  }
	    	  else
	    	  {
	    		  Motor_SetSpeed1(20);
	    		  Motor_SetSpeed2(20);
	    		  running();         /* 重新看到黑线，恢复循迹 */
	    		  road+=1;           /* 黑线恢复才离开超声波段 */
	    	  }
}

//路段六 锐角转弯
void road_6(void)
{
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
	    		  road+=1;   /* 完成转弯、回到主线后进入终点段 */
	    	  }
}

//路段八 停止
void road_7(void)
{
	running();
	    	  if(Left_Irtracking_Get3()==0 && Left_Irtracking_Get2()==0 && Left_Irtracking_Get1()==0 && Mid_Irtracking_Get0()==0 && Right_Irtracking_Get1()==0 && Right_Irtracking_Get2()==0 && Right_Irtracking_Get3()==0 )
	    	  {
	    		 Delay_ms(100);
	    		 if(Left_Irtracking_Get3()==0 && Left_Irtracking_Get2()==0 && Left_Irtracking_Get1()==0 && Mid_Irtracking_Get0()==0 && Right_Irtracking_Get1()==0 && Right_Irtracking_Get2()==0 && Right_Irtracking_Get3()==0 )
	    		    {
	    			 Motor_SetSpeed1(5);
	    			 Motor_SetSpeed2(5);
	    		    }
	          if(Left_Irtracking_Get3()==0 && Left_Irtracking_Get2()==0 && Left_Irtracking_Get1()==0 && Mid_Irtracking_Get0()==0 && Right_Irtracking_Get1()==0 && Right_Irtracking_Get2()==0 && Right_Irtracking_Get3()==0 )
	    	  {
	    			Motor_Stop();
	    	   }
	    	  }
}





/*
 * road.c
 *
 *  Created on: Nov 26, 2026
 *      Author: lenovo
 */


