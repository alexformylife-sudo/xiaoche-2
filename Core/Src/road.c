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
extern uint8_t stop;
extern int test;
extern int Vplace;     //视觉确定位置(1~6)，收到有效视觉帧后更新


typedef enum {
    R3_CROSS_IDLE = 0,
    R3_CROSS_WAIT_CONFIRM,
    R3_CROSS_WAIT_SETTLE
} Road3CrossWait;

typedef struct {
    uint32_t started_at_cycles;
    uint32_t duration_cycles;
    uint32_t clock_hz;
    uint32_t witness_tick_ms;
    uint32_t witness_cycles;
    uint8_t witness_valid;
} MarkerConfirmationClock;

typedef struct {
    MarkerConfirmationClock r2_pickup_clock;
    MarkerConfirmationClock r7_finish_clock;
    uint32_t r1_entered_at_ms;
    uint32_t r2_reverse_started_at_ms;
    uint32_t r3_cross_stopped_at_ms;
    uint8_t r1_entry_recorded;
    uint8_t r2_entry_reverse_consumed;
    uint8_t r2_entry_reverse_pending;
    uint8_t r2_pickup_pending;
    uint8_t r2_pickup_confirm_pending;
    uint8_t r7_finish_pending;
    Road3CrossWait r3_cross_wait;
    uint8_t r5_has_valid_echo;
} MissionContext;

uint8_t road = 1;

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

#define R2_ENTRY_REVERSE_MS 1000U
#define MARKER_CONFIRM_US 100000U
#define MICROSECONDS_PER_SECOND 1000000U

uint8_t Road_R2ReversePending(void)
{
    return s_mission.r2_entry_reverse_pending;
}

void Road_CancelR2Reverse(void)
{
    /* 停止后只清等待，不重新开放本轮的一次性倒车。 */
    s_mission.r2_entry_reverse_pending = 0U;
}

uint8_t Road_R2PickupPending(void)
{
    return s_mission.r2_pickup_confirm_pending != 0U || s_mission.r2_pickup_pending != 0U;
}

void Road_CancelR2Pickup(void)
{
    s_mission.r2_pickup_confirm_pending = 0U;
    if (s_mission.r2_pickup_pending == 0U) return;
    s_mission.r2_pickup_pending = 0U;
    (void)Servo_PickupCancel();
}

static void road2_tick_pickup(void)
{
    const ServoPickupResult result = Servo_PickupTick();
    if (result == SERVO_PICKUP_RUNNING) return;
    s_mission.r2_pickup_pending = 0U;
    if (result != SERVO_PICKUP_SEQUENCE_DONE ||
        Motor_GetStopReason() != MOTOR_STOP_NONE) return;
    block = 1U;
    running();
    Servo_SetAngle2(69);
    /* A stop after the final handoff command must not advance the route. */
    if (Motor_PollOperatorStop() == 0U &&
        Motor_GetStopReason() == MOTOR_STOP_NONE) road = 3;
}

static uint8_t marker_counter_enabled(void)
{
    return (CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) != 0U &&
           (DWT->CTRL & (DWT_CTRL_NOCYCCNT_Msk | DWT_CTRL_CYCCNTENA_Msk)) ==
               DWT_CTRL_CYCCNTENA_Msk;
}

static uint8_t marker_prepare_clock(uint32_t clock_hz)
{
    const uint32_t cycles_per_us = clock_hz / MICROSECONDS_PER_SECOND;
    if (cycles_per_us == 0U || clock_hz % MICROSECONDS_PER_SECOND != 0U ||
        cycles_per_us > UINT32_MAX / MARKER_CONFIRM_US) return 0U;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) != 0U) return 0U;
    /* Delay_us uses the same counter; don't reset its shared count. */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    return marker_counter_enabled();
}

typedef enum {
    MARKER_WAITING,
    MARKER_ELAPSED,
    MARKER_CLOCK_FAULT
} MarkerClockStatus;

static uint8_t marker_clock_start(MarkerConfirmationClock *timer)
{
    const uint32_t clock_hz = SystemCoreClock;
    if (marker_prepare_clock(clock_hz) == 0U) return 0U;

    timer->clock_hz = clock_hz;
    timer->duration_cycles =
        (clock_hz / MICROSECONDS_PER_SECOND) * MARKER_CONFIRM_US;
    const uint32_t tick_ms = HAL_GetTick();
    const uint32_t cycles = DWT->CYCCNT;
    timer->started_at_cycles = cycles;
    timer->witness_tick_ms = tick_ms;
    timer->witness_cycles = cycles;
    timer->witness_valid = HAL_GetTick() == tick_ms;
    return 1U;
}

static MarkerClockStatus marker_clock_status(MarkerConfirmationClock *timer)
{
    if (SystemCoreClock != timer->clock_hz ||
        marker_counter_enabled() == 0U) return MARKER_CLOCK_FAULT;

    const uint32_t tick_ms = HAL_GetTick();
    const uint32_t cycles = DWT->CYCCNT;
    /* A SysTick interrupt between reads would make the witness ambiguous. */
    if (HAL_GetTick() != tick_ms) return MARKER_WAITING;
    if (timer->witness_valid != 0U &&
        (uint32_t)(tick_ms - timer->witness_tick_ms) != 0U &&
        cycles == timer->witness_cycles) return MARKER_CLOCK_FAULT;
    timer->witness_tick_ms = tick_ms;
    timer->witness_cycles = cycles;
    timer->witness_valid = 1U;

    if ((uint32_t)(cycles - timer->started_at_cycles) < timer->duration_cycles)
        return MARKER_WAITING;
    return MARKER_ELAPSED;
}

static void road2_finish_pickup_confirmation(void)
{
    if (Motor_PollOperatorStop() != 0U ||
        Motor_GetStopReason() != MOTOR_STOP_NONE || track_pickup_center() == 0U) return;
    s_mission.r2_pickup_pending = Servo_PickupStart() == SERVO_PICKUP_RUNNING;
}

static void road2_tick_pickup_confirmation(void)
{
    const MarkerClockStatus status = marker_clock_status(&s_mission.r2_pickup_clock);
    if (status == MARKER_WAITING) return;
    s_mission.r2_pickup_confirm_pending = 0U;
    if (status == MARKER_CLOCK_FAULT) {
        Motor_LatchStop(MOTOR_STOP_FAULT);
        return;
    }
    road2_finish_pickup_confirmation();
}

// 第二段：进入时倒车一次。两次姿态判断失败都只继续寻找。
void road_2(void)
{
    if (Motor_GetStopReason() != MOTOR_STOP_NONE) return;
    if (s_mission.r2_pickup_pending != 0U) {
        road2_tick_pickup();
        return;
    }
    if (s_mission.r2_pickup_confirm_pending != 0U) {
        road2_tick_pickup_confirmation();
        return;
    }
    if (s_mission.r2_entry_reverse_consumed == 0U) {
        s_mission.r2_entry_reverse_consumed = 1U;
        Motor_SetSpeed1(-10);
        Motor_SetSpeed2(-10);
        /* 保留原等待起点的急停检查，不在触发当轮进入拾取检测。 */
        if (Motor_PollOperatorStop() != 0U) return;
        s_mission.r2_reverse_started_at_ms = HAL_GetTick();
        s_mission.r2_entry_reverse_pending = 1U;
        return;
    }
    if (s_mission.r2_entry_reverse_pending != 0U) {
        if ((uint32_t)(HAL_GetTick() - s_mission.r2_reverse_started_at_ms)
            < R2_ENTRY_REVERSE_MS) return;
        s_mission.r2_entry_reverse_pending = 0U;
    }
    if (Motor_GetStopReason() != MOTOR_STOP_NONE) return;
    running();
    if (Motor_GetStopReason() != MOTOR_STOP_NONE ||
        Left_Irtracking_Get2() != 0 || Right_Irtracking_Get2() != 0 ||
        track_pickup_center() == 0U) return;
    if (Motor_PollOperatorStop() != 0U ||
        Motor_GetStopReason() != MOTOR_STOP_NONE) return;
    if (marker_clock_start(&s_mission.r2_pickup_clock) == 0U) {
        s_mission.r2_pickup_confirm_pending = 0U;
        Motor_LatchStop(MOTOR_STOP_FAULT);
        return;
    }
    s_mission.r2_pickup_confirm_pending = 1U;
}

typedef struct {
    int8_t entry_left_pwm;
    uint32_t entry_turn_ms;
    uint32_t approach_ms;
    uint32_t post_release_forward_ms;
    uint32_t return_turn_ms;
} PlacementProfile;

/* 按圈位 1–6 排列。圈 4 的回转时间刻意独立保留。 */
static const PlacementProfile k_placement_profiles[] = {
    /* 左轮入圈 PWM，入圈转向、接近、释放后直行、回转 (ms) */
    { -15, 300U, 300U, 300U, 300U },
    { -15, 150U, 300U, 300U, 150U },
    { -15,  50U, 150U, 150U,  50U },
    {  15, 400U, 150U, 150U, 300U },
    {  15, 200U, 150U, 150U, 200U },
    {  15, 100U, 150U, 150U, 100U },
};

static void road3_run_placement(const PlacementProfile *profile)
{
    const int8_t entry_left_pwm = profile->entry_left_pwm;
    const int8_t entry_right_pwm = (int8_t)-entry_left_pwm;
    Motor_SetSpeed1(entry_left_pwm);
    Motor_SetSpeed2(entry_right_pwm);
    Delay_ms(profile->entry_turn_ms);
    Motor_ApplyPair(15, 15);
    Delay_ms(profile->approach_ms);
    block_release();
    Delay_ms(720);
    Motor_ApplyPair(15, 15);
    Delay_ms(profile->post_release_forward_ms);
    Motor_SetSpeed1(entry_right_pwm);
    Motor_SetSpeed2(entry_left_pwm);
    Delay_ms(profile->return_turn_ms);
}

#define R3_CROSS_CONFIRM_MS 100U
#define R3_CROSS_SETTLE_MS 20U

uint8_t Road_R3CrossPending(void)
{
    return s_mission.r3_cross_wait != R3_CROSS_IDLE;
}

void Road_CancelR3Cross(void)
{
    s_mission.r3_cross_wait = R3_CROSS_IDLE;
}

//路段三 放置物块
void road_3(void)
{
    if (Motor_GetStopReason() != MOTOR_STOP_NONE) return;
    if (s_mission.r3_cross_wait == R3_CROSS_WAIT_CONFIRM) {
        if ((uint32_t)(HAL_GetTick() - s_mission.r3_cross_stopped_at_ms)
            < R3_CROSS_CONFIRM_MS) return;
        s_mission.r3_cross_wait = R3_CROSS_IDLE;
        if (Motor_GetStopReason() != MOTOR_STOP_NONE || track_all() == 0U) return;
        Motor_Stop();
        if (Motor_PollOperatorStop() != 0U) return;
        s_mission.r3_cross_stopped_at_ms = HAL_GetTick();
        s_mission.r3_cross_wait = R3_CROSS_WAIT_SETTLE;
        return;
    }
    if (s_mission.r3_cross_wait == R3_CROSS_WAIT_SETTLE) {
        if ((uint32_t)(HAL_GetTick() - s_mission.r3_cross_stopped_at_ms)
            < R3_CROSS_SETTLE_MS) return;
        s_mission.r3_cross_wait = R3_CROSS_IDLE;
        if (Motor_GetStopReason() != MOTOR_STOP_NONE) return;
        int target = Vplace;
        g_placement_used_fallback = (target < 1 || target > 6);
        if (g_placement_used_fallback != 0U) target = 3;
        road3_run_placement(&k_placement_profiles[target - 1]);
    } else {
        if (block != 1U) {
            /* No verified rejoin point: do not report a completed placement. */
            Motor_LatchStop(MOTOR_STOP_PLACEMENT);
            return;
        }
        running();
        if (Motor_GetStopReason() != MOTOR_STOP_NONE) return;
        if (block == 1U) {
            if (track_all() == 0U) return;
            Motor_Stop();
            /* Keep the former delay's first stop check before yielding. */
            if (Motor_PollOperatorStop() != 0U) return;
            s_mission.r3_cross_stopped_at_ms = HAL_GetTick();
            s_mission.r3_cross_wait = R3_CROSS_WAIT_CONFIRM;
            return;
        }
    }

    if (Motor_GetStopReason() == MOTOR_STOP_NONE && block == 0U) {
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

uint8_t Road_R7FinishPending(void)
{
    return s_mission.r7_finish_pending;
}

void Road_CancelR7Finish(void)
{
    s_mission.r7_finish_pending = 0U;
}

//路段七 停止
void road_7(void)
{
    if (Motor_GetStopReason() != MOTOR_STOP_NONE) return;
    if (s_mission.r7_finish_pending != 0U) {
        const MarkerClockStatus status = marker_clock_status(&s_mission.r7_finish_clock);
        if (status == MARKER_WAITING) return;
        s_mission.r7_finish_pending = 0U;
        if (status == MARKER_CLOCK_FAULT) {
            Motor_LatchStop(MOTOR_STOP_FAULT);
            return;
        }
        if (Motor_PollOperatorStop() != 0U ||
            Motor_GetStopReason() != MOTOR_STOP_NONE || track_all() == 0U) return;
        /* A stop observed during the final IR sample takes precedence over finish. */
        if (Motor_PollOperatorStop() == 0U &&
            Motor_GetStopReason() == MOTOR_STOP_NONE) Motor_LatchStop(MOTOR_STOP_FINISH);
        return;
    }

    running();
    if (Motor_GetStopReason() != MOTOR_STOP_NONE || track_all() == 0U) return;
    if (Motor_PollOperatorStop() != 0U ||
        Motor_GetStopReason() != MOTOR_STOP_NONE) return;
    /* Confirm while holding the last signed wheel outputs. */
    if (marker_clock_start(&s_mission.r7_finish_clock) == 0U) {
        Motor_LatchStop(MOTOR_STOP_FAULT);
        return;
    }
    s_mission.r7_finish_pending = 1U;
}

/*
 * road.c
 *
 *  Created on: Nov 26, 2026
 *      Author: lenovo
 */


