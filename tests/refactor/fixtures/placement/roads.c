#include "stm32f1xx_hal.h"
#include "Irtracking.h"
#include "motor.h"
#include "road.h"
#include "Sonic.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
GPIO_TypeDef sim_gpioa,sim_gpiob,sim_gpioc;
TIM_TypeDef sim_tim1,sim_tim4;
RCC_TypeDef sim_rcc;
AFIO_TypeDef sim_afio;
extern uint8_t road,block;
extern int Vplace;
extern volatile uint8_t g_placement_used_fallback;
static uint32_t tick,elapsed,primask,trigger_at;
static unsigned mask,echo_width,trigger_count,stop_at,servo1,servo2,gpio_stops;
static int next100=-1,next300=-1;
static unsigned placement_probe, placement_phase, expect_site, late_site, pressedPin;

static void dt(unsigned n){elapsed+=n;sim_tim4.CNT=(uint16_t)elapsed;}
uint32_t Sim_GetPrimask(void){return primask;}
void Sim_SetPrimask(uint32_t x){primask=x;}
uint32_t HAL_GetTick(void){dt(100);return tick+elapsed/1000;}
void Delay_us(uint32_t us){dt(us);}
void Delay_ms(uint32_t ms){
  printf(" D%lu",(unsigned long)ms);
  if(placement_probe){
    if(ms==20) placement_phase=1U;
    else if(placement_phase==1U){placement_phase=2U;expect_site=1U;}
    if(ms==720)expect_site=2U;
  }

  dt(ms*1000);
  if(ms==100 && next100>=0){mask=(unsigned)next100;next100=-1;}
  if(ms==300 && next300>=0){mask=(unsigned)next300;next300=-1;}
  if(ms==stop_at){Motor_LatchStop(MOTOR_STOP_OPERATOR);gpio_stops++;stop_at=0;}
}
void PWM2_Init(void){}
void PWM2_SetCompare1(uint16_t v){
 TIM1->CCR1=v;printf(" L%d",g_speed1);
 if(placement_probe && expect_site && g_speed1==15 && v==15){
  printf(" SITE%u(R%ld,GPIO%lu)",expect_site,(long)g_speed2,(unsigned long)(GPIOB->ODR&(GPIO_PIN_6|GPIO_PIN_7)));
  if(late_site==expect_site){pressedPin=(Vplace&1)?GPIO_PIN_11:GPIO_PIN_10;printf(" PRESS%u",pressedPin);}
  expect_site=0;
 }
}
void PWM2_SetCompare2(uint16_t v){TIM1->CCR2=v;printf(" R%d",g_speed2);}
void PWM1_Init(void){}
void PWM1_SetCompare1(uint16_t v){servo1=v;printf(" S1=%u",v);}
void PWM1_SetCompare2(uint16_t v){servo2=v;printf(" S2=%u",v);}
void HAL_GPIO_Init(GPIO_TypeDef *p,GPIO_InitTypeDef *i){(void)p;(void)i;}
HAL_StatusTypeDef HAL_TIM_Base_Init(TIM_HandleTypeDef *h){(void)h;return HAL_OK;}
HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef *h){(void)h;return HAL_OK;}
void HAL_GPIO_WritePin(GPIO_TypeDef *p,uint16_t pin,GPIO_PinState st){
  if(p==SONIC1_TRIG_PORT&&pin==SONIC1_TRIG_PIN&&st==GPIO_PIN_RESET&&(p->ODR&pin)){
    trigger_at=elapsed; printf(" TRIG"); trigger_count++;
  }
  if(placement_probe && p==GPIOB && (pin==GPIO_PIN_0||pin==GPIO_PIN_1||pin==GPIO_PIN_6||pin==GPIO_PIN_7))printf(" B%u=%u",pin,st);
  if(st==GPIO_PIN_SET)p->ODR|=pin;else p->ODR&=~(uint32_t)pin;
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *p,uint16_t pin){
  if(p==GPIOA&&(pin==GPIO_PIN_10||pin==GPIO_PIN_11)){
    if(placement_probe)printf(" K%u=%u",pin,pin!=pressedPin);
    return pin==pressedPin?GPIO_PIN_RESET:GPIO_PIN_SET;
  }
  if(p==SONIC1_ECHO_PORT&&pin==SONIC1_ECHO_PIN){
     dt(4); uint32_t age=elapsed-trigger_at;
     return trigger_count&&age>=100&&age<100+echo_width?GPIO_PIN_SET:GPIO_PIN_RESET;
  }
  unsigned idx;
  if(p==GPIOC&&pin==GPIO_PIN_13)idx=0;else if(p==GPIOC&&pin==GPIO_PIN_14)idx=1;else if(p==GPIOC&&pin==GPIO_PIN_15)idx=2;
  else if(p==GPIOA&&pin==GPIO_PIN_4)idx=3;else if(p==GPIOA&&pin==GPIO_PIN_5)idx=4;
  else if(p==GPIOA&&pin==GPIO_PIN_6)idx=5;else if(p==GPIOA&&pin==GPIO_PIN_7)idx=6;else abort();
  printf(" %c",'a'+idx);
  return mask&(1u<<idx)?GPIO_PIN_RESET:GPIO_PIN_SET;
}
static void run(const char *label){
  printf("%s in=%u/R%u",label,mask,road);
  switch(road){case 1:road_1();break;case 2:road_2();break;case 3:road_3();
#ifdef PROJECT_P2B
     if(Road_R3CrossPending()) { Delay_ms(100); road_3(); }
     if(Road_R3CrossPending()) { Delay_ms(20); road_3(); }
#endif
     break;case 4:road_4();break;case 5:road_5();break;case 6:road_6();break;case 7:road_7();break;default:abort();}
  printf(" => R%u b%u v%d f%u stop%u pwm%d/%d cc%lu/%lu gate%u cfg%u servo%u/%u sonar%u injected%u\n",road,block,Vplace,g_placement_used_fallback,Motor_GetStopReason(),g_speed1,g_speed2,(unsigned long)TIM1->CCR1,(unsigned long)TIM1->CCR2,(TIM1->BDTR&TIM_BDTR_MOE)!=0,(unsigned)(TIM1->CCER&(TIM_CCER_CC1E|TIM_CCER_CC2E)),servo1,servo2,trigger_count,gpio_stops);
}
int main(int argc,char **argv){
 if(argc!=2)return 2;
 unsigned scenario=(unsigned)atoi(argv[1]);
 if(road!=1 || block!=0 || Vplace!=0 || g_placement_used_fallback!=0)return 3;
 printf("ABI cold-start stage=%u block=%u target=%d fallback=%u\n",road,block,Vplace,g_placement_used_fallback);
 Motor_Init();if(!Motor_Arm())abort();Sonic_Init();
 mask=8;
 switch(scenario){
  case 0: case 1:
   road=1;tick=scenario==1?UINT32_MAX-120u:0u;
   run("entry");tick+=1000;run("again");tick+=19000;run("exact");tick++;run("over");
   road=1;run("forced-back-same-process");break;
  case 2:
   road=2;run("miss");run("revisit");mask=62;next100=8;run("unstable");mask=62;run("take");
   road=2;block=0;mask=8;run("forced-reentry");break;
  case 3:
   road=2;mask=62;stop_at=100;run("stopped-confirm");run("latched");break;
  case 4:
   road=3;block=1;Vplace=0;run("missing");mask=127;next100=8;run("unstable");mask=127;run("fallback3");break;
  case 5:
   road=3;Vplace=5;run("empty");run("latched");break;
  case 6:
   road=3;block=1;mask=127;Vplace=4;run("explicit4");break;
  case 7:
   road=4;run("line");mask=127;run("cross");mask=8;run("no-prior-echo");mask=0;echo_width=440;run("valid-during-white");mask=8;run("rejoin");
   road=5;run("forced-reentry-echo-already-consumed");break;
  case 8:
   road=5;mask=0;run("no-echo");mask=8;run("latched");break;
  case 9:
   road=6;run("no-turn");mask=92;run("right");mask=29;run("left");mask=125;run("left-then-final");break;
  case 10:
   road=6;mask=93;next300=125;run("right-then-final");break;
  case 11:
   road=6;mask=124;stop_at=150;run("stop-during-final");run("latched");break;
  case 12:
   road=7;mask=127;next100=8;run("unstable");mask=127;run("finish");mask=8;run("after-marker");
   Motor_SetSpeed1(40);Motor_SetSpeed2(-40);if(Motor_Arm())abort();run("attempted-restart");break;
  case 13:
   road=6;Motor_LatchStop(MOTOR_STOP_FAULT);run("fault-latched");break;
  case 38: case 39: case 40: case 41: case 42: case 43: case 44: case 45:
   road=3;block=1;mask=127;Vplace=4;placement_probe=1;
   if(scenario==38)mask=8;
   if(scenario==39)next100=8;
   if(scenario==40)block=0;
   if(scenario==41)Vplace=-1;
   if(scenario==42)Vplace=7;
   if(scenario==43)stop_at=400;
   if(scenario==44)stop_at=500;
   if(scenario==45)stop_at=300;
   printf("extended=%u ",scenario);
   run("placement");
   if(scenario>=43){Motor_SetSpeed1(40);Motor_SetSpeed2(-40);run("stale-output");}
   break;
  default:
   if(scenario<20||scenario>37)return 2;
   road=3;block=1;mask=127;Vplace=(scenario-20)%6+1;late_site=(scenario-20)/6;placement_probe=1;
   printf("ring=%d injected-site=%u ",Vplace,late_site);
   run("placement");
   if(late_site) {
     pressedPin=0;
     Motor_SetSpeed1(40);Motor_SetSpeed2(-40);
     run("stale-output");
   }
   break;
 }
}
