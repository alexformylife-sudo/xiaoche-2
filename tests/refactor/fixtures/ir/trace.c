#include "stm32f1xx_hal.h"
#include "Irtracking.h"
#include "motor.h"
#include <stdio.h>
#include <stdlib.h>
GPIO_TypeDef sim_gpioa,sim_gpiob,sim_gpioc;
TIM_TypeDef sim_tim1;
RCC_TypeDef sim_rcc;
uint8_t road;
static unsigned mask,recovered,inject,active,nread,plen,phase;
static uint32_t primask;
static char events[160];
static unsigned lengths[4];
static void event(char c){if(plen>=sizeof(events)-1)abort();events[plen++]=c;}
uint32_t Sim_GetPrimask(void){return primask;}
void Sim_SetPrimask(uint32_t x){primask=x;}
void HAL_GPIO_Init(GPIO_TypeDef *port,GPIO_InitTypeDef *cfg){(void)port;(void)cfg;}
void HAL_GPIO_WritePin(GPIO_TypeDef *port,uint16_t pin,GPIO_PinState st){if(st==GPIO_PIN_SET)port->ODR|=pin;else port->ODR&=~(uint32_t)pin;}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port,uint16_t pin){
   unsigned idx;
   if(port==GPIOC&&pin==GPIO_PIN_13)idx=0;else if(port==GPIOC&&pin==GPIO_PIN_14)idx=1;else if(port==GPIOC&&pin==GPIO_PIN_15)idx=2;
   else if(port==GPIOA&&pin==GPIO_PIN_4)idx=3;else if(port==GPIOA&&pin==GPIO_PIN_5)idx=4;
   else if(port==GPIOA&&pin==GPIO_PIN_6)idx=5;else if(port==GPIOA&&pin==GPIO_PIN_7)idx=6;
   else if(port==GPIOA&&(pin==GPIO_PIN_10||pin==GPIO_PIN_11))return GPIO_PIN_SET;
   else abort();
   nread++; event('0'+idx);
#if TRACK_ACTIVE_WHITE
   return mask&(1u<<idx) ? GPIO_PIN_SET : GPIO_PIN_RESET;
#else
   return mask&(1u<<idx) ? GPIO_PIN_RESET : GPIO_PIN_SET;
#endif
}
void Delay_ms(uint32_t ms){
    if(phase>=4)abort();
    lengths[phase++]=ms;
    event(ms==400?'W':ms==50?'R':'?');
    if(ms==400){mask=recovered;if(inject)Motor_LatchStop(MOTOR_STOP_OPERATOR);}
}
void PWM2_Init(void){}
void PWM2_SetCompare1(uint16_t v){TIM1->CCR1=v;if(active)event('L');}
void PWM2_SetCompare2(uint16_t v){TIM1->CCR2=v;if(active)event('r');}
static int output(unsigned chan){
    unsigned valid=(TIM1->BDTR&TIM_BDTR_MOE) && (TIM1->CCER&(chan==0?TIM_CCER_CC1E:TIM_CCER_CC2E));
    if(!valid)return 0;
    int pwm=(int)(chan==0?TIM1->CCR1:TIM1->CCR2);
    return (GPIOB->ODR&(chan==0?GPIO_PIN_0:GPIO_PIN_6))?pwm:-pwm;
}
static void row(unsigned r,unsigned m,unsigned after,unsigned stop){
    road=(uint8_t)r; mask=m; recovered=after; inject=stop;
    active=0; Motor_SetSpeed1(37);Motor_SetSpeed2(-41); active=1;
    plen=phase=nread=0;for(unsigned i=0;i<4;i++)lengths[i]=0;
    running();
    active=0; events[plen]='\0';
    printf("%u,%u,%u,%u,%d,%d,%u,%u,%u,%u,%u,%s\n",r,m,after,stop,output(0),output(1),nread,phase,lengths[0],lengths[1],(unsigned)Motor_GetStopReason(),events);
}
int main(int argc,char **argv) {
    if(argc!=2)return 2;
    unsigned mode=(unsigned)atoi(argv[1]);
    Motor_Init();
    if(mode!=2&&!Motor_Arm())return 2;
    if(mode==0){
       for(unsigned r=0;r<=255;r++)for(unsigned m=0;m<128;m++)row(r,m,0,0);
       for(unsigned r=1;r<=7;r++)for(unsigned i=0;i<7;i++)row(r,0,1u<<i,0);
    } else if(mode==1)row(1,0,0,1);
      else if(mode==2)row(1,8,0,0);
      else return 2;
}
