#include "stm32f1xx_hal.h"
#include "motor.h"
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
GPIO_TypeDef sim_gpioa,sim_gpiob,sim_gpioc;
TIM_TypeDef sim_tim1;
RCC_TypeDef sim_rcc;
static uint32_t primask;
static unsigned log_enabled, pressed_pin, inject_pin;
uint32_t Sim_GetPrimask(void){return primask;}
void Sim_SetPrimask(uint32_t x){primask=x;}
void HAL_GPIO_Init(GPIO_TypeDef *p,GPIO_InitTypeDef *c){(void)p;(void)c;}
void HAL_GPIO_WritePin(GPIO_TypeDef *p,uint16_t pin,GPIO_PinState st){
 if(p!=GPIOB||!(pin==GPIO_PIN_0||pin==GPIO_PIN_1||pin==GPIO_PIN_6||pin==GPIO_PIN_7))abort();
 if(log_enabled)printf(" B%u=%u",pin,st);
 if(st==GPIO_PIN_SET)p->ODR|=pin;else p->ODR&=~(uint32_t)pin;
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *p,uint16_t pin){
 if(p!=GPIOA||!(pin==GPIO_PIN_10||pin==GPIO_PIN_11))abort();
 if(log_enabled)printf(" K%u=%u",pin,pin!=pressed_pin);
 return pin==pressed_pin?GPIO_PIN_RESET:GPIO_PIN_SET;
}
void PWM2_Init(void){}
void PWM2_SetCompare1(uint16_t val){
 TIM1->CCR1=val;
 if(log_enabled){
    printf(" L%u(oldR=%lu,Rpins=%lu)",val,(unsigned long)TIM1->CCR2,(unsigned long)(GPIOB->ODR&(GPIO_PIN_6|GPIO_PIN_7)));
    if(inject_pin){
       pressed_pin=inject_pin;inject_pin=0U;
       printf(" PRESS%u",pressed_pin); /* exactly after left PWM write, before right call */
    }
 }
}
void PWM2_SetCompare2(uint16_t val){
 TIM1->CCR2=val;
 if(log_enabled)printf(" R%u(nowL=%lu,Lpins=%lu)",val,(unsigned long)TIM1->CCR1,(unsigned long)(GPIOB->ODR&(GPIO_PIN_0|GPIO_PIN_1)));
}
static void apply(int8_t l,int8_t r){
#ifdef VERIFY_PAIR
 Motor_ApplyPair(l,r);
#else
 Motor_SetSpeed1(l);Motor_SetSpeed2(r);
#endif
}
static void shape(const char *label,int8_t l,int8_t r){
 printf("%s %d %d",label,l,r);log_enabled=1;apply(l,r);log_enabled=0;
 printf(" => v=%d/%d compare=%lu/%lu odr=%lu gates=%u/%lu stop=%d\n",
   g_speed1,g_speed2,(unsigned long)TIM1->CCR1,(unsigned long)TIM1->CCR2,(unsigned long)GPIOB->ODR,
   (TIM1->BDTR&TIM_BDTR_MOE)!=0,(unsigned long)(TIM1->CCER&(TIM_CCER_CC1E|TIM_CCER_CC2E)),Motor_GetStopReason());
}
int main(int argc,char **argv){
 if(argc!=2)return 2;
 const unsigned n=(unsigned)atoi(argv[1]);
 static const int8_t points[]={INT8_MIN,-101,-100,-99,-1,0,1,99,100,101,INT8_MAX};
 Motor_Init();
 if(n==1){shape("disarmed",40,-40);return 0;}
 if(!Motor_Arm())return 2;
 if(n==0){
   for(unsigned i=0;i<sizeof(points);i++)for(unsigned j=0;j<sizeof(points);j++){
     Motor_SetSpeed1(-37);Motor_SetSpeed2(41);shape("normal",points[i],points[j]);
   }
 }else{
   Motor_SetSpeed1(-37);Motor_SetSpeed2(41);
   if(n==2||n==3){inject_pin=n==2?GPIO_PIN_11:GPIO_PIN_10;shape(n==2?"late-pa11":"late-pa10",25,-77);}
   else if(n==9||n==10){pressed_pin=n==9?GPIO_PIN_11:GPIO_PIN_10;shape(n==9?"pre-pa11":"pre-pa10",25,-77);}
   else if(n>=4&&n<=8){Motor_LatchStop((MotorStopReason)(n-2));shape("terminal",25,-77);}
   else return 2;
   pressed_pin=0;shape("old-request-after-stop",40,-40);
 }
}
