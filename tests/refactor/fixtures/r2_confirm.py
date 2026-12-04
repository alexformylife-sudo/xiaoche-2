from pathlib import Path
base=Path(__file__).with_name('pickup_template.py').read_text()
setup,remainder=base.split("s+=r'''",1)
tail=remainder.split("with tempfile.TemporaryDirectory",1)[1].replace('range(29)','range(28)')
tail=tail.replace(' opts=', ' (t/"cycle.h").write_text(cycle_header)\n opts=')
tail=tail.replace(' cmd("cc",*opts,"-Dmain', ' opts+=["-include",str(t/"cycle.h")]\n cmd("cc",*opts,"-Dmain')
exec(setup)
cycle_header=r"""
#include <stdint.h>
#include "stm32f1xx_hal.h"
#undef DWT
#undef CoreDebug
#undef DWT_CTRL_CYCCNTENA_Msk
#undef DWT_CTRL_NOCYCCNT_Msk
#undef CoreDebug_DEMCR_TRCENA_Msk
typedef struct { volatile uint32_t CTRL,CYCCNT; } TestDwt;
typedef struct { volatile uint32_t DEMCR; } TestCoreDebug;
extern TestDwt test_dwt;
extern TestCoreDebug test_core_debug;
extern uint32_t SystemCoreClock;
#define DWT (&test_dwt)
#define CoreDebug (&test_core_debug)
#define DWT_CTRL_CYCCNTENA_Msk 1U
#define DWT_CTRL_NOCYCCNT_Msk (1U<<25)
#define CoreDebug_DEMCR_TRCENA_Msk (1U<<24)
"""
s=s.replace('    int echo = EchoIndex(port, pin);','    extern void read_probe(GPIO_TypeDef *,uint16_t); read_probe(port,pin);\n    int echo = EchoIndex(port, pin);')
s=s.replace('void Delay_us(uint32_t duration) { Sim_AdvanceUs(duration); }','void Delay_us(uint32_t duration) { extern void us_probe(uint32_t); us_probe(duration); }')
s+=r'''
TestDwt test_dwt={0,0};
TestCoreDebug test_core_debug={0};
uint32_t SystemCoreClock=72000000U;
static jmp_buf end;
static unsigned which,fails,active,inroad,indelay,visions,oled,top,passes,delays,grabs,w,nir,dt,stops,inject,frozen,retry;
static unsigned held1,held2,heldDir,heldOled,clockReads;
static uint32_t start,stamp,initialCycle;
static char ir[64];
extern uint8_t road,block;
static unsigned invalidEntry(void){return (which>=11&&which<=14)||which==22;}
static unsigned invalidLive(void){return which==15||which==16||which==19||which==21||which==23||which==24||which==25;}
static unsigned stoppedCase(void){return (which>=6&&which<=8)||which==17||which==20||invalidEntry()||invalidLive();}
static uint32_t cycles(void){return 7200000U;}
static void ck(int b,const char*n){printf("%s %s\n",b?"PASS":"FAIL",n);fails|=!b;}
static void finish(void){longjmp(end,1);}
static void clock_probe(void){
 if(active){if(inroad&&which==26&&passes==4&&++clockReads==2)tick++;return;} if(booting)return;
 Sim_AdvanceUs(1000);
 if(tick==30)Sim_SetKey(GPIO_PIN_11,0);
 if(tick==60)Sim_SetKey(GPIO_PIN_11,1);
 if(tick==90)Sim_SetKey(GPIO_PIN_11,0);
}
void read_probe(GPIO_TypeDef *p,uint16_t n){
 if(!inroad || indelay)return;
 char c=p==GPIOC?(n==GPIO_PIN_13?'1':n==GPIO_PIN_14?'2':n==GPIO_PIN_15?'3':0):
 p==GPIOA?(n==GPIO_PIN_4?'4':n==GPIO_PIN_5?'5':n==GPIO_PIN_6?'6':n==GPIO_PIN_7?'7':0):0;
 if(c&&nir<sizeof(ir)-1)ir[nir++]=c;
}
void us_probe(uint32_t duration){
 Sim_AdvanceUs(duration);
 if(!indelay)return;
 dt=tick-start-1000U;
 ck(TIM1->CCR1==held1&&TIM1->CCR2==held2,"legacy fallback retains powered drive");
 if(which==14&&dt==100)Sim_SetKey(GPIO_PIN_10,1);
}
void __real_Motor_LatchStop(MotorStopReason);
void __wrap_Motor_LatchStop(MotorStopReason r){
 __real_Motor_LatchStop(r);
 if(inject){
  ck(r==MOTOR_STOP_FAULT&&!TIM1->CCR1&&!TIM1->CCR2&&!block&&!grabs&&road==2,"actual HardFault latch zeros wheels before recheck");
  finish();
 }
}
static void after_delay(uint32_t ms){
 if(!indelay)return;
 indelay=0;
 ck(0,"100ms legacy fallback forbidden");
}
void __real_GoldDelay_ms(uint32_t);
void __wrap_GoldDelay_ms(uint32_t ms){
 if(active&&inroad&&ms==100){
  indelay=1;delays++;held1=TIM1->CCR1;held2=TIM1->CCR2;
 }
 __real_GoldDelay_ms(ms);
}
void OLED_ShowNum(uint8_t a,uint8_t b,uint32_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;if(active)oled++;}
void OLED_ShowSignedNum(uint8_t a,uint8_t b,int32_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;}
void __real_Vision_Poll(void);
void __wrap_Vision_Poll(void){
 if(++visions==20){
  active=1;start=which==24||which==27?UINT32_MAX-1000U:10000U;tick=start;road=2;block=0;
  stamp=initialCycle=which==2||which==27?UINT32_MAX-cycles()/2:333333U;
  DWT->CYCCNT=initialCycle; DWT->CTRL=0x40U; CoreDebug->DEMCR=0x80U;
  if(which==11)DWT->CTRL|=DWT_CTRL_NOCYCCNT_Msk;
  if(which==12)SystemCoreClock=71500000U;
  if(which==14)SystemCoreClock=1000U;
  if(which==22)SystemCoreClock=72000001U;
  if(which==13)SystemCoreClock=0U; /* repeat with an overflowing budget fixture below when relevant */
  Sim_SetTrack(TRACK_CENTER|TRACK_L2|TRACK_R2
    |(which==3?TRACK_L3:which==4?TRACK_R3:which==5?(TRACK_L3|TRACK_R3):0));
 }
 if(visions==21){
  ck(which==9&&!block&&!grabs&&road==2&&!Road_R2PickupPending(),"miss or invalidated pending restores ordinary services without pickup");
  retry=1;DWT->CYCCNT=stamp+=cycles()*2;Sim_SetTrack(TRACK_CENTER|TRACK_L2|TRACK_R2);
 }
 __real_Vision_Poll();
}
uint8_t __real_Motor_PollOperatorStop(void);
uint8_t __wrap_Motor_PollOperatorStop(void){
 if(active&&!inroad&&Motor_GetStopReason()==MOTOR_STOP_NONE){
  top++;
  if(top<=2){tick=start+(top==1?999U:1000U);}
  else {
   unsigned step=retry?top-5:top-2;
   if(step==1){
     if(which!=18&&which!=23&&which!=24&&which!=25)DWT->CYCCNT=stamp+cycles()-1;
     if(which!=18&&which!=25)tick+=901U;
   }
   else if(step==2||(which==26&&step==3)){
     DWT->CYCCNT=stamp+cycles()+(which==1?2592000U:0U);
     if(which==25){DWT->CYCCNT=stamp;tick++;}
     if(which==18)ck(Road_R2PickupPending()&&!grabs,"stagnant same tick did not fault");
     if(which==26&&step==2)DWT->CYCCNT=stamp+cycles()-1;
     if(which==9&&!retry)Sim_SetTrack(TRACK_M);
     else Sim_SetTrack(TRACK_CENTER);
     if(which==7)Sim_SetKey(GPIO_PIN_10,1);
     if(which==8)Motor_LatchStop(MOTOR_STOP_FAULT);
     if(which==10){inject=1;HardFault_Handler();abort();}
     if(which==15)DWT->CTRL&=~DWT_CTRL_CYCCNTENA_Msk;
     if(which==16)SystemCoreClock=64000000U;
     if(which==19)CoreDebug->DEMCR&=~CoreDebug_DEMCR_TRCENA_Msk;
     if(which==21)DWT->CTRL|=DWT_CTRL_NOCYCCNT_Msk;
   }
   if(step==1&&which==6)Sim_SetKey(GPIO_PIN_11,1);
  }
 }
 if(inroad&&passes==5&&which==17)Sim_SetKey(GPIO_PIN_10,1);
 return __real_Motor_PollOperatorStop();
}
void __real_road_2(void);
void __wrap_road_2(void){
 inroad=1;nir=0;ir[0]=0;w=0;passes++;
 __real_road_2();inroad=0;ir[nir]=0;
 printf("pass %u ir %s outputs %u cycle %lu\n",passes,ir,w,(unsigned long)DWT->CYCCNT);
 if(passes==1)ck(w==2&&!nir,"one reverse only, no gate on trigger");
 if(passes==2)ck(!w&&!nir,"reverse <1000 stays pending");
 if(passes<3)return;
 if(grabs){
   ck(Road_R2PickupPending()&&!block&&road==2&&grabs==1&&w==2,"one original async pickup starts and owns hold, no premature block");
   finish();
 }
 if(invalidEntry()){ck(nir==12&&w==2&&!delays&&!Road_R2PickupPending()&&!TIM1->CCR1&&!TIM1->CCR2&&Motor_GetStopReason()==MOTOR_STOP_FAULT,"invalid entry latches before holding or sampling again");return;}
 if(invalidLive()&&Motor_GetStopReason()!=MOTOR_STOP_NONE){ck(!nir&&!w&&!grabs&&!delays&&!Road_R2PickupPending()&&!TIM1->CCR1&&!TIM1->CCR2&&Motor_GetStopReason()==MOTOR_STOP_FAULT,"lost/stalled evidence latches and zeros, no late read, retries or fallback");return;}
 if((passes==3&&!retry)||(passes==6&&retry)){
   if(which==20){
     ck(!Road_R2PickupPending()&&!grabs&&w==2&&nir==12,"entry poll veto after powered pair");return;
   }
   ck(w==2&&nir==12&&!strncmp(ir,"123456726345",12)&&Road_R2PickupPending()&&!delays,"start issues one line-follow pair, full initial gate, then yields");
   ck(DWT->CYCCNT==stamp&&(DWT->CTRL&0x40U)&&(CoreDebug->DEMCR&0x80U),"does not reset or clobber seeded DWT registers");
   held1=TIM1->CCR1;held2=TIM1->CCR2;heldDir=GPIOB->ODR;heldOled=oled;
   printf("powered hold compare %u/%u signs %d/%d\n",held1,held2,(int)g_speed1,(int)g_speed2);
   return;
 }
 if(Motor_GetStopReason()!=MOTOR_STOP_NONE){
   ck(!nir&&!w&&!grabs,"stop actually observed before any center sample or grip");return;
 }
 if(passes==4||(retry&&passes==7)||(which==26&&passes==5)){
   ck(!nir&&!w&&!grabs&&Road_R2PickupPending()&&visions==(retry?21:20)&&TIM1->CCR1==held1&&TIM1->CCR2==held2&&GPIOB->ODR==heldDir&&oled==heldOled,"cycle deadline minus one holds exact drive; no writes/IR/services despite unrelated HAL tick");
   return;
 }
 if(which==9&&!retry)ck(nir==1&&ir[0]=='3'&&!w&&!Road_R2PickupPending(),"failed center read no output or continued active state");

 else ck(0,"unexpected road path");
}
void __real_Motor_Stop(void);
void __wrap_Motor_Stop(void){
 __real_Motor_Stop();
 if(!active||inroad||Motor_GetStopReason()==MOTOR_STOP_NONE)return;
 if(++stops==2){Sim_SetKey(GPIO_PIN_10,0);Sim_SetKey(GPIO_PIN_11,0);Motor_SetSpeed1(40);Motor_SetSpeed2(-40);}
 if(stops==4){ck(stoppedCase()&&!Road_R2PickupPending()&&!grabs&&!TIM1->CCR1&&!TIM1->CCR2&&!Motor_Arm()&&road==2&&!block&&visions==20,"stop clears ownership and no stale write or restart");finish();}
}
void __real_PWM2_SetCompare1(uint16_t); void __real_PWM2_SetCompare2(uint16_t);
void __wrap_PWM2_SetCompare1(uint16_t v){__real_PWM2_SetCompare1(v);if(inroad){ck(w%2==0,"left compare first");w++;}}
void __wrap_PWM2_SetCompare2(uint16_t v){__real_PWM2_SetCompare2(v);if(inroad){ck(w%2==1,"right compare second");w++;if(which==20&&passes==3)Sim_SetKey(GPIO_PIN_11,1);}}
ServoPickupResult __real_Servo_PickupStart(void);
ServoPickupResult __wrap_Servo_PickupStart(void){
 grabs++;
 ck((nir==3&&!strncmp(ir,"345",3))&&visions==(retry?21:20)&&!block,"center-only deadline, no vision service before grab handoff");
 ServoPickupResult r=__real_Servo_PickupStart();
 ck(r==SERVO_PICKUP_RUNNING&&!TIM1->CCR1&&!TIM1->CCR2&&!block,"original async start zeros wheels only at successful handoff");
 return r;
}
int main(int n,char**v){if(n!=2)return 2;which=atoi(v[1]);booting=1;Sim_SetTrack(TRACK_M);Sim_SetKey(GPIO_PIN_11,1);Sim_SetKey(GPIO_PIN_10,0);Sim_SetKey(GPIO_PIN_5,0);if(!setjmp(end)){FirmwareMain();return 2;}return !!fails;}
'''
wrap="Vision_Poll PWM2_SetCompare1 PWM2_SetCompare2 Servo_PickupStart Motor_PollOperatorStop Motor_LatchStop Motor_Stop road_2 GoldDelay_ms".split()
exec("with tempfile.TemporaryDirectory"+tail)
