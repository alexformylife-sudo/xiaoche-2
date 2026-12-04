from pathlib import Path
g1=Path(__file__).with_name('r7_g1_template.py').read_text()
setup=g1.split("\ns+=r'''",1)[0].replace("assert sys.argv[2]=='e17541785b5da4d39a5ceca33bdb5c2979abd59a'","").replace('range(19)','range(34)')
exec(setup)
s+=r'''
TestDwt test_dwt;TestCoreDebug test_core_debug;uint32_t SystemCoreClock=72000000U;
static jmp_buf end;
static unsigned which,fail,active,inroad,visions,oled,top,dispatch,irn,writes,held1,held2,heldDir,heldEnable,heldOled,stops,latches,inHandler,clockReads,retry;
static uint32_t stamp,start;
static char ir[64];
extern uint8_t road;
static int off(void){return !TIM1->CCR1&&!TIM1->CCR2&&!(TIM1->BDTR&TIM_BDTR_MOE)&&!(TIM1->CCER&(TIM_CCER_CC1E|TIM_CCER_CC2E));}
static void ck(int b,const char*n){printf("%s %s\n",b?"PASS":"FAIL",n);fail|=!b;}
static void done(void){longjmp(end,1);}
static unsigned invalid_entry(void){return which>=12&&which<=15;}
static unsigned entry_key(void){return which==24||which==25||which==26;}
static unsigned fault_expected(void){return invalid_entry()||(which>=16&&which<=20)||which==27||which==28||which==33;}
static void key(uint16_t pin){printf("KEY in dispatch %u IR %u\n",dispatch,irn);Sim_SetKey(pin,1);}
static void clock_probe(void){
 if(active){
   if(inroad&&which==22&&dispatch==2&&++clockReads==2)tick++;
   if(inroad&&which==30&&dispatch==1&&++clockReads==2)tick++;
   return;
 }
 if(booting)return;Sim_AdvanceUs(1000);
 if(tick==30)Sim_SetKey(GPIO_PIN_11,0);if(tick==60)Sim_SetKey(GPIO_PIN_11,1);if(tick==90)Sim_SetKey(GPIO_PIN_11,0);
}
void read_probe(GPIO_TypeDef *p,uint16_t n){
 if(!inroad)return;
 char c=p==GPIOC?(n==GPIO_PIN_13?'1':n==GPIO_PIN_14?'2':n==GPIO_PIN_15?'3':0):
 p==GPIOA?(n==GPIO_PIN_4?'4':n==GPIO_PIN_5?'5':n==GPIO_PIN_6?'6':n==GPIO_PIN_7?'7':0):0;
 if(c&&irn<sizeof(ir)-1)ir[irn++]=c;
 if(which==10&&dispatch==3&&irn==7)key(GPIO_PIN_11);
 if(which==11&&dispatch==3&&irn==1)key(GPIO_PIN_10);
}
void us_probe(uint32_t dur){Sim_AdvanceUs(dur);}
static void after_delay(uint32_t ms){(void)ms;}
void __real_GoldDelay_ms(uint32_t);
void __wrap_GoldDelay_ms(uint32_t ms){if(inroad)ck(0,"no synchronous delay during exact G2 finish path");__real_GoldDelay_ms(ms);}
void OLED_ShowNum(uint8_t a,uint8_t b,uint32_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;if(active)oled++;}
void OLED_ShowSignedNum(uint8_t a,uint8_t b,int32_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;}
void __real_Vision_Poll(void);
void __wrap_Vision_Poll(void){
 if(++visions==20){
  active=1;start=which==20||which==29?UINT32_MAX:10000U;tick=start;road=7;
  stamp=DWT->CYCCNT=which==2||which==29?UINT32_MAX-2500000U:313131U;
  DWT->CTRL=0x40U;CoreDebug->DEMCR=0x80U;
  if(which==12)DWT->CTRL|=DWT_CTRL_NOCYCCNT_Msk;
  if(which==13)SystemCoreClock=71500000U;
  if(which==14)SystemCoreClock=0U;
  if(which==15)SystemCoreClock=500000U;
  if(which==24)key(GPIO_PIN_10);
  Sim_SetTrack(which==3?TRACK_L3|TRACK_L2:which==4?TRACK_R3|TRACK_R2:which==5?TRACK_L3:which==6?TRACK_R3:which==7?TRACK_M:TRACK_ALL);
 }
 if(visions==21){
  if(which==23){ck(road==4&&dispatch==1&&latches==0,"R7 pending cannot dispatch from R4 or latch FINISH");done();}
  ck((which==7||which==8)&&road==7&&!Road_R7FinishPending()&&!latches,"missing first or second sample resumes ordinary cadence");
  retry=1;Sim_SetTrack(TRACK_ALL);DWT->CYCCNT=stamp+=8150000U;
 }
 __real_Vision_Poll();
}
uint8_t __real_Motor_PollOperatorStop(void);
uint8_t __wrap_Motor_PollOperatorStop(void){
 if(active&&!inroad&&Motor_GetStopReason()==MOTOR_STOP_NONE){
  ++top;
  if(which==23){road=4;return __real_Motor_PollOperatorStop();}
  unsigned step=retry?(which==7?top-1:top-3):top;
  if(step==1){
    if(which!=19&&which!=20&&which!=21&&which!=30)DWT->CYCCNT=stamp+7199999U;
    if(which!=21)tick+=201U;
    if(which==9)key(GPIO_PIN_10);
    if(which==27)Motor_LatchStop(MOTOR_STOP_FAULT);
    if(which==28){inHandler=1;HardFault_Handler();abort();}
  }
  if(step==2||((which==22||which==30)&&step==3)){
    DWT->CYCCNT=stamp+7200000U+(which==1?1332000U:0U);
    if(which==8&&!retry)Sim_SetTrack(TRACK_M);
    if(which==16)DWT->CTRL &= ~DWT_CTRL_CYCCNTENA_Msk;
    if(which==17)CoreDebug->DEMCR &= ~CoreDebug_DEMCR_TRCENA_Msk;
    if(which==18)SystemCoreClock=64000000U;
    if(which==11)Sim_SetTrack(TRACK_M);
    if(which==31)key(GPIO_PIN_10);
    if(which==33)DWT->CTRL |= DWT_CTRL_NOCYCCNT_Msk;
    if(which==22&&step==2)DWT->CYCCNT=stamp+7199999U;
    if(which==30&&step==2)DWT->CYCCNT=stamp+7199999U;
  }
 }
 if(inroad&&which==32&&dispatch==3)key(GPIO_PIN_10);
 return __real_Motor_PollOperatorStop();
}
void __real_road_7(void);
void __wrap_road_7(void){
 inroad=1;dispatch++;irn=writes=clockReads=0;
 __real_road_7();inroad=0;ir[irn]=0;
 printf("R7 dispatch %u reads %s writes %u DWT %lu stop %u\n",dispatch,ir,writes,(unsigned long)DWT->CYCCNT,Motor_GetStopReason());
 if(entry_key()){
  ck(!Road_R7FinishPending()&&!latches,"entry key blocks pending");return;
 }
 if(invalid_entry()){
  ck(irn==14&&writes==2&&!Road_R7FinishPending()&&Motor_GetStopReason()==MOTOR_STOP_FAULT&&off(),"unsupported entry stops without extra sample or fallback");return;
 }
 if(Motor_GetStopReason()==MOTOR_STOP_FAULT){ck(!irn&&!writes&&!latches&&off(),"live clock fault latches and zeros before recheck");return;}
 if(Motor_GetStopReason()==MOTOR_STOP_FINISH){
  ck(irn==7&&!strcmp(ir,"1234567")&&!writes&&latches==1&&off()&&road==7&&!Road_R7FinishPending(),"exact second all-seven marks one FINISH without wheel rewrite or stage advance");return;
 }
 if(Motor_GetStopReason()==MOTOR_STOP_OPERATOR){
  ck((which==10?irn==7:irn==0)&&!writes&&!latches&&!Road_R7FinishPending(),"stop polled before recheck or after matching recheck, before FINISH");return;
 }
 unsigned entry=dispatch==1||(retry&&dispatch==(which==7?2:4));
 if(entry){
   if(which==7&&!retry){ck(irn==8&&writes==2&&!Road_R7FinishPending(),"first marker miss keeps normal cadence");return;}
   ck(irn==14&&!strcmp(ir,"12345671234567")&&writes==2&&Road_R7FinishPending()&&DWT->CYCCNT==stamp&&(DWT->CTRL&0x40U)&&(CoreDebug->DEMCR&0x80U),"ordered running and first seven, no count reset, arms only");
   held1=TIM1->CCR1;held2=TIM1->CCR2;heldDir=GPIOB->ODR;heldEnable=TIM1->BDTR&TIM_BDTR_MOE;heldOled=oled;
   if(which>=3&&which<=6)ck(g_speed1==(which==3?-13:which==4?47:which==5?-1:35)&&g_speed2==(which==3?47:which==4?-13:which==5?35:-1),"exact signed output from actual input stimulus");
 }else if(which==8&&!retry&&dispatch==3){
   ck(irn==1&&!writes&&!Road_R7FinishPending()&&!latches,"failed second check ends pending without actuation");
 }else if(which==11&&dispatch==3){
   ck(irn==1&&!writes&&!Road_R7FinishPending()&&!latches,"key during missing test can't generate FINISH");
 }else {
   ck(!writes&&!irn&&Road_R7FinishPending()&&TIM1->CCR1==held1&&TIM1->CCR2==held2&&GPIOB->ODR==heldDir&&(TIM1->BDTR&TIM_BDTR_MOE)==heldEnable&&visions==(retry?21:20)&&oled==heldOled,"pending preserves exact registers with no wheel/IR/Vision/OLED activity");
 }
}
void __real_PWM2_SetCompare1(uint16_t);void __real_PWM2_SetCompare2(uint16_t);
void __wrap_PWM2_SetCompare1(uint16_t v){__real_PWM2_SetCompare1(v);if(inroad){ck(writes%2==0,"left PWM before right");++writes;if(which==25)key(GPIO_PIN_11);}}
void __wrap_PWM2_SetCompare2(uint16_t v){__real_PWM2_SetCompare2(v);if(inroad){ck(writes%2==1,"right PWM after left");++writes;if(which>=3&&which<=6)Sim_SetTrack(TRACK_ALL);if(which==26)key(GPIO_PIN_11);}}
void __real_Motor_LatchStop(MotorStopReason);
void __wrap_Motor_LatchStop(MotorStopReason r){
 __real_Motor_LatchStop(r);if(active&&r==MOTOR_STOP_FINISH)++latches;
 if(inHandler){ck(r==MOTOR_STOP_FAULT&&off()&&!latches&&road==7,"actual HardFault handler latches zero before later finish");done();}
}
void __real_Motor_Stop(void);
void __wrap_Motor_Stop(void){
 __real_Motor_Stop();
 if(!active||inroad||Motor_GetStopReason()==MOTOR_STOP_NONE)return;
 if(++stops==2){Sim_SetKey(GPIO_PIN_10,0);Sim_SetKey(GPIO_PIN_11,0);Motor_SetSpeed1(40);Motor_SetSpeed2(-40);}
 if(stops==3){Sim_SetKey(GPIO_PIN_11,1);Sim_SetKey(GPIO_PIN_10,1);}
 if(stops==5){
   MotorStopReason expected=(which>=9&&which<=11)||entry_key()||which==31||which==32?MOTOR_STOP_OPERATOR:fault_expected()?MOTOR_STOP_FAULT:MOTOR_STOP_FINISH;
   ck(Motor_GetStopReason()==expected&&off()&&!Motor_Arm()&&road==7&&!Road_R7FinishPending()&&latches==(expected==MOTOR_STOP_FINISH),"terminal clears pending, stale writes/rearm blocked, unchanged terminal reason");
   done();
 }
}
int main(int n,char **v){if(n!=2)return 2;which=atoi(v[1]);booting=1;Sim_SetTrack(TRACK_M);Sim_SetKey(GPIO_PIN_11,1);Sim_SetKey(GPIO_PIN_10,0);Sim_SetKey(GPIO_PIN_5,0);if(!setjmp(end)){FirmwareMain();return 2;}return !!fail;}
'''
wrap="Vision_Poll PWM2_SetCompare1 PWM2_SetCompare2 Motor_PollOperatorStop road_7 Motor_Stop Motor_LatchStop GoldDelay_ms".split()
exec("with tempfile.TemporaryDirectory"+tail)
