import subprocess,sys,tempfile
from pathlib import Path
p=Path(sys.argv[1]).resolve()
def cmd(*a,**k): return subprocess.run(a,cwd=p,check=True,**k)
assert cmd("git","rev-parse","HEAD",capture_output=True,text=True).stdout.strip()==sys.argv[2] and not cmd("git","status","--porcelain",capture_output=True).stdout
cand=sys.argv[3]=="candidate"
s='#include "motor.h"\n#include "road.h"\n#include <string.h>\n#include <stdio.h>\n'+(p/"tests/control/sim.c").read_text()
s=s.replace("uint32_t HAL_GetTick(void) { return tick; }","static void clock_probe(void); uint32_t HAL_GetTick(void) { clock_probe(); return tick; }")
s=s.replace("void Delay_ms(uint32_t duration) { Sim_AdvanceUs(duration * 1000U); }","static void delay_probe(uint32_t); void Delay_ms(uint32_t duration) { delay_probe(duration); Sim_AdvanceUs(duration * 1000U); }")
s=s.replace("    if (booting) longjmp(boot_return, 1);",'    if (!strcmp(string,"KEY1 to Start   ")) booting=0;')
s=s.replace("GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)", "static void pin_probe(GPIO_TypeDef *,uint16_t); GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)")
k="    int echo = EchoIndex(port, pin);"
assert k in s
s=s.replace(k,"    pin_probe(port,pin);\n"+k)
s+=r'''
static jmp_buf end;
static unsigned failed,mode,tracked,inside,vs,os,calls,top,stopped,ir,servo,pwm,releaseCount,delay100,delay20,innerStop,entry_delay;
static uint32_t stamp,offset,settleStamp;
static char initialOrder[12];static unsigned ninitial;
extern uint8_t road,block;
extern int Vplace;
static int off(void){return !TIM1->CCR1&&!TIM1->CCR2&&!(TIM1->BDTR&TIM_BDTR_MOE)&&!(TIM1->CCER&(TIM_CCER_CC1E|TIM_CCER_CC2E));}
static int zero(void){return !TIM1->CCR1&&!TIM1->CCR2;}
static void ck(int a,const char *x){printf("%s %s\n",a?"PASS":"FAIL",x);failed|=!a;}
static void order(char c){if(!calls&&ninitial<sizeof(initialOrder)-1)initialOrder[ninitial++]=c;}
static void pin_probe(GPIO_TypeDef *p,uint16_t pin){if(tracked&&inside&&((p==GPIOC&&(pin==GPIO_PIN_13||pin==GPIO_PIN_14||pin==GPIO_PIN_15))||(p==GPIOA&&(pin==GPIO_PIN_4||pin==GPIO_PIN_5||pin==GPIO_PIN_6||pin==GPIO_PIN_7))))ir++;}
static void delay_probe(uint32_t ms){if(tracked&&inside){printf("DY %lu\n",(unsigned long)ms);if(ms==100&&!releaseCount)delay100++;if(ms==20&&!releaseCount)delay20++;if(!releaseCount&&innerStop>=2&&ms!=20&&ms!=100&&!entry_delay)entry_delay=ms;}}
static void clock_probe(void){
 if(booting||tracked)return;Sim_AdvanceUs(1000);
 if(tick==30)Sim_SetKey(GPIO_PIN_11,0);if(tick==60)Sim_SetKey(GPIO_PIN_11,1);if(tick==90)Sim_SetKey(GPIO_PIN_11,0);
}
void OLED_ShowNum(uint8_t a,uint8_t b,uint32_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;if(tracked){os++;order('O');}}
void OLED_ShowSignedNum(uint8_t a,uint8_t b,int32_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;}
void __real_Vision_Poll(void);
void __wrap_Vision_Poll(void){
 vs++;
 if(vs==20){
   tracked=1;stamp=mode==2?UINT32_MAX-110U:10000U;tick=stamp;road=3;block=mode!=8;Vplace=4;Sim_SetTrack(mode==9?TRACK_M:TRACK_ALL);order('V');
   if(mode==3)Sim_SetKey(GPIO_PIN_10,1);
 }
 if(tracked&&vs>20){
   if(mode==9){ck(vs==21&&calls==1&&road==3&&block==1&&!releaseCount&&!delay20&&!innerStop,"missing first cross continues ordinary service without stop/placement");longjmp(end,1);}
   if(mode==11){ck(vs==21&&calls==1&&road==4&&!releaseCount&&zero(),"pending is stage-matched, cannot dispatch old R3 from R4");longjmp(end,1);}
   if(mode==10&&vs==21){ck(road==3&&block==1&&!releaseCount&&innerStop==1,"failed second cross continues ordinary service");Sim_SetTrack(TRACK_ALL);stamp+=1000;tick=stamp;}
   else {
    ck((mode<3||mode==10||mode==16)&&road==4&&!block&&releaseCount==1&&delay20==0,"ordinary service resumes after complete original release path");
    ck(os==1,"OLED cadence unchanged");
    longjmp(end,1);
   }
 }
 __real_Vision_Poll();
}
void __real_PWM2_SetCompare1(uint16_t);void __real_PWM2_SetCompare2(uint16_t);
void __wrap_PWM2_SetCompare1(uint16_t v){__real_PWM2_SetCompare1(v);if(tracked&&inside){pwm++;printf("L%u:%d\n",v,g_speed1);}}
void __wrap_PWM2_SetCompare2(uint16_t v){__real_PWM2_SetCompare2(v);if(tracked&&inside){pwm++;printf("R%u:%d\n",v,g_speed2);}}
void __real_PWM1_SetCompare1(uint16_t);void __real_PWM1_SetCompare2(uint16_t);
void __wrap_PWM1_SetCompare1(uint16_t v){__real_PWM1_SetCompare1(v);if(tracked&&inside){servo++;printf("S1=%u\n",v);}}
void __wrap_PWM1_SetCompare2(uint16_t v){__real_PWM1_SetCompare2(v);if(tracked&&inside){servo++;printf("S2=%u\n",v);}}
void __real_block_release(void);
void __wrap_block_release(void){if(tracked&&inside)releaseCount++;__real_block_release();}
uint8_t __real_Motor_PollOperatorStop(void);
uint8_t __wrap_Motor_PollOperatorStop(void){
 if(tracked&&!inside){
  top++;
  if(top==1){offset=99;tick=stamp+offset;if(mode==5)Sim_SetKey(GPIO_PIN_11,1);if(mode==7)Motor_LatchStop(MOTOR_STOP_FAULT);if(mode==11)road=4;}
  if(top==2){offset=mode==1?177:100;tick=stamp+offset;settleStamp=tick;if(mode==6)Sim_SetKey(GPIO_PIN_10,1);if(mode==10)Sim_SetTrack(TRACK_M);}
  if(mode!=10&&(top==3||top==4)){offset=top==3?19:(mode==1?27:20);tick=settleStamp+offset;
     if(mode==13&&top==3)Sim_SetKey(GPIO_PIN_11,1);
     if(mode==14&&top==4)Sim_SetKey(GPIO_PIN_10,1);
     if(mode==15&&top==3)Motor_LatchStop(MOTOR_STOP_FAULT);
     if(mode==16&&top==3){Vplace=-1;Sim_SetTrack(TRACK_M);}
  }
  if(mode==10&&(top==4||top==5)){offset=top==4?99:100;tick=stamp+offset;if(top==5)settleStamp=tick;}
  if(mode==10&&(top==6||top==7)){offset=top==6?19:20;tick=settleStamp+offset;}
  printf("TOP %u elapsed %lu clock %lu\n",top,(unsigned long)offset,(unsigned long)tick);
 }
 return __real_Motor_PollOperatorStop();
}
void __real_road_3(void);
void __wrap_road_3(void){
 inside=1;order('A');calls++;
 unsigned i=ir,w=pwm,v=servo,st=innerStop;
 ck(vs==(mode==10&&calls>=4?21:20)&&os==1,"no unrelated Vision/OLED on initial/pending/deadline dispatch");
 if(calls==1){initialOrder[ninitial]=0;ck(!strcmp(initialOrder,"VOA"),"first dispatch Vision→OLED→route");}
 __real_road_3();inside=0;
 printf("R3 return call%u offset%lu stage%u block%u chosen%d pwm%d/%d IR%u Servo%u\n",calls,(unsigned long)offset,road,block,Vplace,g_speed1,g_speed2,ir,servo);
#ifdef P2_CANDIDATE
 if((calls==1&&mode!=3&&mode!=4&&mode!=8&&mode!=9)||(mode==10&&calls==4)){
   ck(road==3&&block==1&&ir-i==14&&pwm-w==4&&innerStop-st==1&&zero()&&servo==v&&!releaseCount&&!delay100&&Vplace==4&&Road_R3CrossPending(),"first confirmed cross stops exactly once, arms no placement");
 }
 if(calls==2||(mode==10&&calls==5)){
   ck((mode<3||mode==6||mode==10||mode>=12)&&offset==99&&ir==i&&pwm==w&&innerStop==st&&servo==v&&!releaseCount&&!delay100&&Vplace==4&&Road_R3CrossPending(),"99 ms holds without resample, rewrite, release or service");
 }
 if(((mode<3||mode>=13)&&calls==3)||(mode==10&&calls==6)){
    ck((offset==100||offset==177)&&ir-i==7&&innerStop-st==1&&pwm-w==2&&zero()&&servo==v&&!delay20&&!releaseCount&&road==3&&block==1&&Vplace==4&&!g_placement_used_fallback&&Road_R3CrossPending(),"second IR cross and second stop arm 20ms pending without target selection or output");
 }
 if(((mode<3||mode==14||mode==16)&&calls==4)||(mode==10&&calls==7)){
    ck(offset==19&&ir==i&&pwm==w&&innerStop==st&&servo==v&&!releaseCount&&!delay20&&!g_placement_used_fallback&&Road_R3CrossPending(),"19ms parked: no extra IR, PWM, servo, target selection or service");
 }
 if(((mode<3||mode==16)&&calls==5)||(mode==10&&calls==8)){
    ck((offset==20||offset==27)&&ir==i&&innerStop==st&&!delay20&&releaseCount==1&&road==4&&!block&&!Road_R3CrossPending(),"20ms deadline or late dispatch launches exactly one original placement with no third IR check");
    ck((mode==16?(Vplace==-1&&g_placement_used_fallback&&entry_delay==50):(Vplace==4&&!g_placement_used_fallback&&entry_delay==400)),"target read live at launch, old signed fallback/ring4 profile");
 }
 if(mode==10&&calls==3)ck(ir-i==1&&pwm==w&&innerStop==st&&servo==v&&road==3&&block==1&&!releaseCount&&!Road_R3CrossPending(),"failed second gate only resamples; no new actuator output");
#else
 ck(calls==1&&delay100==1&&delay20==1&&innerStop==2&&ir==21&&releaseCount==1&&road==4&&!block,"legacy first 100ms blocks in same dispatch and then release");
#endif
}
void __real_Motor_Stop(void);
void __wrap_Motor_Stop(void){
 __real_Motor_Stop();
 if(tracked&&inside){innerStop++;if((mode==4&&innerStop==1)||(mode==12&&innerStop==2))Sim_SetKey(GPIO_PIN_11,1);return;}
 if(!tracked||Motor_GetStopReason()==MOTOR_STOP_NONE)return;
 stopped++;
 if(stopped==2){Sim_SetKey(GPIO_PIN_10,0);Sim_SetKey(GPIO_PIN_11,0);Motor_SetSpeed1(40);Motor_SetSpeed2(40);}
 if(stopped==5){
   ck(off()&&!Motor_Arm()&&vs==20&&os==1&&!releaseCount&&road==3&&servo==0&&!delay20,"terminal path prevents pickup/placement or re-arm");
   ck(Motor_GetStopReason()==((mode==7||mode==15)?MOTOR_STOP_FAULT:mode==8?MOTOR_STOP_PLACEMENT:MOTOR_STOP_OPERATOR),"terminal reason unchanged");
#ifdef P2_CANDIDATE
   ck(!Road_R3CrossPending()&&!Road_R2ReversePending(),"terminal loop clears both pending gates");
#endif
   longjmp(end,1);
 }
}
int main(int n,char **v){if(n!=2)return 2;mode=atoi(v[1]);booting=1;Sim_SetTrack(TRACK_M);Sim_SetKey(GPIO_PIN_11,1);Sim_SetKey(GPIO_PIN_10,0);Sim_SetKey(GPIO_PIN_5,0);if(!setjmp(end)){FirmwareMain();return 2;}return !!failed;}
'''
wrap="Vision_Poll PWM2_SetCompare1 PWM2_SetCompare2 PWM1_SetCompare1 PWM1_SetCompare2 block_release Motor_PollOperatorStop road_3 Motor_Stop".split()
with tempfile.TemporaryDirectory(prefix="p2b-main-") as tmp:
 t=Path(tmp);(t/"sim.c").write_text(s)
 opts="-std=c11 -O0 -ffunction-sections -fdata-sections -DSTM32F103xB -DUSE_HAL_DRIVER -Wno-int-to-pointer-cast -Wno-pointer-to-int-cast -Itests/control -ICore/Inc -IDrivers/STM32F1xx_HAL_Driver/Inc -IDrivers/CMSIS/Device/ST/STM32F1xx/Include -IDrivers/CMSIS/Include".split()
 if cand:opts+=["-DP2_CANDIDATE"]
 cmd("cc",*opts,"-Dmain=FirmwareMain","-c","Core/Src/main.c","-o",str(t/"main.o"))
 units=[f"Core/Src/{x}.c" for x in "road Irtracking Servo Key motor stm32f1xx_it stm32f1xx_hal_msp Sonic PWM1 PWM2 Vision".split()]
 cmd("cc",*opts,*units,str(t/"main.o"),str(t/"sim.c"),"-Wl,--gc-sections",*[f"-Wl,--wrap={x}" for x in wrap],"-o",str(t/"run"))
 for i in range(17 if cand else 1):
    print("case",i,flush=True);cmd(str(t/"run"),str(i),timeout=4)
