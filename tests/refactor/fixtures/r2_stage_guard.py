import subprocess,sys,tempfile
from pathlib import Path
p=Path(sys.argv[1]).resolve()
def cmd(*a,**k): return subprocess.run(a,cwd=p,check=True,**k)
if cmd("git","rev-parse","HEAD",capture_output=True,text=True).stdout.strip()!=sys.argv[2]: raise ValueError("wrong SHA")
if cmd("git","status","--porcelain",capture_output=True).stdout: raise ValueError("dirty checkout")
cand=sys.argv[3]=="candidate"
s=(p/"tests/control/sim.c").read_text()
s='#include "motor.h"\n#include "road.h"\n#include <string.h>\n#include <stdio.h>\n'+s
s=s.replace("uint32_t HAL_GetTick(void) { return tick; }", "static void probe_clock(void); uint32_t HAL_GetTick(void) { probe_clock(); return tick; }")
s=s.replace("void Delay_ms(uint32_t duration) { Sim_AdvanceUs(duration * 1000U); }", "static void probe_delay(uint32_t); void Delay_ms(uint32_t duration) { probe_delay(duration); Sim_AdvanceUs(duration * 1000U); }")
s=s.replace("    if (booting) longjmp(boot_return, 1);",'    if (!strcmp(string,"KEY1 to Start   ")) booting=0;')
old="""    int echo = EchoIndex(port, pin);
    if (echo >= 0) return EchoLevel(&echoes[echo]);"""
assert old in s
s=s.replace("GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)", "static void probe_pin(GPIO_TypeDef *,uint16_t); GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)")
s=s.replace(old, "    probe_pin(port,pin);\n"+old)
s+=r'''
static jmp_buf end;
static unsigned failed,mode,tracked,inside,vs,os,calls,top,stopped,ir,servo,leftrev,rightrev,tail,d1000,irBefore,servoBefore;
static uint32_t stamp,offset;
static char first[12];static unsigned nfirst;
extern uint8_t road,block;
static int halted(void){return !TIM1->CCR1&&!TIM1->CCR2&&!(TIM1->BDTR&TIM_BDTR_MOE)&&!(TIM1->CCER&(TIM_CCER_CC1E|TIM_CCER_CC2E));}
static void ck(int a,const char *x){printf("%s %s\n",a?"PASS":"FAIL",x);failed|=!a;}
static void initial(char x){if(!calls&&nfirst<sizeof(first)-1)first[nfirst++]=x;}
static void probe_pin(GPIO_TypeDef *port,uint16_t pin){if(tracked&&inside&&((port==GPIOC&&(pin==GPIO_PIN_13||pin==GPIO_PIN_14||pin==GPIO_PIN_15))||(port==GPIOA&&(pin==GPIO_PIN_4||pin==GPIO_PIN_5||pin==GPIO_PIN_6||pin==GPIO_PIN_7))))ir++;}
static void probe_delay(uint32_t ms){if(tracked&&inside){printf("DY %lu\n",(unsigned long)ms);if(ms==1000&&!tail)d1000++;if(mode==9&&calls==3&&ms==100&&!tail)Sim_SetTrack(TRACK_M);}}
static void probe_clock(void){
 if(booting||tracked)return;
 Sim_AdvanceUs(1000);
 if(tick==30)Sim_SetKey(GPIO_PIN_11,0);
 if(tick==60)Sim_SetKey(GPIO_PIN_11,1);
 if(tick==90)Sim_SetKey(GPIO_PIN_11,0);
}
void OLED_ShowNum(uint8_t a,uint8_t b,uint32_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;if(tracked){os++;initial('O');}}
void OLED_ShowSignedNum(uint8_t a,uint8_t b,int32_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;}
void __real_Vision_Poll(void);
void __wrap_Vision_Poll(void){
 vs++;
 if(vs==20){
   tracked=1;stamp=mode==2?(UINT32_MAX-500U):10000U;tick=stamp;
   road=2;block=0;Sim_SetTrack(TRACK_CENTER|TRACK_L2|TRACK_R2);initial('V');
   if(mode==3)Sim_SetKey(GPIO_PIN_10,1); /* after top poll but before left write */
 }
 if(vs>20&&tracked){
   if(mode==10){ck(vs==21&&calls==1&&road==4&&tail==0&&servo==0,"R2 pending is stage-matched, cannot dispatch old R2 from R4");longjmp(end,1);}
   if(mode>=8&&vs==21){
     ck(road==2&&block==0&&tail==0,"ordinary next iteration resumes service after missed pickup");
     Sim_SetTrack(TRACK_CENTER|TRACK_L2|TRACK_R2);
   }else{
     ck((mode<3||mode>=8)&&road==3&&block==1&&tail==1,"service resumes only on ordinary iteration after successful pickup");
     ck(os==1&&leftrev==1&&rightrev==1,"only initial OLED cadence and original reverse writes");
     longjmp(end,1);
   }
 }
 __real_Vision_Poll();
}
void __real_PWM2_SetCompare1(uint16_t);
void __real_PWM2_SetCompare2(uint16_t);
void __wrap_PWM2_SetCompare1(uint16_t v){
 __real_PWM2_SetCompare1(v);
 if(tracked&&inside&&g_speed1==-10&&v==10){
   leftrev++;printf("left reverse\n");
   if(mode==4)Sim_SetKey(GPIO_PIN_11,1);
 }
}
void __wrap_PWM2_SetCompare2(uint16_t v){
 __real_PWM2_SetCompare2(v);
 if(tracked&&inside&&g_speed2==-10&&v==10){rightrev++;printf("right reverse\n");}
}
void __real_PWM1_SetCompare1(uint16_t);
void __real_PWM1_SetCompare2(uint16_t);
void __wrap_PWM1_SetCompare1(uint16_t v){__real_PWM1_SetCompare1(v);if(tracked&&inside){servo++;printf("S1=%u\n",v);}}
void __wrap_PWM1_SetCompare2(uint16_t v){__real_PWM1_SetCompare2(v);if(tracked&&inside){servo++;printf("S2=%u\n",v);}}
void __real_block_get(void);
void __wrap_block_get(void){if(tracked)tail++;__real_block_get();}
uint8_t __real_Motor_PollOperatorStop(void);
uint8_t __wrap_Motor_PollOperatorStop(void){
 if(tracked&&!inside){
  top++;
  if(top==1){offset=999;tick=stamp+offset;if(mode==10)road=4;if(mode==5)Sim_SetKey(GPIO_PIN_11,1);if(mode==7)Motor_LatchStop(MOTOR_STOP_FAULT);}
  if(top==2){offset=mode==1?1377:1000;tick=stamp+offset;if(mode==6)Sim_SetKey(GPIO_PIN_10,1);if(mode==8)Sim_SetTrack(TRACK_M);}
  printf("TOP %u elapsed %lu\n",top,(unsigned long)offset);
 }
 return __real_Motor_PollOperatorStop();
}
void __real_road_2(void);
void __wrap_road_2(void){
 inside=1;initial('A');calls++;
 ck(vs==(mode>=8&&calls==4?21:20)&&os==1,"no appended Vision/OLED during R2 dispatch");
 if(calls==1){first[nfirst]=0;ck(!strcmp(first,"VOA"),"first dispatch Vision→OLED→route");}
 irBefore=ir;servoBefore=servo;
 __real_road_2();inside=0;
 printf("R2 return call%u offset%lu stage%u block%u pwm%d/%d IR%u Servo%u\n",calls,(unsigned long)offset,road,block,g_speed1,g_speed2,ir,servo);
#ifdef P2_CANDIDATE
 if(mode!=3&&mode!=4&&calls<=2){
   ck(top==calls-1&&road==2&&block==0&&ir==irBefore&&servo==servoBefore&&tail==0,"initial or 999ms dispatch cannot reach pickup");
   ck(leftrev==1&&rightrev==1&&TIM1->CCR1==10&&TIM1->CCR2==10&&d1000==0,"reverse held, no rewrite and no legacy blocking 1000ms delay");
   ck(Road_R2ReversePending(),"pending stays latched before boundary");
 }
 if(mode>=8&&calls==3){
   ck(top==2&&offset==1000&&tail==0&&road==2&&block==0&&!Road_R2ReversePending(),"deadline rejected old pickup gates without rearming reverse");
 }
 if(mode<3&&calls==3){
   ck(top==2&&(offset==1000||offset==1377)&&tail==1&&road==3&&block==1&&!Road_R2ReversePending(),"deadline/late/wrapped dispatch executes old pickup once");
 }
#else
 ck(calls==1&&d1000==1&&tail==1&&road==3&&block==1,"legacy R2 consumed blocking delay and pickup in same dispatch");
#endif
}
void __real_Motor_Stop(void);
void __wrap_Motor_Stop(void){
 __real_Motor_Stop();
 if(!tracked||inside||Motor_GetStopReason()==MOTOR_STOP_NONE)return;
 stopped++;
 if(stopped==2){Sim_SetKey(GPIO_PIN_10,0);Sim_SetKey(GPIO_PIN_11,0);Motor_SetSpeed1(40);Motor_SetSpeed2(40);}
 if(stopped==5){
    ck(halted()&&!Motor_Arm()&&vs==20&&os==1&&tail==0&&road==2&&block==0&&ir==0&&servo==0,"stop/fault never resumes or runs pickup or services");
    ck(leftrev==(mode==3?0:1)&&rightrev==(mode<=4?0:1),"stop keeps existing left-before-right output behavior");
    ck(Motor_GetStopReason()==(mode==7?MOTOR_STOP_FAULT:MOTOR_STOP_OPERATOR),"correct terminal reason");
#ifdef P2_CANDIDATE
    ck(!Road_R2ReversePending(),"terminal loop cleared pending without reset or rearm");
#endif
    longjmp(end,1);
 }
}
int main(int n,char **v){if(n!=2)return 2;mode=atoi(v[1]);booting=1;Sim_SetTrack(TRACK_M);Sim_SetKey(GPIO_PIN_11,1);Sim_SetKey(GPIO_PIN_10,0);Sim_SetKey(GPIO_PIN_5,0);if(!setjmp(end)){FirmwareMain();return 2;}return !!failed;}
'''
wrap="Vision_Poll PWM2_SetCompare1 PWM2_SetCompare2 PWM1_SetCompare1 PWM1_SetCompare2 block_get Motor_PollOperatorStop road_2 Motor_Stop".split()
with tempfile.TemporaryDirectory(prefix="p2a-main-") as tmp:
 t=Path(tmp);(t/"sim.c").write_text(s)
 opts="-std=c11 -O0 -ffunction-sections -fdata-sections -DSTM32F103xB -DUSE_HAL_DRIVER -Wno-int-to-pointer-cast -Wno-pointer-to-int-cast -Itests/control -ICore/Inc -IDrivers/STM32F1xx_HAL_Driver/Inc -IDrivers/CMSIS/Device/ST/STM32F1xx/Include -IDrivers/CMSIS/Include".split()
 if cand:opts+=["-DP2_CANDIDATE"]
 cmd("cc",*opts,"-Dmain=FirmwareMain","-c","Core/Src/main.c","-o",str(t/"main.o"))
 units=[f"Core/Src/{x}.c" for x in "road Irtracking Servo Key motor stm32f1xx_it stm32f1xx_hal_msp Sonic PWM1 PWM2 Vision".split()]
 cmd("cc",*opts,*units,str(t/"main.o"),str(t/"sim.c"),"-Wl,--gc-sections",*[f"-Wl,--wrap={x}" for x in wrap],"-o",str(t/"run"))
 for i in [10]:
    print("case",i,flush=True);cmd(str(t/"run"),str(i),timeout=4)
