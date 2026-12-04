import hashlib,re,subprocess,sys,tempfile
from pathlib import Path
p=Path(sys.argv[1]).resolve()
def cmd(*a,**k): return subprocess.run(a,cwd=p,check=True,**k)
assert cmd('git','rev-parse','HEAD',capture_output=True,text=True).stdout.strip()==sys.argv[2]
assert not cmd('git','status','--porcelain',capture_output=True).stdout
f=(p/'Core/Src/Delay.c').read_bytes()
match=re.search(rb'void Delay_ms\(uint32_t xms\)(\s*\{.*?\n\})',f,re.S)
assert match and hashlib.sha256(match[1]).hexdigest()=="9592607172aba148296b7882410c858a65e4d5bfa9a367a62958b94e902d562c"
s='#include "motor.h"\n#include "road.h"\n#include "Servo.h"\n#include <stdio.h>\n#include <string.h>\n'+(p/'tests/control/sim.c').read_text()
s=s.replace("uint32_t HAL_GetTick(void) { return tick; }","static void clock_probe(void); uint32_t HAL_GetTick(void) { clock_probe(); return tick; }")
s=s.replace("void Delay_ms(uint32_t duration) { Sim_AdvanceUs(duration * 1000U); }","void GoldDelay_ms(uint32_t); static void after_delay(uint32_t); void Delay_ms(uint32_t duration) { GoldDelay_ms(duration); after_delay(duration); }")
s=s.replace("    if (booting) longjmp(boot_return, 1);","    if (!strcmp(string,\"KEY1 to Start   \")) booting=0;")
s+=r'''
static jmp_buf end;
static unsigned which,failed,tracking,inR2,inGrip,vs,os,top,stopped,grabs,servos,wheelsL,wheelsR,pressed,fault,tailServo,trackAfter,done,ticks,due,legacy,legacyPolls;
static uint32_t start,gripTick,holdStart;
static unsigned held1,held2,hold1,hold2,beforeClr,ageTurn;
static uint32_t waits[]={500,1000,1500,1300};
static uint32_t regular_times[]={500,1500,3000,4300};
static uint32_t late_times[]={1177,2177,3677,4977};
extern uint8_t road,block;
static unsigned ms(void){return (unsigned)(tick-gripTick);}
static int off(void){return !TIM1->CCR1&&!TIM1->CCR2&&!(TIM1->BDTR&TIM_BDTR_MOE)&&!(TIM1->CCER&(TIM_CCER_CC1E|TIM_CCER_CC2E));}
static int servo_enabled(void){return (TIM2->CR1&TIM_CR1_CEN)&&((TIM2->CCER&(TIM_CCER_CC1E|TIM_CCER_CC2E))==(TIM_CCER_CC1E|TIM_CCER_CC2E));}
static void ck(int b,const char *n){printf("%s %s\n",b?"PASS":"FAIL",n);failed|=!b;}
static void press(unsigned ch,const char *at){
 if(pressed)return;pressed=1;
 held1=TIM2->CCR1;held2=TIM2->CCR2;
 printf("PRESS +%u %s PA%u hold%u/%u\n",ms(),at,ch==GPIO_PIN_11?11:10,held1,held2);
 Sim_SetKey(ch,1);
}
static void clock_probe(void){
 if(booting||tracking)return;Sim_AdvanceUs(1000);
 if(tick==30)Sim_SetKey(GPIO_PIN_11,0);if(tick==60)Sim_SetKey(GPIO_PIN_11,1);if(tick==90)Sim_SetKey(GPIO_PIN_11,0);
}
static void after_delay(uint32_t ms){
 if(legacy&&inGrip)printf("LEG DELAY %lu offsets %u\n",(unsigned long)ms, (unsigned)(tick-gripTick));
 if(tracking&&inR2&&ms==100&&(which==23||(which==27&&vs==20))&&!grabs)Sim_SetTrack(TRACK_M);
}
void OLED_ShowNum(uint8_t a,uint8_t b,uint32_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;if(tracking)os++;}
void OLED_ShowSignedNum(uint8_t a,uint8_t b,int32_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;}
void __real_block_get(void);
void __wrap_block_get(void){ck(0,"production R2 cannot invoke legacy blocking block_get");__real_block_get();}
void __real_Vision_Poll(void);
void __wrap_Vision_Poll(void){
 vs++;
 if(vs==20){
   tracking=1;start=which==2?UINT32_MAX-1150U:10000U;tick=start;
   road=2;block=0;Sim_SetTrack((which==22||which==26)?TRACK_M:TRACK_CENTER|TRACK_L2|TRACK_R2);
   if(which==25){
      legacy=1;inR2=1;inGrip=1;gripTick=tick;
      __real_block_get();
      ck(ms()==4300&&block==1&&wheelsL==1&&wheelsR==1&&servos==4&&legacyPolls==4304&&servo_enabled(),"externally kept legacy direct waveform and four original delays unchanged when idle");longjmp(end,1);
   }
 }
 if(tracking&&vs==21&&(which==26||which==27)){
   ck(road==2&&!block&&!grabs&&!servos,"missed pickup resumes services before a new search");
   Sim_SetTrack(TRACK_CENTER|TRACK_L2|TRACK_R2);
 }else if(tracking&&vs>20){
    if(which<=2||which>=26)ck(road==3&&block==1&&done==1&&grabs==1&&servos==4&&trackAfter==1&&tailServo==1&&wheelsL==1&&wheelsR==1&&ticks==8&&!Road_R2PickupPending(),"sole successful scheduler handoff keeps service after completion");
    else if(which==24)ck(road==4&&grabs==1&&ticks==0&&!servos&&!block&&!tailServo,"stage mismatch cannot dispatch pickup from R4");
    else ck((which==22||which==23)&&road==2&&!block&&!grabs&&!servos&&!tailServo,"one of old pickup gates misses then normal services without grab");
    ck(os==1,"OLED/Vision cadence respected");longjmp(end,1);
 }
 __real_Vision_Poll();
}
void __real_PWM2_SetCompare1(uint16_t);void __real_PWM2_SetCompare2(uint16_t);
void __wrap_PWM2_SetCompare1(uint16_t v){__real_PWM2_SetCompare1(v);if(inGrip){printf("W1 %u t%u\n",v,ms());wheelsL++;if(which==4)press(GPIO_PIN_11,"after-left-zero");}}
void __wrap_PWM2_SetCompare2(uint16_t v){__real_PWM2_SetCompare2(v);if(inGrip){printf("W2 %u t%u\n",v,ms());wheelsR++;if(which==5)press(GPIO_PIN_10,"after-both-zero");}}
static void servo(unsigned ch,unsigned v){
 if(inGrip){
  unsigned vals[]={1611,1011,833,1011};++servos;
  printf("SERVO slot%u CH%u=%u t%u tick%lu\n",servos,ch,v,ms(),(unsigned long)tick);
  ck(servos<=4&&ch==1+((servos-1)%2)&&v==vals[servos-1]&&ms()==(which==1?late_times:regular_times)[servos-1],"CCR order, width, exact or late reanchored hold sequence");
  if(which==7+2*(servos-1))press(GPIO_PIN_11,"after-grip-command-CCR");
  holdStart=tick;
 } else if(tracking&&inR2){
  tailServo++;printf("HANDOFF CH%u=%u t%u\n",ch,v,ms());ck(ch==2&&v==1066,"same-dispatch original 69-degree output");
  if(which==19)press(GPIO_PIN_10,"after-handoff-69-CCR");
 }
}
void __real_PWM1_SetCompare1(uint16_t);void __real_PWM1_SetCompare2(uint16_t);
void __wrap_PWM1_SetCompare1(uint16_t v){__real_PWM1_SetCompare1(v);servo(1,v);}
void __wrap_PWM1_SetCompare2(uint16_t v){__real_PWM1_SetCompare2(v);servo(2,v);}
ServoPickupResult __real_Servo_PickupStart(void);
ServoPickupResult __wrap_Servo_PickupStart(void){
 inGrip=1;gripTick=holdStart=tick;grabs++;if(which==3)press(GPIO_PIN_10,"before-wheels");
 ServoPickupResult r=__real_Servo_PickupStart();inGrip=0;return r;
}
ServoPickupResult __real_Servo_PickupTick(void);
ServoPickupResult __wrap_Servo_PickupTick(void){
 if(!inR2)return __real_Servo_PickupTick();
 inGrip=1;ticks++;unsigned oldServo=servos;
 if(due&&which==6+2*oldServo)press(GPIO_PIN_11,"before-due-command");
 ServoPickupResult r=__real_Servo_PickupTick();
 if(r==SERVO_PICKUP_SEQUENCE_DONE){done++;ck(due&&servos==4&&!block,"final successful Servo tick reports DONE before block owned by road");}
 if(!due)ck(r==SERVO_PICKUP_RUNNING&&servos==oldServo&&!block,"predeadline dispatch cannot emit a command");
 else if(!pressed)ck(servos==oldServo+1,"one phase maximum on due dispatch");
 inGrip=0;return r;
}
void __real_running(void);
void __wrap_running(void){if(tracking&&inR2&&grabs){trackAfter++;if(which==18)press(GPIO_PIN_11,"before-handoff-running");}__real_running();}
void __real_Motor_LatchStop(MotorStopReason reason);
void __wrap_Motor_LatchStop(MotorStopReason reason){
 __real_Motor_LatchStop(reason);
 if(fault){ck(reason==MOTOR_STOP_FAULT&&off()&&servo_enabled()&&!block&&TIM2->CCR1==held1&&TIM2->CCR2==held2,"real HardFault path disables wheels and holds last commanded compare");longjmp(end,1);}
}
uint8_t __real_Motor_PollOperatorStop(void);
uint8_t __wrap_Motor_PollOperatorStop(void){
 if(legacy&&inGrip)legacyPolls++;
 if(tracking&&!inR2&&!stopped){
  top++;
  if(top==1)tick=start+999U;
  if(top==2)tick=start+1000U;
  if(top>=3&&grabs&&!done&&servos<4&&Motor_GetStopReason()==MOTOR_STOP_NONE){
    due=(ageTurn++)%2;
    uint32_t elapsed=waits[servos]-(due?0:1);
    if(which==1&&due&&servos==0)elapsed+=677;
    tick=holdStart+elapsed;
    printf("TOP %u stage%u local%lu actual%lu due%u\n",top,servos,(unsigned long)elapsed,(unsigned long)tick,due);
    if(!due&&which==14+servos)press(GPIO_PIN_10,"hold-minus-one");
    if(top==3&&which==24)road=4;
    if(top==3&&which==28){
       uint32_t before=tick;
       uint32_t p1=TIM2->CCR1,p2=TIM2->CCR2;
       __real_block_get();
       ck(tick==before&&TIM2->CCR1==p1&&TIM2->CCR2==p2&&!block,"external legacy grip refuses to interleave while async is active");
    }
    if(top==5&&(which==20||which==21)){
       held1=TIM2->CCR1;held2=TIM2->CCR2;
       if(which==20){Motor_LatchStop(MOTOR_STOP_FAULT);pressed=1;}
       else {fault=1;HardFault_Handler();abort();}
    }
  }
 }
 return __real_Motor_PollOperatorStop();
}
void __real_road_2(void);
void __wrap_road_2(void){
 inR2=1;
 unsigned g=grabs,k=ticks;
 __real_road_2();inR2=0;
 if(grabs&&Road_R2PickupPending()){
   ck(vs==((which==26||which==27)?21:20)&&os==1&&g_speed1==0&&g_speed2==0&&TIM1->CCR1==0&&TIM1->CCR2==0&&!block&&!tailServo,"pending R2 servo phases hold wheels and suppress ordinary services");
   if(grabs!=g)ck(ticks==k,"first grab dispatch only performs original ordered wheel zero and arms hold");
 }
}
void __real_Motor_Stop(void);
void __wrap_Motor_Stop(void){
 __real_Motor_Stop();
 if(!tracking||inR2||Motor_GetStopReason()==MOTOR_STOP_NONE)return;stopped++;
 if(stopped==2){Sim_SetKey(GPIO_PIN_10,0);Sim_SetKey(GPIO_PIN_11,0);Motor_SetSpeed1(40);Motor_SetSpeed2(-40);beforeClr=servos;}
 if(stopped==5){
   ck(off()&&servo_enabled()&&!Motor_Arm()&&!Road_R2PickupPending()&&Servo_PickupTick()==SERVO_PICKUP_CANCELLED&&vs==20&&os==1&&TIM2->CCR1==held1&&TIM2->CCR2==held2&&beforeClr==servos,"cancel blocks stale writes/rearm, timer keeps last compare and enabled channels");
   ck(road==2&&block==(which==18||which==19)&&tailServo==(which==19),"intentional safe commit boundaries final64 vs handoff69");
   ck(Motor_GetStopReason()==(which==20?MOTOR_STOP_FAULT:MOTOR_STOP_OPERATOR),"terminal reason");
   longjmp(end,1);
 }
}
int main(int n,char **v){if(n!=2)return 2;which=atoi(v[1]);booting=1;Sim_SetTrack(TRACK_M);Sim_SetKey(GPIO_PIN_11,1);Sim_SetKey(GPIO_PIN_10,0);Sim_SetKey(GPIO_PIN_5,0);if(!setjmp(end)){FirmwareMain();return 2;}return !!failed;}
'''
wrap="Vision_Poll PWM2_SetCompare1 PWM2_SetCompare2 PWM1_SetCompare1 PWM1_SetCompare2 block_get Servo_PickupStart Servo_PickupTick Motor_PollOperatorStop road_2 Motor_Stop Motor_LatchStop running".split()
with tempfile.TemporaryDirectory(prefix="p2d2-") as tmp:
 t=Path(tmp);(t/"sim.c").write_text(s)
 (t/"gold-delay.c").write_bytes(b'#include "stm32f1xx_hal.h"\n#include "Delay.h"\n#include "motor.h"\nvoid GoldDelay_ms(uint32_t xms)'+match[1]+b'\n')
 opts="-std=c11 -O0 -ffunction-sections -fdata-sections -DSTM32F103xB -DUSE_HAL_DRIVER -Wno-int-to-pointer-cast -Wno-pointer-to-int-cast -Itests/control -ICore/Inc -IDrivers/STM32F1xx_HAL_Driver/Inc -IDrivers/CMSIS/Device/ST/STM32F1xx/Include -IDrivers/CMSIS/Include".split()
 cmd("cc",*opts,"-Dmain=FirmwareMain","-c","Core/Src/main.c","-o",str(t/"main.o"))
 units=[f"Core/Src/{x}.c" for x in "road Irtracking Servo Key motor stm32f1xx_it stm32f1xx_hal_msp Sonic PWM1 PWM2 Vision".split()]
 cmd("cc",*opts,*units,str(t/"main.o"),str(t/"sim.c"),str(t/"gold-delay.c"),"-Wl,--gc-sections",*[f"-Wl,--wrap={x}" for x in wrap],"-o",str(t/"run"))
 for i in range(29):
    print("case",i,flush=True);cmd(str(t/"run"),str(i),timeout=4)
