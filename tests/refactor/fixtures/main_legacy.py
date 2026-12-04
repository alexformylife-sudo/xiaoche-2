import subprocess,sys,tempfile
from pathlib import Path
p=Path(sys.argv[1]).resolve()
def cmd(*x,**k):return subprocess.run(x,cwd=p,check=True,**k)
assert cmd('git','rev-parse','HEAD',capture_output=True,text=True).stdout.strip()==sys.argv[2]
assert not cmd('git','status','--porcelain',capture_output=True).stdout
s=(p/'tests/control/sim.c').read_text()
s='#include "motor.h"\n#include <stdio.h>\n#include <string.h>\n'+s.replace(
 'uint32_t HAL_GetTick(void) { return tick; }','static void sample(void); uint32_t HAL_GetTick(void) { sample(); return tick; }').replace(
 '    if (booting) longjmp(boot_return, 1);','    if (!strcmp(string,"KEY1 to Start   ")) booting=0;')
s+=r'''
static jmp_buf end;
static int which,failed,fault;
extern uint8_t road;
static void report(const char *n, int yes){SimOutput o=Sim_Output();printf("%s %s %lu R%u stop%d pwm%d/%d S%u/%u\n",yes?"PASS":"FAIL",n,(unsigned long)tick,road,Motor_GetStopReason(),o.left,o.right,o.servo1,o.servo2);failed|=!yes;}
static int off(void){return !TIM1->CCR1&&!TIM1->CCR2&&!(TIM1->BDTR&TIM_BDTR_MOE)&&!(TIM1->CCER&(TIM_CCER_CC1E|TIM_CCER_CC2E));}
void OLED_ShowNum(uint8_t a,uint8_t b,uint32_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;}
void OLED_ShowSignedNum(uint8_t a,uint8_t b,int32_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;}
void __real_Motor_Stop(void);
void __wrap_Motor_Stop(void){__real_Motor_Stop();if(Motor_GetStopReason()!=MOTOR_STOP_NONE)sample();}
void __real_Motor_LatchStop(MotorStopReason s);
void __wrap_Motor_LatchStop(MotorStopReason s){__real_Motor_LatchStop(s);if(fault){report("exception-entry",off()&&Motor_GetStopReason()==MOTOR_STOP_FAULT);longjmp(end,1);}}
static void sample(void){
 if(booting)return;
 unsigned a=tick;Sim_AdvanceUs(1000);
 #define AT(x) (a<x&&tick>=x)
 if(AT(30)){report("held-boot",off());Sim_SetKey(GPIO_PIN_11,0);}
 if(AT(60)){report("only-release",off());Sim_SetKey(GPIO_PIN_11,1);}
 if(AT(90)){report("held-new-press",off());Sim_SetKey(GPIO_PIN_11,0);}
 if(AT(130)){
  report("new-press-release",road==1&&TIM1->CCR1==17&&TIM1->CCR2==17);
  if(which==1){road=7;Sim_SetTrack(TRACK_ALL);}
  if(which>1){fault=1;void(*h[])(void)={HardFault_Handler,BusFault_Handler,MemManage_Handler,UsageFault_Handler,NMI_Handler,Error_Handler};h[which-2]();abort();}
 }
 if(AT(140)&&which==0)Sim_SetKey(GPIO_PIN_10,1);
 if(AT(150)&&which==0){report("pa10",off()&&Motor_GetStopReason()==MOTOR_STOP_OPERATOR);Sim_SetKey(GPIO_PIN_10,0);}
 if(AT(255)&&which==1){report("finish",off()&&Motor_GetStopReason()==MOTOR_STOP_FINISH);Sim_SetTrack(TRACK_M);}
 if(AT(260)){Sim_SetKey(GPIO_PIN_11,1);Motor_SetSpeed1(40);Motor_SetSpeed2(-40);}
 if(AT(280))Sim_SetKey(GPIO_PIN_11,0);
 if(tick>=325){report("no-restart",off()&&Motor_GetStopReason()==(which?MOTOR_STOP_FINISH:MOTOR_STOP_OPERATOR));longjmp(end,1);}
}
int main(int n,char **v){if(n!=2)return 2;which=atoi(v[1]);booting=1;Sim_SetTrack(TRACK_M);Sim_SetKey(GPIO_PIN_11,1);Sim_SetKey(GPIO_PIN_10,0);Sim_SetKey(GPIO_PIN_5,0);if(!setjmp(end)){FirmwareMain();return 2;}return !!failed;}
'''
with tempfile.TemporaryDirectory() as tmp:
 t=Path(tmp);(t/'sim.c').write_text(s)
 opts="-std=c11 -O0 -ffunction-sections -fdata-sections -DSTM32F103xB -DUSE_HAL_DRIVER -Wno-int-to-pointer-cast -Wno-pointer-to-int-cast -Itests/control -ICore/Inc -IDrivers/STM32F1xx_HAL_Driver/Inc -IDrivers/CMSIS/Device/ST/STM32F1xx/Include -IDrivers/CMSIS/Include".split()
 cmd("cc",*opts,"-Dmain=FirmwareMain","-c","Core/Src/main.c","-o",str(t/"main.o"))
 units=[f"Core/Src/{f}.c" for f in "road Irtracking Servo Key motor stm32f1xx_it stm32f1xx_hal_msp Sonic PWM1 PWM2 Vision".split()]
 cmd("cc",*opts,*units,str(t/"main.o"),str(t/"sim.c"),"-Wl,--gc-sections","-Wl,--wrap=Motor_LatchStop","-Wl,--wrap=Motor_Stop","-o",str(t/"run"))
 for i in [0,2,3,4,5,6,7]:
  print("case",i,flush=True);cmd(str(t/"run"),str(i),timeout=3)
