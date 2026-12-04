from pathlib import Path
d2=Path(__file__).with_name('pickup_template.py').read_text()
e2=Path(__file__).with_name('r2_confirm.py').read_text()
setup,remainder=d2.split("s+=r'''",1)
tail=e2.split('tail=',1)[1].split('\nexec(setup)',1)[0]
exec('tail='+tail)
tail=tail.replace('range(28)','range(19)')
exec(setup)
assert sys.argv[2]=='e17541785b5da4d39a5ceca33bdb5c2979abd59a'
cycle_header=e2.split('cycle_header=r"""',1)[1].split('"""',1)[0]
s=s.replace('    int echo = EchoIndex(port, pin);','    extern void read_probe(GPIO_TypeDef *,uint16_t); read_probe(port,pin);\n    int echo = EchoIndex(port, pin);')
s=s.replace('void Delay_us(uint32_t duration) { Sim_AdvanceUs(duration); }','void Delay_us(uint32_t duration) { extern void us_probe(uint32_t); us_probe(duration); }')
s+=r'''
TestDwt test_dwt;TestCoreDebug test_core_debug;uint32_t SystemCoreClock=72000000U;
static jmp_buf end;
static unsigned which,fail,active,inroad,visions,oled,tracked,delays,indelay,polls,dt,left,right,innerStop,stops,nir,held1,held2,heldDir,heldEnable,inHandler,latched;
static uint32_t at,start;
static char ir[64];
extern uint8_t road;
static int off(void){return !TIM1->CCR1&&!TIM1->CCR2&&!(TIM1->BDTR&TIM_BDTR_MOE)&&!(TIM1->CCER&(TIM_CCER_CC1E|TIM_CCER_CC2E));}
static void ck(int b,const char*n){printf("%s %s\n",b?"PASS":"FAIL",n);fail|=!b;}
static void key(uint16_t pin){printf("KEY after %u in stage%u\n",dt,road);Sim_SetKey(pin,1);}
static void clock_probe(void){
 if(booting||active)return;Sim_AdvanceUs(1000);
 if(tick==30)Sim_SetKey(GPIO_PIN_11,0);if(tick==60)Sim_SetKey(GPIO_PIN_11,1);if(tick==90)Sim_SetKey(GPIO_PIN_11,0);
}
void read_probe(GPIO_TypeDef *p,uint16_t n){
 if(!inroad || indelay)return;
 char c=p==GPIOC?(n==GPIO_PIN_13?'1':n==GPIO_PIN_14?'2':n==GPIO_PIN_15?'3':0):
 p==GPIOA?(n==GPIO_PIN_4?'4':n==GPIO_PIN_5?'5':n==GPIO_PIN_6?'6':n==GPIO_PIN_7?'7':0):0;
 if(c&&nir<sizeof(ir)-1)ir[nir++]=c;
}
void us_probe(uint32_t us){
 Sim_AdvanceUs(us);if(!indelay)return;
 dt=(uint32_t)(tick-at);
 ck((which==9&&dt>49)?off():(TIM1->CCR1==held1&&TIM1->CCR2==held2&&GPIOB->ODR==heldDir&&(TIM1->BDTR&TIM_BDTR_MOE)==heldEnable),"held registers/direction while waiting, unless already faulted");
 if((which==5&&dt==49)||(which==6&&dt==99)||(which==7&&dt==100)||(which==8&&dt==100))key(GPIO_PIN_10);
 if((which==9&&dt==49)||(which==10&&dt==100))Motor_LatchStop(MOTOR_STOP_FAULT);
 if(which==11&&dt==49){inHandler=1;HardFault_Handler();abort();}
 if(dt==100){
   if((which==1&&tracked==1)||which==8)Sim_SetTrack(TRACK_M);
   if(which==3)Sim_AdvanceUs(17000);
 }
}
void __real_GoldDelay_ms(uint32_t);
void __wrap_GoldDelay_ms(uint32_t ms){
 if(active&&inroad&&ms==100){
   indelay=1;delays++;at=tick;dt=polls=0;held1=TIM1->CCR1;held2=TIM1->CCR2;heldDir=GPIOB->ODR;heldEnable=TIM1->BDTR&TIM_BDTR_MOE;
   printf("DWELL %lu start %lu held %u/%u speed %d/%d\n",(unsigned long)ms,(unsigned long)tick,held1,held2,g_speed1,g_speed2);
   ck(nir==14&&!strncmp(ir,"12345671234567",14)&&left==1&&right==1&&!innerStop&&heldEnable&&Motor_GetStopReason()==MOTOR_STOP_NONE,"running ordered pair then all-seven before wait, without wheel-zero command");
   if(which==12)ck(g_speed1<0&&g_speed2>0,"naturally reachable negative left while marker changes after snapshot");
   if(which==13)ck(g_speed1>0&&g_speed2<0,"naturally reachable negative right while marker changes after snapshot");
   if(which==14)ck(g_speed1==-1&&g_speed2==35,"naturally reachable minimum-magnitude left while marker changes after snapshot");
   if(which==15)ck(g_speed1==35&&g_speed2==-1,"naturally reachable minimum-magnitude right while marker changes after snapshot");
 }
 __real_GoldDelay_ms(ms);
}
static void after_delay(uint32_t ms){
 if(!indelay)return;indelay=0;
 uint32_t elapsed=(uint32_t)(tick-at);
 printf("DWELL return elapsed %lu polls %u clock %lu\n",(unsigned long)elapsed,polls,(unsigned long)tick);
 unsigned expected=which==4?0:which==5?49:which==6?99:which==3?117:100;
 ck(ms==100&&elapsed==expected&&polls==(expected<100?expected+1:100)&&visions==(tracked==1?20:21),"legacy stop polling and no Vision service within powered dwell");
}
void OLED_ShowNum(uint8_t a,uint8_t b,uint32_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;if(active)oled++;}
void OLED_ShowSignedNum(uint8_t a,uint8_t b,int32_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;}
void __real_Vision_Poll(void);
void __wrap_Vision_Poll(void){
 if(++visions==20){
  active=1;start=which==2?UINT32_MAX-47U:10000U;tick=start;road=7;
  Sim_SetTrack(which==12?TRACK_L3|TRACK_L2:which==13?TRACK_R3|TRACK_R2:which==14?TRACK_L3:which==15?TRACK_R3:which==16?TRACK_M:TRACK_ALL);
  if(which==17)key(GPIO_PIN_10);
 }
 if(visions==21){
  ck((which==1||which==16)&&road==7&&!latched&&tracked==1,"miss returns to next ordinary search before repeat");
  Sim_SetTrack(TRACK_ALL);
 }
 __real_Vision_Poll();
}
uint8_t __real_Motor_PollOperatorStop(void);
uint8_t __wrap_Motor_PollOperatorStop(void){
 if(indelay)polls++;
 return __real_Motor_PollOperatorStop();
}
void __real_road_7(void);
void __wrap_road_7(void){
 inroad=1;tracked++;nir=left=right=0;
 __real_road_7();inroad=0;ir[nir]=0;
 printf("R7 return %u IR %s PWM-writes=%u/%u reason %u\n",tracked,ir,left,right,Motor_GetStopReason());
 if((which==1&&tracked==1)||which==8)ck(nir==15&&!latched&&left==1&&right==1,"post-wait miss short-circuits at L3 with no new PWM or finish");
 if(which==16&&tracked==1)ck(nir==8&&!delays&&!latched,"initial miss no delay and no finish");
 if(Motor_GetStopReason()==MOTOR_STOP_FINISH)ck(nir==21&&left==1&&right==1&&road==7&&off(),"second all-seven matches, latches FINISH without advancing");
 if(which>=4&&which<=6)ck(nir==14&&!innerStop&&Motor_GetStopReason()==MOTOR_STOP_OPERATOR,"operator observed inside delay blocks second sample");
 if(which==9||which==10)ck(nir==14&&Motor_GetStopReason()==MOTOR_STOP_FAULT,"injected fault blocks post-wait read");
}
void __real_PWM2_SetCompare1(uint16_t);void __real_PWM2_SetCompare2(uint16_t);
void __wrap_PWM2_SetCompare1(uint16_t v){__real_PWM2_SetCompare1(v);if(inroad){left++;if(which==18&&left==1)key(GPIO_PIN_11);}}
void __wrap_PWM2_SetCompare2(uint16_t v){__real_PWM2_SetCompare2(v);if(inroad){right++;if(which>=12&&which<=15)Sim_SetTrack(TRACK_ALL);if(which==4)key(GPIO_PIN_11);}}
void __real_Motor_LatchStop(MotorStopReason);
void __wrap_Motor_LatchStop(MotorStopReason r){
 __real_Motor_LatchStop(r);if(active&&r==MOTOR_STOP_FINISH)latched++;
 if(inHandler){ck(r==MOTOR_STOP_FAULT&&off()&&nir==14&&!latched&&road==7,"actual HardFault handler commands terminal zero before finish recheck");longjmp(end,1);}
}
void __real_Motor_Stop(void);
void __wrap_Motor_Stop(void){
 __real_Motor_Stop();
 if(inroad){innerStop++;return;}
 if(!active||Motor_GetStopReason()==MOTOR_STOP_NONE)return;
 if(++stops==2){Sim_SetKey(GPIO_PIN_10,0);Sim_SetKey(GPIO_PIN_11,0);Motor_SetSpeed1(40);Motor_SetSpeed2(-40);}
 if(stops==3){Sim_SetKey(GPIO_PIN_11,1);Sim_SetKey(GPIO_PIN_10,1);}
 if(stops==5){
   MotorStopReason observed=(which>=4&&which<=6)||which==8||which>=17?MOTOR_STOP_OPERATOR:(which==9||which==10)?MOTOR_STOP_FAULT:MOTOR_STOP_FINISH;
   ck(off()&&!Motor_Arm()&&road==7&&Motor_GetStopReason()==observed&&visions==((which==1||which==16)?21:20)&&oled==1,"terminal persists over ticks and release/repress, stale PWM refused, no services");
   ck(delays==(which==17||which==18?0:which==1?2:1)&&latched==(observed==MOTOR_STOP_FINISH),"correct number of powered waits and FINISH events");
   longjmp(end,1);
 }
}
int main(int n,char **v){if(n!=2)return 2;which=atoi(v[1]);booting=1;Sim_SetTrack(TRACK_M);Sim_SetKey(GPIO_PIN_11,1);Sim_SetKey(GPIO_PIN_10,0);Sim_SetKey(GPIO_PIN_5,0);if(!setjmp(end)){FirmwareMain();return 2;}return !!fail;}
'''
wrap="Vision_Poll PWM2_SetCompare1 PWM2_SetCompare2 Motor_PollOperatorStop road_7 Motor_Stop Motor_LatchStop GoldDelay_ms".split()
exec("with tempfile.TemporaryDirectory"+tail)
