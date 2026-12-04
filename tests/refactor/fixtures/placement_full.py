from pathlib import Path
d2=Path(__file__).with_name('pickup_template.py').read_text()
e2=Path(__file__).with_name('r2_confirm.py').read_text()
setup=d2.split("s+=r'''",1)[0]
tail=e2.split('tail=',1)[1].split('\nexec(setup)',1)[0]
remainder=d2.split("s+=r'''",1)[1]
exec('tail='+tail)
tail=tail.replace('range(28)','range(27)')
exec(setup)
cycle_header=e2.split('cycle_header=r"""',1)[1].split('"""',1)[0]
s=s.replace('void Delay_us(uint32_t duration) { Sim_AdvanceUs(duration); }','void Delay_us(uint32_t duration) { extern void us_probe(uint32_t); us_probe(duration); }')
s+=r'''
TestDwt test_dwt;TestCoreDebug test_core_debug;uint32_t SystemCoreClock=72000000U;
static jmp_buf end;
static unsigned which,fail,active,inroad,release,vs,os,top,calls,l,r,sc,dc,del,dt,polls,pressed,fault,stops,releases;
static uint32_t start,at,launch;
static unsigned sv1,sv2;
static int target;
static unsigned expected[6][4]={{300,300,300,300},{150,300,300,150},{50,150,150,50},{400,150,150,300},{200,150,150,200},{100,150,150,100}};
extern uint8_t road,block;
extern int Vplace;
static void ck(int b,const char*s){printf("%s %s\n",b?"PASS":"FAIL",s);fail|=!b;}
static int off(void){return !(TIM1->CCR1||TIM1->CCR2||(TIM1->BDTR&TIM_BDTR_MOE)||(TIM1->CCER&(TIM_CCER_CC1E|TIM_CCER_CC2E)));}
static int hold(void){return TIM2->CCR1==sv1&&TIM2->CCR2==sv2&&(TIM2->CR1&TIM_CR1_CEN)&&(TIM2->CCER&(TIM_CCER_CC1E|TIM_CCER_CC2E))==(TIM_CCER_CC1E|TIM_CCER_CC2E);}
static uint32_t age(void){return (uint32_t)(tick-launch);}
static void key(void){
 if(pressed)return;
 pressed=1;sv1=TIM2->CCR1;sv2=TIM2->CCR2;
 printf("KEY age=%lu block=%u CCR%u/%u\n",(unsigned long)age(),block,sv1,sv2);Sim_SetKey(GPIO_PIN_10,1);
}
static void clock_probe(void){
 if(booting||active)return;Sim_AdvanceUs(1000);
 if(tick==30)Sim_SetKey(GPIO_PIN_11,0);if(tick==60)Sim_SetKey(GPIO_PIN_11,1);if(tick==90)Sim_SetKey(GPIO_PIN_11,0);
}
void us_probe(uint32_t dur){
 Sim_AdvanceUs(dur);
 if(!del)return;
 dt=(uint32_t)(tick-at);
 if(!pressed&&!fault&&dc>=3&&dc<=6)
  ck(TIM1->CCR1==30&&TIM1->CCR2==0&&g_speed1==30&&g_speed2==0&&(TIM1->BDTR&TIM_BDTR_MOE),"asymmetric wheel output survives each original release/720ms quantum");
 if((which==13&&dc==3&&dt==499)||(which==14&&dc==4&&dt==1000)||(which==15&&dc==5&&dt==999)||(which==17&&dc==6&&dt==720)||(which==19&&dc==8&&dt==del)||(which==26&&dc==5&&dt==1000))key();
 if((which==21&&dc==4&&dt==500)||(which==22&&dc==6&&dt==720)){
  fault=1;sv1=TIM2->CCR1;sv2=TIM2->CCR2;Motor_LatchStop(MOTOR_STOP_FAULT);
 }
 if(which==23&&dc==5&&dt==100){fault=2;sv1=TIM2->CCR1;sv2=TIM2->CCR2;HardFault_Handler();abort();}
}
void __real_GoldDelay_ms(uint32_t);
void __wrap_GoldDelay_ms(uint32_t ms){
 if(active&&inroad){
   ++dc;del=ms;at=tick;dt=polls=0;printf("WAIT %u %lu t%lu wheels %lu/%lu block=%u turnon=%u\n",dc,(unsigned long)ms,(unsigned long)age(),(unsigned long)TIM1->CCR1,(unsigned long)TIM1->CCR2,block,!!(TIM1->BDTR&TIM_BDTR_MOE));
   if(which<=8 || which==24){
     unsigned *p=expected[target-1];
     unsigned waits[]={p[0],p[1],500,1000,1000,720,p[2],p[3]};
     ck(dc<=8&&ms==waits[dc-1]&&block==(dc<=5),"exact calibrated waits and release commit timing");
   }
   if(dc==6 && !pressed&&!fault)ck(TIM1->CCR1==30&&!TIM1->CCR2&&block==0,"outside wait begins still +30/0 after release commits");
 }
 __real_GoldDelay_ms(ms);
}
static void after_delay(uint32_t ms){
 if(!del)return;del=0;
 printf("RETURN WAIT %u requested %lu actual %lu reads %u\n",dc,(unsigned long)ms,(unsigned long)(tick-at),polls);
 if(which<=8||which==24)ck(dt==ms&&polls==ms,"normal legacy delay exactly one stop poll per mocked millisecond");
}
void OLED_ShowNum(uint8_t a,uint8_t b,uint32_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;if(active)os++;}
void OLED_ShowSignedNum(uint8_t a,uint8_t b,int32_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;}
void __real_Vision_Poll(void);
void __wrap_Vision_Poll(void){
 ++vs;
 if(vs==20){
  active=1;start=which==24?UINT32_MAX-167U:10000U;tick=start;road=3;block=which!=25;Vplace=which<6?which+1:which==6?-1:which==7?7:4;target=Vplace<1||Vplace>6?3:Vplace;Sim_SetTrack(TRACK_ALL);
 }
 if(vs==21){ck((which<=8||which==24)&&road==4&&!block&&releases==1&&dc==8&&sc==4&&l==5&&r==5&&!Road_R3CrossPending()&&os==1,"single complete trajectory before ordinary services");longjmp(end,1);}
 __real_Vision_Poll();
}
uint8_t __real_Motor_PollOperatorStop(void);
uint8_t __wrap_Motor_PollOperatorStop(void){
 if(active&&!inroad&&++top<=4){unsigned p[]={99,100,119,120};tick=start+p[top-1];}
 if(del)polls++;
 return __real_Motor_PollOperatorStop();
}
void __real_road_3(void);
void __wrap_road_3(void){
 inroad=1;++calls;if(calls==5)launch=tick;
 __real_road_3();inroad=0;
 printf("R3 return %u stage %u block %u at %lu\n",calls,road,block,(unsigned long)tick);
 if(which==19&&calls==5)ck(road==4&&!block&&pressed&&Motor_GetStopReason()==MOTOR_STOP_NONE,"baseline last-delay-edge key observed after R4 commit");
 if(calls==5&&(which<=8||which==24)){
  ck(road==4&&!block&&Motor_GetStopReason()==MOTOR_STOP_NONE&&g_placement_used_fallback==(Vplace<1||Vplace>6),"unchanged target/fallback and route after uninterrupted placement");
 }
}
void __real_block_release(void);
void __wrap_block_release(void){
 release=1;releases++;
 if(which==9)key();
 __real_block_release();release=0;
 printf("RELEASE return block=%u age=%lu wheel%lu/%lu\n",block,(unsigned long)age(),(unsigned long)TIM1->CCR1,(unsigned long)TIM1->CCR2);
}
static void drive(unsigned ch,unsigned value){
 if(!inroad||calls<5)return;
 unsigned n=ch==1?++l:++r;
 int sign=target<=3?-15:15;
 int ll[]={sign,15,30,15,-sign};int rr[]={-sign,15,0,15,sign};
 printf("PWM ch%u #%u compare%u g%d/%d t%lu prior other %lu\n",ch,n,value,g_speed1,g_speed2,(unsigned long)age(),(unsigned long)(ch==1?TIM1->CCR2:TIM1->CCR1));
 if(which<=8||which==24){
   ck(n<6&&(ch==1?g_speed1==ll[n-1]&&l==r+1:g_speed2==rr[n-1]&&l==r),"exact signed ordered entry/approach/asymmetric/exit/return requests");
   if(n==4&&ch==1)ck(TIM1->CCR1==15&&TIM1->CCR2==0&&dc==6,"next left write replaces +30 before right leaves zero after 720ms");
   if(n==4&&ch==2)ck(TIM1->CCR1==15&&TIM1->CCR2==15,"next right write completes +15/+15");
 }
 if((which==10&&n==2&&ch==2)||(which==12&&release&&n==3&&ch==1)||(which==18&&n==4&&ch==1)||(which==20&&n==5&&ch==1))key();
}
void __real_PWM2_SetCompare1(uint16_t);void __real_PWM2_SetCompare2(uint16_t);
void __wrap_PWM2_SetCompare1(uint16_t v){__real_PWM2_SetCompare1(v);drive(1,v);}
void __wrap_PWM2_SetCompare2(uint16_t v){__real_PWM2_SetCompare2(v);drive(2,v);}
static void servo(unsigned ch,unsigned value){
 if(!release)return;
 ++sc;printf("SERVO ch%u #%u compare%u t%lu block=%u\n",ch,sc,value,(unsigned long)age(),block);
 if(which<=8||which==24){
   unsigned times[]={0,500,1500,2500};unsigned pwm[]={1011,1611,300,833};
   unsigned *p=expected[target-1];
   ck(sc<=4&&ch==(sc%2?2:1)&&value==pwm[sc-1]&&age()==p[0]+p[1]+times[sc-1]&&block,"exact Servo CCR, order and elapsed, block held until final command");
 }
 if((which==11&&sc==1)||(which==16&&sc==4))key();
}
void __real_PWM1_SetCompare1(uint16_t);void __real_PWM1_SetCompare2(uint16_t);
void __wrap_PWM1_SetCompare1(uint16_t v){__real_PWM1_SetCompare1(v);servo(1,v);}
void __wrap_PWM1_SetCompare2(uint16_t v){__real_PWM1_SetCompare2(v);servo(2,v);}
void __real_Motor_LatchStop(MotorStopReason);
void __wrap_Motor_LatchStop(MotorStopReason r){
 __real_Motor_LatchStop(r);
 if(fault==2){ck(r==MOTOR_STOP_FAULT&&off()&&hold()&&road==3&&block,"real HardFault handler zeroes wheels, preserves TIM2 and last CCR");longjmp(end,1);}
}
void __real_Motor_Stop(void);
void __wrap_Motor_Stop(void){
 __real_Motor_Stop();
 if(inroad||!active||Motor_GetStopReason()==MOTOR_STOP_NONE)return;
 if(++stops==2){Sim_SetKey(GPIO_PIN_10,0);Motor_SetSpeed1(40);Motor_SetSpeed2(-40);}
 if(stops==5){
  ck(off()&&!Motor_Arm()&&!Road_R3CrossPending()&&vs==20&&os==1,"terminal wheels inhibited, no new cadence, retry, or stale wheel write");
  if(which!=25)ck(hold(),"last commanded servos stay powered with unchanged compare");
  unsigned committed=which==16||which==17||which==18||which==19||which==20||which==22||which==25;
  ck(road==(which==19?4:3)&&block==!committed,"observed baseline commit boundary relative to latch");
  ck(Motor_GetStopReason()==(which==25?MOTOR_STOP_PLACEMENT:fault?MOTOR_STOP_FAULT:MOTOR_STOP_OPERATOR),"baseline stop reason");
  longjmp(end,1);
 }
}
int main(int n,char **v){if(n!=2)return 2;which=atoi(v[1]);booting=1;Sim_SetTrack(TRACK_M);Sim_SetKey(GPIO_PIN_11,1);Sim_SetKey(GPIO_PIN_10,0);Sim_SetKey(GPIO_PIN_5,0);if(!setjmp(end)){FirmwareMain();return 2;}return !!fail;}
'''
wrap="Vision_Poll PWM2_SetCompare1 PWM2_SetCompare2 PWM1_SetCompare1 PWM1_SetCompare2 block_release Motor_PollOperatorStop road_3 Motor_Stop Motor_LatchStop GoldDelay_ms".split()
exec("with tempfile.TemporaryDirectory"+tail)
