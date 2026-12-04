#include "main.h"
#include "motor.h"
#include "Servo.h"
#include "Sonic.h"
#include "Vision.h"
#include "stm32f1xx_it.h"
#include "sim.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern uint8_t road;
extern uint8_t block;

#define CHECK(condition)                                                       \
    do {                                                                        \
        if (!(condition)) {                                                     \
            fprintf(stderr, "%s:%d at tick %lu road=%u block=%u: %s\n",          \
                    __FILE__, __LINE__, (unsigned long)HAL_GetTick(),            \
                    (unsigned)road, (unsigned)block, #condition);                \
            exit(1);                                                            \
        }                                                                       \
    } while (0)

static void Step(unsigned count)
{
    while (count--)
    {
        Sim_AdvanceUs(1000);
        App_RunOnce();
    }
}

static int Moving(int left, int right)
{
    SimOutput output = Sim_Output();
    return output.left == left && output.right == right;
}

static void StartWithKey(uint16_t pin)
{
    Step(30);
    Sim_SetKey(pin, 1);
    Step(30);
    CHECK(Moving(0, 0));
    Sim_SetKey(pin, 0);
    for (unsigned i = 0; i < 30 && !Moving(17, 17); i++) Step(1);
    CHECK(Motor_GetStopReason() == MOTOR_STOP_NONE);
    CHECK(Moving(17, 17));
}

static void Start(void) { StartWithKey(GPIO_PIN_11); }

static void Stopped(MotorStopReason reason)
{
    CHECK(Motor_GetStopReason() == reason);
    CHECK(Moving(0, 0));
    CHECK((TIM1->BDTR & TIM_BDTR_MOE) == 0);
    CHECK((TIM1->CCER & (TIM_CCER_CC1E | TIM_CCER_CC2E)) == 0);
    CHECK(TIM1->CCR1 == 0 && TIM1->CCR2 == 0);
    CHECK(GPIOA->BSRR == ((uint32_t)(GPIO_PIN_8 | GPIO_PIN_9) << 16));
    CHECK(GPIOB->BSRR == ((uint32_t)(GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_6 | GPIO_PIN_7) << 16));
    CHECK((GPIOA->CRH & (GPIO_CRH_MODE8 | GPIO_CRH_CNF8 | GPIO_CRH_MODE9 | GPIO_CRH_CNF9)) ==
          (GPIO_CRH_MODE8_1 | GPIO_CRH_MODE9_1));
}

static void NoRestart(MotorStopReason reason)
{
    Sim_SetTrack(TRACK_M);
    Step(200);
    Sim_SetKey(GPIO_PIN_11, 1);
    Step(150);
    Sim_SetKey(GPIO_PIN_11, 0);
    Step(150);
    Motor_SetSpeed1(40);
    Motor_SetSpeed2(-40);
    Stopped(reason);
}

static void Feed(const char *bytes)
{
    while (*bytes) Vision_ReceiveByte((uint8_t)*bytes++);
}

static void OperatorStop(const char *phase)
{
    SimOutput before, afterward;
    uint32_t latency;
    uint16_t stop_pin = GPIO_PIN_11;
    uint32_t offset = 1;

    if (strcmp(phase, "pickup") == 0)
    {
        road = 2;
        Sim_SetTrack(TRACK_CENTER);
        Step(1700);
        CHECK(road == 2 && block == 0 && Sim_Output().servo1 == 1611);
    }
    else if (strcmp(phase, "release") == 0)
    {
        road = 3;
        block = 1;
        Sim_SetTrack(TRACK_ALL);
        Step(350);
        CHECK(Moving(30, 0) && block == 1);
    }
    else if (strcmp(phase, "turn") == 0)
    {
        road = 7;
        Sim_SetTrack(TRACK_CENTER | TRACK_R3);
        Step(50);
        CHECK(Moving(15, -15));
    }
    else if (strcmp(phase, "wait") == 0)
    {
        road = 3;
        block = 1;
        Sim_SetTrack(TRACK_ALL);
        Step(50);
        CHECK(Moving(0, 0) && block == 1);
    }
    else if (strcmp(phase, "sonic-wait") == 0)
    {
        road = 6;
        Sim_SetTrack(0);
        offset = 2001;
    }
    else if (strcmp(phase, "pa10") == 0)
    {
        CHECK(Moving(17, 17));
        stop_pin = GPIO_PIN_10;
    }
    else
    {
        CHECK(Moving(17, 17));
    }

    before = Sim_Output();
    Sim_ScheduleStop(stop_pin, offset);
    Step(175);
    afterward = Sim_Output();
    latency = Sim_StopLatencyUs();
    CHECK(latency <= 1000);
    CHECK(before.servo1 == afterward.servo1 && before.servo2 == afterward.servo2);
    Stopped(MOTOR_STOP_OPERATOR);
    NoRestart(MOTOR_STOP_OPERATOR);
    printf("phase=%s simulated_PA%u_latency_us=%lu\n",
           phase, stop_pin == GPIO_PIN_11 ? 11U : 10U, (unsigned long)latency);
}

static void Finish(void)
{
    road = 8;
    Sim_SetTrack(TRACK_ALL);
    Step(40);
    Sim_SetTrack(TRACK_M);
    Step(80);
    CHECK(Motor_GetStopReason() == MOTOR_STOP_NONE);
    CHECK(Moving(17, 17));

    Sim_SetTrack(TRACK_ALL);
    Step(120);
    Stopped(MOTOR_STOP_FINISH);
    Step(350);
    Stopped(MOTOR_STOP_FINISH);
    NoRestart(MOTOR_STOP_FINISH);
}

static void Fault(void (*handler)(void))
{
    CHECK(Moving(17, 17));
    CHECK(Sim_InjectFault(handler));
    Stopped(MOTOR_STOP_FAULT);
    App_RunOnce();
    CHECK(Moving(0, 0));
}

static void Tracking(void)
{
    const uint8_t patterns[] = {TRACK_M, TRACK_L1, TRACK_M, TRACK_R1, TRACK_R2,
                                TRACK_M, TRACK_L3 | TRACK_L2 | TRACK_L1,
                                TRACK_R1 | TRACK_R2 | TRACK_R3, TRACK_M};
    const int left[] = {17, 11, 17, 23, 29, 17, -19, 53, 17};
    const int right[] = {17, 23, 17, 11, 5, 17, 53, -19, 17};
    for (unsigned i = 0; i < sizeof patterns / sizeof patterns[0]; i++)
    {
        Sim_SetTrack(patterns[i]);
        Step(1);
        CHECK(Moving(left[i], right[i]));
    }
}

static void LineLost(int cycle)
{
    Sim_SetTrack(0);
    Step(300);
    CHECK(Motor_GetStopReason() == MOTOR_STOP_NONE);
    CHECK(Moving(17, 17));
    Sim_SetTrack(TRACK_M);
    Step(40);
    CHECK(Moving(17, 17));

    if (cycle)
    {
        for (unsigned i = 0; i < 8 && Motor_GetStopReason() == MOTOR_STOP_NONE; i++)
        {
            Sim_SetTrack(0);
            Step(435);
            Sim_SetTrack(TRACK_M);
            Step(15);
        }
    }
    else
    {
        Sim_SetTrack(0);
        Step(420);
        CHECK(Moving(-10, -10));
        Step(2000);
    }
    Stopped(MOTOR_STOP_LINE_LOST);
    NoRestart(MOTOR_STOP_LINE_LOST);
}

static void Pickup(int complete)
{
    road = 2;
    Step(200);
    CHECK(Moving(-10, -10));
    Step(805);
    CHECK(road == 2 && block == 0 && Moving(15, 15));
    Sim_SetTrack(TRACK_CENTER);
    Step(60);
    Sim_SetTrack(TRACK_M);
    Step(110);
    CHECK(road == 2 && block == 0 && Moving(15, 15));
    if (complete)
    {
        Sim_SetTrack(TRACK_CENTER);
        Step(610);
        CHECK(road == 2 && block == 0 && Sim_Output().servo1 == 1611);
        Step(1010);
        CHECK(road == 2 && block == 0 && Sim_Output().servo2 == 1011);
        Step(1500);
        CHECK(road == 2 && block == 0 && Sim_Output().servo1 == 833);
        Step(1300);
        CHECK(road == 3 && block == 1 && Sim_Output().servo2 == 1066);
        Step(10);
        CHECK(road == 3 && block == 1);
    }
    else
    {
        Step(5500);
        CHECK(road == 2 && block == 0);
        Stopped(MOTOR_STOP_PICKUP);
    }
}

static void Placement(int target)
{
    static const char *valid_frames[] = {
        "TAG=0;COLOR=B;ALIGN=1\n", "TAG=0;COLOR=Y;ALIGN=1\n", "TAG=0;COLOR=R;ALIGN=1\n",
        "TAG=1;COLOR=B;ALIGN=1\n", "TAG=1;COLOR=Y;ALIGN=1\n", "TAG=1;COLOR=R;ALIGN=1\n"
    };
    static const unsigned approach_turn[] = {300, 150, 50, 400, 200, 100};
    static const unsigned forward_ms[] = {300, 300, 150, 150, 150, 150};
    static const unsigned return_turn[] = {300, 150, 50, 300, 200, 100};
    int selected = target > 0 ? target : 3;
    int side = selected <= 3 ? -1 : 1;
    unsigned i = (unsigned)(selected - 1);

    road = 3;
    block = 1;
    Sim_SetTrack(TRACK_ALL);
    Step(50);
    Sim_SetTrack(TRACK_M);
    Step(75);
    CHECK(road == 3 && block == 1 && Moving(15, 15));
    if (target == -1)
    {
        Step(11000);
        CHECK(road == 3 && block == 1);
        Stopped(MOTOR_STOP_PLACEMENT);
        return;
    }

    if (target > 0) Feed(valid_frames[i]);
    else if (target == -2) Feed("TAG=1;COLOR=Z;ALIGN=1\n");
    else if (target == -3)
    {
        Feed(valid_frames[4]);
        Step(2500);
        CHECK(road == 3 && block == 1);
    }
    Sim_SetTrack(TRACK_ALL);
    Step(125);
    CHECK(Moving(15 * side, -15 * side));
    Step(approach_turn[i]);
    CHECK(Moving(15, 15));
    Step(forward_ms[i]);
    CHECK(Moving(30, 0) && block == 1 && Sim_Output().servo2 == 1011);
    Step(500);
    CHECK(Sim_Output().servo1 == 1611);
    Step(1000);
    CHECK(Sim_Output().servo2 == 500);
    Step(1000);
    CHECK(Sim_Output().servo1 == 833 && block == 0 && road == 3);
    Step(720);
    CHECK(Moving(15, 15));
    Step(forward_ms[i]);
    CHECK(Moving(-15 * side, 15 * side));
    Step(return_turn[i]);
    CHECK(road == 4 && block == 0);
    Sim_SetTrack(TRACK_M);
    Step(200);
    CHECK(road == 4 && block == 0);
}

static void TimersAndKeys(void)
{
    CHECK(TIM1->PSC == 719 && TIM1->ARR == 99);
    CHECK(TIM2->PSC == 71 && TIM2->ARR == 19999);
    CHECK(TIM4->PSC == 71 && TIM4->ARR == 65535 && (TIM4->CR1 & TIM_CR1_CEN));
    CHECK(Sim_PinPull(GPIOB, GPIO_PIN_9) == GPIO_PULLDOWN);
    CHECK(Sim_PinPull(GPIOA, GPIO_PIN_10) == GPIO_PULLUP);
    CHECK(Sim_PinPull(GPIOA, GPIO_PIN_11) == GPIO_PULLUP);

    Sim_SetKey(GPIO_PIN_5, 1);
    Step(150);
    Sim_SetKey(GPIO_PIN_5, 0);
    Step(150);
    CHECK(road == 1 && block == 0 && Moving(0, 0));
    Start();
    Sim_SetKey(GPIO_PIN_5, 1);
    Step(150);
    CHECK(road == 1 && block == 0 && Moving(17, 17));

    Motor_SetSpeed1(INT8_MIN);
    Motor_SetSpeed2(INT8_MAX);
    CHECK(Moving(-100, 100));
    Servo_SetAngle1(250);
    Servo_SetAngle2(-50);
    CHECK(Sim_Output().servo1 == 2500 && Sim_Output().servo2 == 500);
    Servo_SetAngle1(-5);
    Servo_SetAngle2(270);
    CHECK(Sim_Output().servo1 == 500 && Sim_Output().servo2 == 2300);
}

static void StartHeld(void)
{
    Step(150);
    CHECK(road == 1 && block == 0 && Moving(0, 0));
    Sim_SetKey(GPIO_PIN_11, 0);
    Step(150);
    CHECK(road == 1 && block == 0 && Moving(0, 0));
    Start();
}

static void Stage1TickWrap(void)
{
    Sim_SetTick(UINT32_MAX - 200U);
    Start();
    Step(20000);
    CHECK(road == 1);
    Step(1);
    CHECK(road == 2);
    Step(50);
    CHECK(road == 2 && Moving(-10, -10));
}

static void SonicMeasurement(void)
{
    SonicResult result;

    result = Sonic_GetValue1();
    CHECK(result.status == SONIC_NO_ECHO);
    Sim_Echo(1, -1);
    result = Sonic_GetValue1();
    CHECK(result.status == SONIC_TIMEOUT);
    result = Sonic_GetValue1();
    CHECK(result.status == SONIC_TIMEOUT && Sim_Triggers(1) == 2);
    Sim_AdvanceUs((uint16_t)(65450U - TIM4->CNT));
    Sim_Echo(1, 200);
    result = Sonic_GetValue1();
    CHECK(result.status == SONIC_VALID && result.distance_cm > 3 && result.distance_cm < 5);
    Sim_Echo(2, 1200);
    result = Sonic_GetValue2();
    CHECK(result.status == SONIC_VALID && result.distance_cm > 19 && result.distance_cm < 22);
    CHECK(Sim_Triggers(1) == 3 && Sim_Triggers(2) == 1);
}

static void SonicDriving(int width, int left, int right)
{
    road = 6;
    Sim_SetTrack(0);
    Sim_Echo(1, width);
    Step(1);
    CHECK(Sim_Triggers(1) == 1);
    CHECK(Moving(left, right));
    if (!width)
    {
        for (unsigned i = 0; i < 300; i++)
        {
            Step(1);
            CHECK(Moving(0, 0));
        }
        CHECK(road == 6);
        CHECK(Sim_Triggers(1) == 3);
        Stopped(MOTOR_STOP_ULTRASONIC);
    }
    else if (left == 0 || right == 0)
    {
        Step(299);
        CHECK(Sim_Triggers(1) == 1 && Moving(left, right));
    }
}

static void SonicRequiresValidEcho(void)
{
    road = 6;
    Sim_SetTrack(0);
    Step(1);
    CHECK(Sim_Triggers(1) == 1 && Moving(0, 0));
    Sim_SetTrack(TRACK_CENTER);
    Step(1);
    CHECK(road == 6 && Motor_GetStopReason() == MOTOR_STOP_NONE);
    Sim_SetTrack(0);
    Sim_Echo(1, 450);
    Step(1);
    CHECK(Sim_Triggers(1) >= 2 && Moving(20, 20));
    Sim_SetTrack(TRACK_CENTER);
    Step(25);
    CHECK(road == 7);
}

static void Realign(int complete)
{
    road = 7;
    Sim_SetTrack(TRACK_CENTER | TRACK_R2 | TRACK_R3);
    Step(160);
    CHECK(road == 7 && Motor_GetStopReason() == MOTOR_STOP_NONE);
    if (complete)
    {
        Sim_SetTrack(TRACK_M);
        Step(150);
        CHECK(road == 8 && Motor_GetStopReason() == MOTOR_STOP_NONE);
    }
    else
    {
        Step(1100);
        CHECK(road == 7);
        Stopped(MOTOR_STOP_REALIGN);
    }
}

static void Course(void)
{
    Step(19000);
    CHECK(road == 1 && Moving(17, 17));
    for (unsigned i = 0; i < 1100 && road == 1; i++) Step(1);
    CHECK(road == 2);
    Sim_SetTrack(TRACK_CENTER);
    Step(5500);
    CHECK(road == 3 && block == 1);

    Sim_SetTrack(TRACK_ALL);
    for (unsigned i = 0; i < 6000 && road == 3; i++) Step(1);
    CHECK(road == 4 && block == 0);
    Sim_SetTrack(TRACK_L3 | TRACK_L2 | TRACK_L1 | TRACK_M);
    for (unsigned i = 0; i < 100 && road == 4; i++) Step(1);
    CHECK(road == 5);
    Sim_SetTrack(TRACK_CENTER);
    for (unsigned i = 0; i < 150 && road == 5; i++) Step(1);
    CHECK(road == 6);

    Sim_SetTrack(TRACK_ALL);
    Step(80);
    CHECK(road == 6);
    Sim_SetTrack(0);
    Sim_Echo(1, 450);
    Step(1);
    CHECK(Sim_Triggers(1) == 1 && Moving(20, 20));
    Sim_SetTrack(TRACK_CENTER);
    for (unsigned i = 0; i < 100 && road == 6; i++) Step(1);
    CHECK(road == 7);

    Realign(1);
    Sim_SetTrack(TRACK_ALL);
    Step(110);
    Stopped(MOTOR_STOP_FINISH);
}

int main(int argc, char **argv)
{
    const char *name;
    CHECK(argc == 2);
    name = argv[1];
    if (strcmp(name, "start-held") == 0) Sim_BootWithStartHeld();
    else Sim_Boot();
    if (strcmp(name, "timers-keys") == 0) TimersAndKeys();
    else if (strcmp(name, "start-held") == 0) StartHeld();
    else if (strcmp(name, "start-pa10") == 0) StartWithKey(GPIO_PIN_10);
    else if (strcmp(name, "stage1-tick-wrap") == 0) Stage1TickWrap();
    else
    {
        Start();
        if (strncmp(name, "stop-", 5) == 0) OperatorStop(name + 5);
        else if (strcmp(name, "fault-hard") == 0) Fault(HardFault_Handler);
        else if (strcmp(name, "fault-bus") == 0) Fault(BusFault_Handler);
        else if (strcmp(name, "fault-usage") == 0) Fault(UsageFault_Handler);
        else if (strcmp(name, "fault-mem") == 0) Fault(MemManage_Handler);
        else if (strcmp(name, "fault-nmi") == 0) Fault(NMI_Handler);
        else if (strcmp(name, "fault-error") == 0) Fault(Error_Handler);
        else if (strcmp(name, "finish") == 0) Finish();
        else if (strcmp(name, "tracking") == 0) Tracking();
        else if (strcmp(name, "line-persistent") == 0) LineLost(0);
        else if (strcmp(name, "line-repeated") == 0) LineLost(1);
        else if (strcmp(name, "pickup") == 0) Pickup(1);
        else if (strcmp(name, "pickup-timeout") == 0) Pickup(0);
        else if (strcmp(name, "placement-timeout") == 0) Placement(-1);
        else if (strcmp(name, "placement-invalid") == 0) Placement(-2);
        else if (strcmp(name, "placement-expired") == 0) Placement(-3);
        else if (strncmp(name, "place-", 6) == 0) Placement(atoi(name + 6));
        else if (strcmp(name, "sonic-measurement") == 0) SonicMeasurement();
        else if (strcmp(name, "sonic-near") == 0) SonicDriving(200, 15, 0);
        else if (strcmp(name, "sonic-far") == 0) SonicDriving(1200, 0, 15);
        else if (strcmp(name, "sonic-no-echo") == 0) SonicDriving(0, 0, 0);
        else if (strcmp(name, "sonic-requires-valid") == 0) SonicRequiresValidEcho();
        else if (strcmp(name, "realign") == 0) Realign(1);
        else if (strcmp(name, "realign-timeout") == 0) Realign(0);
        else if (strcmp(name, "course") == 0) Course();
        else CHECK(0);
    }
    printf("PASS %s\n", name);
    return 0;
}
