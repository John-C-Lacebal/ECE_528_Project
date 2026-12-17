/**
 * @file main.c
 *
 * @brief Main source code for the project.
 *
 * @author John Lacebal
 */

#include <stdio.h>
#include <stdint.h>
#include "msp.h"
#include <math.h>

#include "../inc/BLE_UART.h"
#include "../inc/Clock.h"
#include "../inc/CortexM.h"
#include "../inc/EUSCI_A0_UART.h"
#include "../inc/GPIO.h"
#include "../inc/Motor.h"
#include "../inc/Tachometer.h"
#include "../inc/Timer_A1_Interrupt.h"
#include "../inc/Robot_Config.h"
#include "../inc/Odometry.h"
#include "../inc/WheelControl.h"
#include "../inc/Telemetry.h"
#include "../inc/Navigation.h"
#include "../inc/MotionControls.h"
#include "../inc/Process_BLE_UART_Data.h"

#define SQUARE_SIDE_MM      1000.0f
#define RUN_TIMEOUT_CYCLES  9000u       // 90 s safety limit
#define STALL_CHECK_CYCLES  300u        // after 3 s the pose must have changed
#define TELEMETRY_DECIMATION    2       // log every 2nd cycle = 50 Hz

static volatile uint32_t Cycle_Count = 0;       // incremented at 100 Hz

// Run trace: one sample every 10 cycles (10 Hz), printed after the run
#define TRACE_SIZE          320u
#define TRACE_DECIMATION    10u

typedef struct
{
    uint32_t cycle;
    uint8_t  state;         // 0 idle, 1 turn, 2 drive, 3 done
    uint8_t  index;         // waypoint being pursued
    int16_t  x_mm, y_mm;
    int16_t  theta_ddeg;    // 0.1 degree units
    int16_t  ref_left, ref_right;
    int16_t  meas_left, meas_right;
} Trace_Sample;

static Trace_Sample Trace[TRACE_SIZE];
static volatile uint32_t Trace_Count = 0;
static volatile uint8_t Trace_Active = 0;

static void Control_Task(void) {
    static int32_t previous_left = 0;
    static int32_t previous_right = 0;
    int32_t left, right;

    Tachometer_Get_Ticks(&left, &right);
    int32_t delta_left  = left  - previous_left;
    int32_t delta_right = right - previous_right;
    previous_left  = left;
    previous_right = right;

    Odometry_Update(delta_left, delta_right);
    Nav_Update();
    WheelControl_Update(delta_left, delta_right);

    Cycle_Count++;

    if (Trace_Active && ((Cycle_Count % TRACE_DECIMATION) == 0) && (Trace_Count < TRACE_SIZE))
    {
        Pose pose;
        WheelStatus status;
        Trace_Sample *t = &Trace[Trace_Count];

        Odometry_Get_Pose(&pose);
        WheelControl_Get_Status(&status);

        t->cycle      = Cycle_Count;
        t->state      = Nav_Get_State();
        t->index      = Nav_Get_Index();
        t->x_mm       = (int16_t)pose.x_mm;
        t->y_mm       = (int16_t)pose.y_mm;
        t->theta_ddeg = (int16_t)(pose.theta_rad * 572.958f);
        t->ref_left   = (int16_t)status.ref_left;
        t->ref_right  = (int16_t)status.ref_right;
        t->meas_left  = (int16_t)status.meas_left;
        t->meas_right = (int16_t)status.meas_right;
        Trace_Count++;
    }
}

static void Report(const char *label) {
    int32_t  Delta_Left;       // ticks per 10 ms
    int32_t  Delta_Right;
    int32_t l, r;
    Tachometer_Get_Ticks(&l, &r);
    printf("%-8s cycles=%6lu  L=%7ld R=%7ld  dL=%4ld dR=%4ld\r\n",
           label, (unsigned long)Cycle_Count, (long)l, (long)r,
           (long)Delta_Left, (long)Delta_Right);
}

// Print queued samples as CSV. Integers only, so printf needs no float support.
// x, y in 0.1 mm; theta in 0.01 degree.
static void Print_Samples(void)
{
    Telemetry_Sample s;

    while (Telemetry_Pop(&s))
    {
        printf("%lu,%d,%d,%d,%d,%d,%d,%ld,%ld,%ld\r\n",
               (unsigned long)s.cycle,
               (int)s.ref_left,  (int)s.ref_right,
               (int)s.meas_left, (int)s.meas_right,
               (int)s.duty_left, (int)s.duty_right,
               (long)(s.x_mm * 10.0f),
               (long)(s.y_mm * 10.0f),
               (long)(s.theta_rad * 5729.578f));
    }
}

// Run for a number of 100 Hz cycles while draining the telemetry buffer
static void Run_For(uint32_t cycles)
{
    uint32_t end = Cycle_Count + cycles;

    while (Cycle_Count < end)
    {
        Print_Samples();
    }
}

// Bump switches: P4.0, P4.2, P4.3, P4.5, P4.6, P4.7 (active low, internal pull-ups)
#define BUMP_SWITCH_MASK    0xED

static void Bump_Switches_Init(void)
{
    P4->SEL0 &= ~BUMP_SWITCH_MASK;
    P4->SEL1 &= ~BUMP_SWITCH_MASK;
    P4->DIR  &= ~BUMP_SWITCH_MASK;
    P4->REN  |=  BUMP_SWITCH_MASK;
    P4->OUT  |=  BUMP_SWITCH_MASK;
}

// 1 while any bump switch is pressed (they read 0 when pressed)
static uint8_t Start_Pressed(void)
{
    return ((P4->IN & BUMP_SWITCH_MASK) != BUMP_SWITCH_MASK);
}

static void Wait_For_Bump(const char *message)
{
    printf("%s\r\n", message);

    while (!Start_Pressed()) { }     // wait for press (active low)
    Clock_Delay1ms(1);
    while (Start_Pressed()) { }      // wait for release
    Clock_Delay1ms(5000);
}

// x, y in 0.1 mm; theta in 0.01 degree
static void Print_Pose(const char *label, const Pose *pose)
{
    printf("%s x=%ld y=%ld (0.1 mm) theta=%ld (0.01 deg)\r\n",
           label,
           (long)(pose->x_mm * 10.0f),
           (long)(pose->y_mm * 10.0f),
           (long)(pose->theta_rad * 5729.578f));
}


static void Test_A_Step_Response(void) {
    Wait_For_Bump("Test A: robot ON A STAND. Press any bumper to start.");

    Telemetry_Clear();
    printf("cyc,refL,refR,measL,measR,dutyL,dutyR,x_0.1mm,y_0.1mm,theta_0.01deg\r\n");

    WheelControl_Enable();

    WheelControl_Set_Speed(150.0f, 150.0f);
    Run_For(150);
    WheelControl_Set_Speed(300.0f, 300.0f);
    Run_For(150);
    WheelControl_Set_Speed(-150.0f, -150.0f);
    Run_For(200);
    WheelControl_Set_Speed(0.0f, 0.0f);
    Run_For(100);

    WheelControl_Disable();
    Run_For(10);
    Print_Samples();
    printf("Test A done. Dropped samples: %lu\r\n", (unsigned long)Telemetry_Dropped());
}

static void Test_B_Straight_Line(void)
{
    Pose pose;

    Wait_For_Bump("Test B: robot ON THE FLOOR, 1 m clear ahead. Press any bumper to start.");

    Telemetry_Clear();
    Odometry_Reset();
    printf("cyc,refL,refR,measL,measR,dutyL,dutyR,x_0.1mm,y_0.1mm,theta_0.01deg\r\n");

    uint32_t timeout = Cycle_Count + 600;       // 6 s safety limit
    WheelControl_Enable();
    WheelControl_Set_Velocity(200.0f, 0.0f);

    while (Cycle_Count < timeout)
    {
        Odometry_Get_Pose(&pose);
        if (pose.x_mm >= 500.0f)
        {
            break;
        }
        Print_Samples();
    }

    WheelControl_Set_Speed(0.0f, 0.0f);
    Run_For(100);                               // let it decelerate
    WheelControl_Disable();
    Run_For(10);
    Print_Samples();

    Odometry_Get_Pose(&pose);
    printf("Odometry final pose: x=%ld y=%ld (0.1 mm), theta=%ld (0.01 deg)\r\n",
           (long)(pose.x_mm * 10.0f),
           (long)(pose.y_mm * 10.0f),
           (long)(pose.theta_rad * 5729.578f));
    printf("Measure the real distance and heading and compare.\r\n");
}

static void Print_Trace(void)
{
    printf("cyc,state,idx,x_mm,y_mm,theta_0.1deg,refL,refR,measL,measR\r\n");

    for (uint32_t i = 0; i < Trace_Count; i++)
    {
        printf("%lu,%u,%u,%d,%d,%d,%d,%d,%d,%d\r\n",
               (unsigned long)Trace[i].cycle,
               (unsigned)Trace[i].state,
               (unsigned)Trace[i].index,
               (int)Trace[i].x_mm, (int)Trace[i].y_mm,
               (int)Trace[i].theta_ddeg,
               (int)Trace[i].ref_left,  (int)Trace[i].ref_right,
               (int)Trace[i].meas_left, (int)Trace[i].meas_right);
    }
}

static void Run_Square(Nav_Mode mode, const char *name)
{
    const Waypoint square[4] =
    {
        { SQUARE_SIDE_MM, 0.0f },
        { SQUARE_SIDE_MM, SQUARE_SIDE_MM },
        { 0.0f,           SQUARE_SIDE_MM },
        { 0.0f,           0.0f }
    };

    Pose pose;
    char label[24];

    Odometry_Reset();
    WheelControl_Enable();
    Trace_Count = 0;
    Trace_Active = 1;
    Nav_Start(square, 4, mode);

    uint32_t start_cycle = Cycle_Count;
    uint32_t timeout = start_cycle + RUN_TIMEOUT_CYCLES;
    uint8_t stalled = 0;
    uint8_t stall_checked = 0;

    while (!Nav_Is_Done() && (Cycle_Count < timeout))
    {
        // No printing while driving. After 3 s the pose must have moved,
        // otherwise the wheels are blocked or not turning: stop the motors.
        if (!stall_checked && ((Cycle_Count - start_cycle) >= STALL_CHECK_CYCLES))
        {
            stall_checked = 1;
            Odometry_Get_Pose(&pose);

            if ((fabsf(pose.x_mm) < 5.0f) &&
                (fabsf(pose.y_mm) < 5.0f) &&
                (fabsf(pose.theta_rad) < 0.05f))
            {
                stalled = 1;
                break;
            }
        }
    }

    if (!Nav_Is_Done())
    {
        Nav_Abort();
    }

    // Let the wheels come to rest, then release the motors
    uint32_t settle_end = Cycle_Count + 100;
    while (Cycle_Count < settle_end) { }
    WheelControl_Disable();
    settle_end = Cycle_Count + 10;
    while (Cycle_Count < settle_end) { }

    Trace_Active = 0;

    printf("\r\n%s run finished in %lu cycles (%s)\r\n",
           name,
           (unsigned long)Cycle_Count,
           Nav_Is_Done() ? "reached last waypoint" : (stalled ? "NO MOTION DETECTED" : "TIMED OUT"));

    for (uint8_t i = 0; i < Nav_Get_Index(); i++)
    {
        Nav_Get_Arrival_Pose(i, &pose);
        sprintf(label, "Arrived wp %u:", (unsigned)i);
        Print_Pose(label, &pose);
    }

    Odometry_Get_Pose(&pose);
    Print_Pose("Final odometry pose:", &pose);
    printf("Measure the real end position relative to the start mark (x forward, y left).\r\n");

    printf("\r\nRun trace (10 Hz):\r\n");
    Print_Trace();
}

int main(void) {

    DisableInterrupts();

    Clock_Init48MHz();

    EUSCI_A0_UART_Init_Printf();

    Tachometer_Init();

    Buttons_Init();

    Bump_Switches_Init();

    BLE_UART_Init();

    Motor_Init();

    WheelControl_Init();

    Odometry_Reset();

    Nav_Init();

    Motion_Init(&Cycle_Count);

    Timer_A1_Interrupt_Init(Control_Task, TIMER_A1_100HZ_PERIOD);

    char BLE_UART_Buffer[BLE_UART_BUFFER_SIZE] = {0};

    EnableInterrupts();

    Clock_Delay1ms(1000);
    BLE_UART_Reset();

    BLE_UART_OutString("BLE UART Active \r\n");
    Clock_Delay1ms(1000);

//    CTRL + / to comment/uncomment lines

//     ---- Test 1: hand rotation ----
//     printf("Test 1: rotate wheels by hand\r\n");
//     for (int i = 0; i < 1000; i++) {
//         Report("hand");
//         Clock_Delay1ms(200);
//     }

//    // ---- Test 2: motors ----
//    printf("Test 2: motors forward, then backward\r\n");
//    Tachometer_Reset();
//
//    Motor_SetWheels(3000, 3000);
//    for (int i = 0; i < 20; i++) {
//        Report("fwd");
//        Clock_Delay1ms(100);
//    }
//
//    Motor_SetWheels(-3000, -3000);
//    for (int i = 0; i < 20; i++) {
//        Report("back");
//        Clock_Delay1ms(100);
//    }
//
//    Motor_SetWheels(0, 0);
//    Motor_Stop();
//    printf("Done\r\n");

    // ---- Test 3: telemetry + odometry ----
//    Test_A_Step_Response();
//    Test_B_Straight_Line();
//    printf("All tests complete.\r\n");

//    // ---- Test 4: square navigation ----
//    Clock_Delay1ms(8000);
//    Run_Square(NAV_TURN_THEN_DRIVE, "Square (turn-then-drive)");
//    printf("All tests complete.\r\n");

    while(1) {
                int string_size = BLE_UART_InString(BLE_UART_Buffer, BLE_UART_BUFFER_SIZE);
                printf("BLE UART Data: ");
                for (int i = 0; i < string_size; i++) {
                    printf("%c", BLE_UART_Buffer[i]);
                }
                printf("\n");
                Process_BLE_UART_Data(BLE_UART_Buffer);
    }

}
