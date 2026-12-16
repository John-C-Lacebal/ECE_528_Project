/**
 * @file Tachometer.c
 * @brief Tachometer driver using Timer_A3 capture on both edges of channel A.
 *
 * Right wheel -> TA3.0 (P10.4) -> CCR0 -> TA3_0_IRQHandler  (IRQ 14)
 * Left  wheel -> TA3.1 (P10.5) -> CCR1 -> TA3_N_IRQHandler  (IRQ 15, shared vector)
 *
 * Timer_A3 runs in continuous mode from SMCLK (12 MHz) / 8 = 1.5 MHz.
 * The ISRs are kept short: read direction, update a signed counter, store the
 * capture time. All speed and odometry math happens in the control loop.
 *
 * @author John Lacebal
 */

#include "../inc/Tachometer.h"

#define TACH_ISR_PRIORITY   1       // above the control loop (2), below the bump switches (0)

static volatile int32_t Left_Ticks  = 0;
static volatile int32_t Right_Ticks = 0;

static volatile uint16_t Left_Last_Capture   = 0;
static volatile uint16_t Right_Last_Capture  = 0;
static volatile uint16_t Left_Period         = 0xFFFF;
static volatile uint16_t Right_Period        = 0xFFFF;

void Tachometer_Init(void)
{
    // Channel A pins: P10.4 and P10.5 as Timer_A3 capture inputs
    // (primary module function, input direction)
    P10->SEL0 |= 0x30;
    P10->SEL1 &= ~0x30;
    P10->DIR  &= ~0x30;

    // Channel B pins: P5.0 (right) and P5.2 (left) as GPIO inputs
    // P5.4 and P5.5 are the motor direction outputs
    P5->SEL0 &= ~0x05;
    P5->SEL1 &= ~0x05;
    P5->DIR  &= ~0x05;

    // Stop the timer while configuring
    TIMER_A3->CTL &= ~0x0030;

    // SMCLK source (TASSEL = 10b), divide by 8 (ID = 11b), no expansion divider
    TIMER_A3->CTL |= 0x02C0;
    TIMER_A3->EX0 = 0x0000;

    // CCR0 (right) and CCR1 (left): capture on both edges (CM = 11b),
    // input CCIxA (CCIS = 00b), synchronous capture (SCS = 1), capture mode
    // (CAP = 1), interrupt enabled (CCIE = 1) -> 0xC910
    TIMER_A3->CCTL[0] |= 0xC910;
    TIMER_A3->CCTL[1] |= 0xC910;

    Left_Ticks = 0;
    Right_Ticks = 0;

    // NVIC priorities. Drivers treat NVIC->IP as 32-bit words
    // IRQ 14 (TA3_0) is bits 23:16 and IRQ 15 (TA3_N) is bits 31:24 of IP[3].
    NVIC->IP[3] = (NVIC->IP[3] & 0x0000FFFF)
                | ((uint32_t)(TACH_ISR_PRIORITY << 5) << 16)
                | ((uint32_t)(TACH_ISR_PRIORITY << 5) << 24);

    // Enable IRQ 14 and IRQ 15
    NVIC->ISER[0] = (1u << 14) | (1u << 15);

    // Clear the timer and start in continuous mode (MC = 10b)
    TIMER_A3->CTL |= 0x0004;
    TIMER_A3->CTL |= 0x0020;
}

void Tachometer_Get_Ticks(int32_t *left_ticks, int32_t *right_ticks)
{
    *left_ticks  = Left_Ticks;
    *right_ticks = Right_Ticks;
}

uint16_t Tachometer_Get_Left_Period(void)  {
    return Left_Period;
}

uint16_t Tachometer_Get_Right_Period(void) {
    return Right_Period;
}

void Tachometer_Reset(void)
{
    Left_Ticks = 0;
    Right_Ticks = 0;
}

static inline uint8_t Decode_Forward(uint8_t a_level, uint8_t b_level)
{
#if TACH_USE_XOR
    return (uint8_t)(a_level ^ b_level);
#else
    (void)a_level;
    return b_level;
#endif
}

// Right wheel: TA3.0 on CCR0 has its own vector
void TA3_0_IRQHandler(void)
{

    uint16_t now = (uint16_t)TIMER_A3->CCR[0];
    TIMER_A3->CCTL[0] &= ~0x0001;

    uint8_t a = (P10->IN >> 4) & 0x01;
    uint8_t b = (P5->IN  >> 0) & 0x01;

    if (Decode_Forward(a,b) == TACH_RIGHT_FWD_VALUE) {
        Right_Ticks++;
    } else {
        Right_Ticks--;
    }

    Right_Period       = (uint16_t)(now - Right_Last_Capture);
    Right_Last_Capture = now;
}

// Left wheel: TA3.1 on CCR1 shares the TA3_N vector
void TA3_N_IRQHandler(void)
{
    if (TIMER_A3->CCTL[1] & 0x0001)
    {
        uint16_t now = (uint16_t)TIMER_A3->CCR[1];
        TIMER_A3->CCTL[1] &= ~0x0001;

        uint8_t a = (P10->IN >> 5) & 0x01;
        uint8_t b = (P5->IN  >> 2) & 0x01;

        if (Decode_Forward(a, b) == TACH_LEFT_FWD_VALUE) {
            Left_Ticks++;
        } else {
            Left_Ticks--;
        }

        Left_Period       = (uint16_t)(now - Left_Last_Capture);
        Left_Last_Capture = now;
    }
}
