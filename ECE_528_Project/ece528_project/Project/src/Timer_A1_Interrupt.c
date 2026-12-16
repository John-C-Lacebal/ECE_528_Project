/**
 * @file Timer_A1_Interrupt.c
 * @brief Periodic interrupt on Timer_A1 using SMCLK / 8 so rates down to ~23 Hz work.
 *
 * Changes from the lab version:
 *  - Added ID = 3 (divide by 8): the timer clock is 1.5 MHz, so a 100 Hz loop
 *    fits in the 16-bit period register (15000 counts).
 *  - Priority set to level 2 (via TIMER_A1_ISR_PRIORITY).
 *  - The task pointer is private to this file.
 *
 * @author John Lacebal
 *
 */

#include "../inc/Timer_A1_Interrupt.h"

void Timer_A1_Interrupt_Init(void(*task)(void), uint16_t period) {
    Timer_A1_Task = task;

    // Halt Timer A1 (clear MC bits)
    TIMER_A1->CTL &= ~0x0030;

    // SMCLK source (TASSEL = 10b), divide by 8 (ID = 11b)
    TIMER_A1->CTL |= 0x02C0;

    // No additional expansion divider
    TIMER_A1->EX0 = 0x0000;

    // Enable the CCR0 compare interrupt
    TIMER_A1->CCTL[0] |= 0x0010;

    // Up mode counts 0..CCR0, so the interrupt period is (CCR0 + 1) counts
    TIMER_A1->CCR[0] = (uint16_t)(period - 1);

    // Timer A1 CCR0 is IRQ 10: priority is bits 23:16 of IP[2]
    NVIC->IP[2] = (NVIC->IP[2] & 0xFF00FFFF)
    | ((uint32_t)(TIMER_A1_ISR_PRIORITY << 5) << 16);

    // Enable IRQ 10
    NVIC->ISER[0] = (1u << 10);

    // Clear the timer (TACLR) and start in up mode (MC = 01b)
    TIMER_A1->CTL |= 0x0004;
    TIMER_A1->CTL |= 0x0010;
}

void Timer_A1_Stop(void)
{
    // Halt Timer A1 by clearing the MC bits in the CTL register
    TIMER_A1->CTL &= ~0x0030;

    // Disable Interrupt 10 in NVIC by setting Bit 10 of the ICER register
    NVIC->ICER[0] = 0x00000400;
}

void TA1_0_IRQHandler(void)
{
    // Acknowledge Capture/Compare interrupt and clear it
    TIMER_A1->CCTL[0] &= ~0x0001;

    // Execute the user-defined task
    (*Timer_A1_Task)();
}
