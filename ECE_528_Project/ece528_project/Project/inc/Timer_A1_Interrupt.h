/**
 * @file Timer_A1_Interrupt.h
 * @brief Periodic interrupt driver on Timer_A1 (replaces the 1 kHz lab version).
 *
 * Timer clock = SMCLK (12 MHz) / 8 = 1.5 MHz.
 * period = 1.5 MHz / rate, so 15000 -> 100 Hz.
 * The longest period is 65536 counts = 43.7 ms (about 22.9 Hz).
 *
 * @author John Lacebal
 */

#ifndef INC_TIMER_A1_INTERRUPT_H_
#define INC_TIMER_A1_INTERRUPT_H_

#include <stdint.h>
#include "msp.h"

#define TIMER_A1_CLOCK_HZ       1500000u
#define TIMER_A1_100HZ_PERIOD   15000u
#define TIMER_A1_ISR_PRIORITY   2       // below tachometer capture (1), above BLE/UART

// Declare pointer to the user-defined function
void (*Timer_A1_Task)(void);

/**
 * @brief Initialize Timer A1 for periodic interrupt generation.
 *
 * This function initializes Timer A1 to generate periodic interrupts with a user-defined task function
 * at a specified period. It configures the timer's clock source, prescale value, and interrupt settings.
 * The user-defined task function will be called each time the interrupt is triggered.
 *
 * @param task A pointer to the user-defined task function to be executed upon each interrupt.
 *
 * @param period The period for generating interrupts, in timer ticks.
 *
 * @note The Timer_A1_Interrupt_Init function should be called before using Timer A1 interrupts.
 *
 * @return None
 */
void Timer_A1_Interrupt_Init(void(*task)(void), uint16_t period);

/**
 * @brief Stop Timer A1 and disable its associated interrupt.
 *
 * This function halts Timer A1 by clearing its control bits and disables the corresponding interrupt in the NVIC.
 *
 * @note The Timer_A1_Interrupt_Init function should be called again to restart Timer A1 and its interrupt.
 *
 * @return None
 */
void Timer_A1_Stop(void);

#endif /* INC_TIMER_A1_INTERRUPT_H_ */
