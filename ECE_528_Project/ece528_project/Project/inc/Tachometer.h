/**
 * @file Tachometer.h
 * @brief Tachometer (wheel encoder) driver for the TI-RSLK MAX using Timer_A3 capture.
 *
 * Pins:
 *   Right tach A : P10.4 (TA3.0, CCR0)    Right tach B : P5.0
 *   Left  tach A : P10.5 (TA3.1, CCR1)    Left  tach B : P5.2
 *
 * Both edges of channel A are captured, so each edge is one tick. Expect about
 * 360 ticks per wheel revolution; measure it by hand-rotating a wheel
 * and store the result in TACH_TICKS_PER_REV.
 *
 * @note Ticks are signed; forward motion counts up, reverse counts down.
 *
 * @author John Lacebal
 */

#ifndef INC_TACHOMETER_H_
#define INC_TACHOMETER_H_

#include <stdint.h>
#include "msp.h"

// ---------------------------------------------------------------------------
// calibration constants
// ---------------------------------------------------------------------------
#define TACH_TICKS_PER_REV      720.0f      // measure by hand-rotating a wheel 10 turns

// ---------------------------------------------------------------------------
// Direction decoding
//
// TACH_USE_XOR = 1 : treat A/B as quadrature. Direction is A XOR B sampled at
//                    each edge of A (works for both rising and falling edges).
// TACH_USE_XOR = 0 : treat B as a plain direction level (B alone decides).
//
// The *_FWD_VALUE macros give the decoded value (0 or 1) that means "forward"
// for each wheel. The motors are mirrored, so the two may differ.
// ---------------------------------------------------------------------------

#define TACH_USE_XOR            1
#define TACH_LEFT_FWD_VALUE     0
#define TACH_RIGHT_FWD_VALUE    0

/**
 * @brief Initializes the Timer_A3 capture on P10.4/P10.5 and the B channels on P5.0/P5.2.
 *        Both tick counters are reset to zero. Call after Clock_Init48MHz().
 *
 * @param none
 *
 * @return none
 */
void Tachometer_Init(void);

/**
 * @brief Take a snapshot of the signed tick counters.
 *
 * The two reads are not simultaneous, so the pair can be skewed by at most a tick, which
 * is negligible for odometry. Call this once per control cycle and compare against the previous
 * snapshot.
 *
 * @param left_ticks  Measures how far the left wheel has turned. At roughly 360 ticks per
 *                    revolution, one tick is about 1/360 of a turn, or about 0.6 mm of travel
 *                    on a 70 mm wheel. Forward motion counts up and reverse counts down.
 *
 * @param right_ticks Measures how far the right wheel has turned. At roughly 360 ticks per
 *                    revolution, one tick is about 1/360 of a turn, or about 0.6 mm of travel
 *                    on a 70 mm wheel. Forward motion counts up and reverse counts down.
 *
 * @return none
 */
void Tachometer_Get_Ticks(int32_t *left_ticks, int32_t *right_ticks);

/**
 * @brief For left wheel, time between the last two encoder edges, in Timer_A3 counts (1.5 MHz, 0.667 us each).
 *        Only valid while edges are arriving faster than ~43 ms apart (16-bit timer). Intended for
 *        low-speed diagnostics, not main speed estimate.
 *
 * @param none
 *
 * @return uint16_t The time between the two last encoder edges on the left wheel, in Timer_A3 counts
 */
uint16_t Tachometer_Get_Left_Period(void);

/**
 * @brief For right wheel, time between the last two encoder edges, in Timer_A3 counts (1.5 MHz, 0.667 us each).
 *        Only valid while edges are arriving faster than ~43 ms apart (16-bit timer). Intended for
 *        low-speed diagnostics, not main speed estimate.
 *
 * @param none
 *
 * @return uint16_t The time between the two last encoder edges on the right wheel, in Timer_A3 counts
 */
uint16_t Tachometer_Get_Right_Period(void);

/**
 * @brief Reset both left and right tick counters to 0.
 *
 * @param none
 *
 * @return none
*/
void Tachometer_Reset(void);

#endif /* INC_TACHOMETER_H_ */
