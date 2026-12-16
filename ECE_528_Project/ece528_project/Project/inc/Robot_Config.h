/**
 * @file Robot_Config.h
 *
 * @brief Physical constants and loop rate shared by odometry and control.
 *
 * @author John Lacebal
 */

#ifndef INC_ROBOT_CONFIG_H_
#define INC_ROBOT_CONFIG_H_

#include "../inc/Tachometer.h"      // TACH_TICKS_PER_REV (360, confirmed)

#define PI_F                3.14159265f

#define WHEEL_DIAMETER_MM   70.0f   // measured
#define WHEEL_BASE_MM       140.0f  // measured

// Distance a wheel travels per encoder tick = pi * D / ticks_per_rev
#define MM_PER_TICK         (PI_F * WHEEL_DIAMETER_MM / TACH_TICKS_PER_REV)

// Control loop (must match the Timer_A1 period: 15000 -> 100 Hz)
#define CONTROL_RATE_HZ     100.0f
#define CONTROL_DT_S        (1.0f / CONTROL_RATE_HZ)

#endif /* INC_ROBOT_CONFIG_H_ */
