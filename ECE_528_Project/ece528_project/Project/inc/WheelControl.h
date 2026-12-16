/**
 * @file WheelControl.h
 * @brief Per-wheel PI speed control with feedforward and acceleration limiting.
 *
 * Call WheelControl_Update() once per control cycle (100 Hz) from the control
 * ISR. It is the only place that calls Motor_SetWheels(), so motor writes
 * never race with the main loop. Set targets from the main loop with
 * WheelControl_Set_Speed() or WheelControl_Set_Velocity().
 *
 * Speeds are in mm/s, positive = forward. Angular velocity is in rad/s,
 * positive = counter-clockwise (left turn).
 *
 * @author John Lacebal
 */

#ifndef INC_WHEELCONTROL_H_
#define INC_WHEELCONTROL_H_

#include <stdint.h>

// ---------------------------------------------------------------------------
// Tunable parameters (starting values; tune from logged step responses)
// ---------------------------------------------------------------------------

// PI gains. Output units are PWM counts (0 to 14900).
#define WC_KP                   6.0f    // counts per (mm/s) of error
#define WC_KI                   120.0f   // counts per (mm/s) of error per second

// Feedforward: counts per (mm/s). Estimated from the bench data at duty 3000
// (left ~329 mm/s, right ~357 mm/s, no load). Under load the PI integral
// makes up the difference.
#define WC_KFF_LEFT             15.1f
#define WC_KFF_RIGHT            14.2f

// Added in the direction of motion to jump the motor deadband. Measure by
// raising the duty until the wheel just starts to turn. 0 = disabled.
#define WC_DEADBAND_COUNTS      550.0f

// First-order low-pass on the measured speed. 1.0 = no filtering.
// Tick quantization is +/-1 tick = +/-61 mm/s per cycle, so some filtering
// is needed.
#define WC_SPEED_FILTER_ALPHA   0.3f

// Slew limit on the commanded speed (reduces wheel slip)
#define WC_ACCEL_LIMIT_MM_S2    800.0f

// Anti-windup limit on the integral term, in PWM counts
#define WC_INTEGRAL_LIMIT       4000.0f

// Largest wheel speed command accepted, mm/s
#define WC_MAX_WHEEL_SPEED      500.0f

typedef struct
{
    float   ref_left;       // rate-limited speed reference, mm/s
    float   ref_right;
    float   meas_left;      // filtered measured speed, mm/s
    float   meas_right;
    int16_t duty_left;      // last PWM command, signed counts
    int16_t duty_right;
} WheelStatus;

/**
 *  @brief Reset controller state and leave it disabled.
 *
 *  @param none
 *
 *  @return none
 */
void WheelControl_Init(void);

/**
 *  @brief Starts closed-loop control.
 *
 *  @param none
 *
 *  @return none
 */
void WheelControl_Enable(void);

/**
 * @brief Stop the motors on the next control cycle and clear controller state.
 *
 * @param none
 *
 * @return none
 */
void WheelControl_Disable(void);

/** @brief Set per-wheel speed targets in mm/s (clamped to WC_MAX_WHEEL_SPEED).
 *
 *  @param left_mm_s  Target speed of left wheel, in mm/s
 *
 *  @param right_mm_s Target speed of right wheel, in mm/s
 *
 *  @return none
 */
void WheelControl_Set_Speed(float left_mm_s, float right_mm_s);

/**
 * @brief Set targets from a body velocity.
 *
 * @param v_mm_s       Forward speed of the robot center, in mm/s
 *
 * @param omega_rad_s  Turn rate, in rad/s (positive = left turn)
 *
 * @return none
 *
 */
void WheelControl_Set_Velocity(float v_mm_s, float omega_rad_s);

/**
 * @brief Run one control cycle. Call from the 100 Hz ISR only.
 *
 * @param delta_left_ticks   Left tick change since the previous call
 *
 * @param delta_right_ticks  Right tick change since the previous call
 *
 * @note Positive values indicate forward movement. Negative values indicate backward movement.
 *       Zero stops movement.
 *
 * @return none
 */
void WheelControl_Update(int32_t delta_left_ticks, int32_t delta_right_ticks);

/** @brief Copy the current controller state (call from the ISR for a consistent set).
 *
 * @param status
 *
 * @return none
 */
void WheelControl_Get_Status(WheelStatus *status);

#endif /* INC_WHEELCONTROL_H_ */
