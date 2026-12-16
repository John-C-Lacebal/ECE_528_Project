/**
 * @file WheelControl.c
 * @brief Per-wheel PI speed controller with feedforward, anti-windup and
 *        acceleration limiting.
 *
 * Per wheel, each cycle:
 *   1. Measured speed = tick delta * mm_per_tick * rate, low-pass filtered.
 *   2. Reference speed slews toward the command at WC_ACCEL_LIMIT_MM_S2.
 *   3. duty = Kff * ref + deadband + Kp * error + integral
 *   4. Output clamped to +/-MOTOR_DUTY_MAX; the integral stops growing while
 *      the output is saturated and the error would push it further.
 *
 * @author John Lacebal
 */

#include <math.h>
#include "../inc/WheelControl.h"
#include "../inc/Robot_Config.h"
#include "../inc/Motor.h"

typedef struct
{
    float v_cmd;        // commanded speed, mm/s (written by the main loop)
    float v_ref;        // rate-limited reference, mm/s
    float v_meas;       // filtered measured speed, mm/s
    float integral;     // integral term, PWM counts
    int16_t duty;       // last output
} Wheel;

static Wheel Left_Wheel;
static Wheel Right_Wheel;

static volatile uint8_t Enabled = 0;
static uint8_t Motors_Stopped = 1;      // only touched in the ISR

static void Wheel_Clear(Wheel *w)
{
    w->v_cmd = 0.0f;
    w->v_ref = 0.0f;
    w->integral = 0.0f;
    w->duty = 0;
}

static void Wheel_Measure(Wheel *w, int32_t delta_ticks)
{
    float v_raw = (float)delta_ticks * MM_PER_TICK * CONTROL_RATE_HZ;
    w->v_meas += WC_SPEED_FILTER_ALPHA * (v_raw - w->v_meas);
}

static int16_t Wheel_Control(Wheel *w, float kff)
{

    float max_step = WC_ACCEL_LIMIT_MM_S2 * CONTROL_DT_S;
    float diff = w->v_cmd - w->v_ref;
    float previous_ref = w->v_ref;

    if (diff > max_step)
    {
        diff = max_step;
    }
    else if (diff < -max_step)
    {
        diff = -max_step;
    }
    w->v_ref += diff;

    // Fully stopped: output zero and clear the integral
    if ((w->v_cmd == 0.0f) && (fabsf(w->v_ref) < 1.0f))
    {
        w->v_ref = 0.0f;
        w->integral = 0.0f;
        w->duty = 0;
        return 0;
    }

    // Reversal: the old integral would fight the new direction
    if ((previous_ref * w->v_ref) < 0.0f)
    {
        w->integral = 0.0f;
    }

    float error = w->v_ref - w->v_meas;
    float integral_step = WC_KI * error * CONTROL_DT_S;

    w->integral += integral_step;
    if (w->integral > WC_INTEGRAL_LIMIT)
    {
        w->integral = WC_INTEGRAL_LIMIT;
    }
    else if (w->integral < -WC_INTEGRAL_LIMIT)
    {
        w->integral = -WC_INTEGRAL_LIMIT;
    }

    float deadband = (w->v_ref > 0.0f) ? WC_DEADBAND_COUNTS : -WC_DEADBAND_COUNTS;
    float output = (kff * w->v_ref) + deadband + (WC_KP * error) + w->integral;

    // Saturate, and undo this cycle's integration if it pushed further into saturation
    if (output > (float)MOTOR_DUTY_MAX)
    {
        output = (float)MOTOR_DUTY_MAX;
        if (error > 0.0f)
        {
            w->integral -= integral_step;
        }
    }
    else if (output < -(float)MOTOR_DUTY_MAX)
    {
        output = -(float)MOTOR_DUTY_MAX;
        if (error < 0.0f)
        {
            w->integral -= integral_step;
        }
    }

    w->duty = (int16_t)output;
    return w->duty;
}

void WheelControl_Init(void)
{
    Enabled = 0;
    Motors_Stopped = 1;
    Wheel_Clear(&Left_Wheel);
    Wheel_Clear(&Right_Wheel);
    Left_Wheel.v_meas = 0.0f;
    Right_Wheel.v_meas = 0.0f;
}

void WheelControl_Enable(void)
{
    Enabled = 1;
}

void WheelControl_Disable(void)
{
    // The ISR sees the flag, clears the state and stops the motors, so all
    // motor writes stay in one context.
    Enabled = 0;
}

void WheelControl_Set_Speed(float left_mm_s, float right_mm_s)
{
    if (left_mm_s > WC_MAX_WHEEL_SPEED)
    {
        left_mm_s = WC_MAX_WHEEL_SPEED;
    }
    else if (left_mm_s < -WC_MAX_WHEEL_SPEED)
    {
        left_mm_s = -WC_MAX_WHEEL_SPEED;
    }

    if (right_mm_s > WC_MAX_WHEEL_SPEED)
    {
        right_mm_s = WC_MAX_WHEEL_SPEED;
    }
    else if (right_mm_s < -WC_MAX_WHEEL_SPEED)
    {
        right_mm_s = -WC_MAX_WHEEL_SPEED;
    }

    // Each float store is a single aligned write. The pair can differ by one
    // cycle at worst, which the slew limiter hides.
    Left_Wheel.v_cmd = left_mm_s;
    Right_Wheel.v_cmd = right_mm_s;
}

void WheelControl_Set_Velocity(float v_mm_s, float omega_rad_s)
{
    float half_diff = omega_rad_s * WHEEL_BASE_MM * 0.5f;
    WheelControl_Set_Speed(v_mm_s - half_diff, v_mm_s + half_diff);
}

void WheelControl_Update(int32_t delta_left_ticks, int32_t delta_right_ticks)
{
    Wheel_Measure(&Left_Wheel, delta_left_ticks);
    Wheel_Measure(&Right_Wheel, delta_right_ticks);

    if (!Enabled)
    {
        if (!Motors_Stopped)
        {
            Motor_Stop();
            Motors_Stopped = 1;
        }
        Wheel_Clear(&Left_Wheel);
        Wheel_Clear(&Right_Wheel);
        return;
    }

    Motors_Stopped = 0;

    int16_t left_duty  = Wheel_Control(&Left_Wheel,  WC_KFF_LEFT);
    int16_t right_duty = Wheel_Control(&Right_Wheel, WC_KFF_RIGHT);

    Motor_SetWheels(left_duty, right_duty);
}

void WheelControl_Get_Status(WheelStatus *status)
{
    status->ref_left   = Left_Wheel.v_ref;
    status->ref_right  = Right_Wheel.v_ref;
    status->meas_left  = Left_Wheel.v_meas;
    status->meas_right = Right_Wheel.v_meas;
    status->duty_left  = Left_Wheel.duty;
    status->duty_right = Right_Wheel.duty;
}
