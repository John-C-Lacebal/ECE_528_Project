/**
 * @file Navigation.c
 * @brief Go-to-goal waypoint navigation (turn-then-drive and continuous).
 *
 *   rho   = distance to the goal
 *   alpha = bearing to the goal - heading, wrapped to [-pi, pi]
 *
 *   DRIVE: v     = clamp(KP_RHO * rho, V_MIN, V_MAX) * max(0, 1 - |alpha| / ALPHA_SLOW)
 *          omega = clamp(KP_ALPHA * alpha, +/-OMEGA_MAX)   (zero very close to the goal)
 *   TURN:  v = 0, omega = clamp(KP_ALPHA * alpha) with a minimum magnitude
 *
 * The linear law v = KP_RHO * rho gives a deceleration of about KP_RHO * v,
 * which stays below the wheel controller's acceleration limit so the robot
 * can stop at the goal.
 *
 * @author John Lacebal
 */

#include <math.h>
#include "../inc/Navigation.h"
#include "../inc/Robot_Config.h"
#include "../inc/WheelControl.h"

typedef enum
{
    NAV_STATE_IDLE = 0,
    NAV_STATE_TURN,
    NAV_STATE_DRIVE,
    NAV_STATE_DONE,
    NAV_STATE_TURN_ONLY
} Nav_State;

static Waypoint Goals[NAV_MAX_WAYPOINTS];
static Pose     Arrival_Poses[NAV_MAX_WAYPOINTS];
static uint8_t  Goal_Count = 0;
static volatile uint8_t Goal_Index = 0;
static Nav_Mode Mode = NAV_TURN_THEN_DRIVE;
static uint8_t  Settle_Count = 0;
static volatile Nav_State State = NAV_STATE_IDLE;   // written last when starting

static float Wrap_Angle(float angle)
{
    while (angle > PI_F)
    {
        angle -= 2.0f * PI_F;
    }
    while (angle < -PI_F)
    {
        angle += 2.0f * PI_F;
    }
    return angle;
}

static float Clamp(float value, float low, float high)
{
    if (value < low)
    {
        return low;
    }
    if (value > high)
    {
        return high;
    }
    return value;
}

void Nav_Init(void)
{
    State = NAV_STATE_IDLE;
    Goal_Count = 0;
    Goal_Index = 0;
    Settle_Count = 0;
}

uint8_t Nav_Start(const Waypoint *waypoints, uint8_t count, Nav_Mode mode)
{
    if ((count == 0) || (count > NAV_MAX_WAYPOINTS))
    {
        return 0;
    }

    // Stop the ISR from using the list while it is rewritten
    State = NAV_STATE_IDLE;

    for (uint8_t i = 0; i < count; i++)
    {
        Goals[i] = waypoints[i];
    }

    Goal_Count = count;
    Goal_Index = 0;
    Settle_Count = 0;
    Mode = mode;

    // The state is written last, so the ISR only sees a complete list
    State = (mode == NAV_TURN_THEN_DRIVE) ? NAV_STATE_TURN : NAV_STATE_DRIVE;
    return 1;
}

void Nav_Abort(void)
{
    State = NAV_STATE_IDLE;
    WheelControl_Set_Velocity(0.0f, 0.0f);
}

static float Turn_Target = 0.0f;       // heading to turn to, TURN_ONLY state

uint8_t Nav_Turn_Relative(float delta_rad)
{
    Pose pose;

    // Stop the ISR from using the target while it is rewritten
    State = NAV_STATE_IDLE;

    Odometry_Get_Pose(&pose);
    Turn_Target = Wrap_Angle(pose.theta_rad + delta_rad);
    Settle_Count = 0;

    // The state is written last, so the ISR only sees a complete target
    State = NAV_STATE_TURN_ONLY;
    return 1;
}

uint8_t Nav_Is_Done(void)
{
    return (State == NAV_STATE_DONE) ? 1 : 0;
}

uint8_t Nav_Get_Index(void)
{
    return Goal_Index;
}

uint8_t Nav_Get_State(void)
{
    return (uint8_t)State;
}

void Nav_Get_Arrival_Pose(uint8_t i, Pose *pose)
{
    if (i < NAV_MAX_WAYPOINTS)
    {
        *pose = Arrival_Poses[i];
    }
}

// Record the arrival pose and move to the next waypoint (or finish)
static void Advance(const Pose *pose)
{
    Arrival_Poses[Goal_Index] = *pose;
    Settle_Count = 0;

    if ((uint8_t)(Goal_Index + 1) >= Goal_Count)
    {
        Goal_Index = Goal_Count;
        State = NAV_STATE_DONE;
        WheelControl_Set_Velocity(0.0f, 0.0f);
    }
    else
    {
        Goal_Index++;
        State = (Mode == NAV_TURN_THEN_DRIVE) ? NAV_STATE_TURN : NAV_STATE_DRIVE;
    }
}

void Nav_Update(void)
{
    Nav_State state = State;

    if ((state == NAV_STATE_IDLE) || (state == NAV_STATE_DONE))
    {
        return;
    }

    Pose pose;
    Odometry_Get_Pose(&pose);

    if (state == NAV_STATE_TURN_ONLY)
    {
        float turn_error = Wrap_Angle(Turn_Target - pose.theta_rad);

        if (fabsf(turn_error) < NAV_TURN_TOL_RAD)
        {
            WheelControl_Set_Velocity(0.0f, 0.0f);
            Settle_Count++;
            if (Settle_Count >= NAV_TURN_SETTLE_CYCLES)
            {
                Settle_Count = 0;
                State = NAV_STATE_DONE;
            }
            return;
        }

        Settle_Count = 0;

        float turn_omega = Clamp(NAV_KP_ALPHA * turn_error, -NAV_OMEGA_MAX, NAV_OMEGA_MAX);
        if (fabsf(turn_omega) < NAV_OMEGA_MIN)
        {
            turn_omega = (turn_error > 0.0f) ? NAV_OMEGA_MIN : -NAV_OMEGA_MIN;
        }
        WheelControl_Set_Velocity(0.0f, turn_omega);
        return;
    }

    float dx = Goals[Goal_Index].x_mm - pose.x_mm;
    float dy = Goals[Goal_Index].y_mm - pose.y_mm;
    float rho = sqrtf((dx * dx) + (dy * dy));
    float alpha = Wrap_Angle(atan2f(dy, dx) - pose.theta_rad);

    uint8_t is_last = ((uint8_t)(Goal_Index + 1) >= Goal_Count) ? 1 : 0;
    float tolerance = ((Mode == NAV_CONTINUOUS) && !is_last) ? NAV_PASS_RADIUS_MM : NAV_DIST_TOL_MM;

    if (state == NAV_STATE_TURN)
    {
        // Already at the goal (for example a repeated waypoint)
        if (rho < tolerance)
        {
            Advance(&pose);
            return;
        }

        if (fabsf(alpha) < NAV_TURN_TOL_RAD)
        {
            WheelControl_Set_Velocity(0.0f, 0.0f);
            Settle_Count++;
            if (Settle_Count >= NAV_TURN_SETTLE_CYCLES)
            {
                Settle_Count = 0;
                State = NAV_STATE_DRIVE;
            }
            return;
        }

        Settle_Count = 0;

        float omega = Clamp(NAV_KP_ALPHA * alpha, -NAV_OMEGA_MAX, NAV_OMEGA_MAX);
        if (fabsf(omega) < NAV_OMEGA_MIN)
        {
            omega = (alpha > 0.0f) ? NAV_OMEGA_MIN : -NAV_OMEGA_MIN;
        }
        WheelControl_Set_Velocity(0.0f, omega);
        return;
    }

    // NAV_STATE_DRIVE
    if (rho < tolerance)
    {
        Advance(&pose);
        return;
    }

    float v = Clamp(NAV_KP_RHO * rho, NAV_V_MIN, NAV_V_MAX);

    float scale = 1.0f - (fabsf(alpha) / NAV_ALPHA_SLOW_RAD);
    if (scale < 0.0f)
    {
        scale = 0.0f;
    }
    v *= scale;

    // Very close to the goal the bearing changes wildly with small position
    // errors, so stop steering and just finish the approach
    float omega = 0.0f;
    if (rho > (2.0f * NAV_DIST_TOL_MM))
    {
        omega = Clamp(NAV_KP_ALPHA * alpha, -NAV_OMEGA_MAX, NAV_OMEGA_MAX);
    }

    WheelControl_Set_Velocity(v, omega);
}
