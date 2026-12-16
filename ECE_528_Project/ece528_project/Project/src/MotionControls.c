/**
 * @file Motion_Commands.c
 * @brief Turn, turn-then-drive, square, triangle and circle commands (see Motion_Commands.h).
 *
 * The turn uses Nav_Turn_Relative(), which turns by the shorter way round to a
 * target heading. Turns above 90 degrees are split into steps of at most 90
 * degrees, and each step is sized from the rotation odometry actually measured
 * so far, so the 2-degree stopping tolerance of each step does not accumulate.
 *
 * The drive is a one-waypoint Nav_Start() placed straight ahead of the final
 * heading, so the navigator's heading correction keeps the path straight.
 *
 * @author John Lacebal
 */

#include <math.h>
#include "msp.h"
#include "../inc/Robot_Config.h"
#include "../inc/Odometry.h"
#include "../inc/WheelControl.h"
#include "../inc/Navigation.h"
#include "../inc/MotionControls.h"

#define BUMP_SWITCH_MASK        0xED        // P4.0, P4.2, P4.3, P4.5, P4.6, P4.7 (active low)

#define STALL_CHECK_CYCLES      300u        // after 3 s the pose must have changed
#define TURN_STEP_RAD           (PI_F / 2.0f)
#define TURN_STEP_TIMEOUT       1500u       // 15 s for one step of up to 90 degrees
#define MAX_TURN_STEPS          12u
#define DRIVE_BASE_TIMEOUT      2000u       // 20 s plus 1.5 cycles per mm
#define REST_CYCLES             100u        // 1 s for the wheels to come to rest
#define PATH_BASE_TIMEOUT       3000u       // 30 s plus 1.5 cycles per mm of path
#define CIRCLE_SEGMENTS         16u         // polygon sides; must not exceed NAV_MAX_WAYPOINTS

static volatile uint32_t *Cycles = 0;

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

static uint8_t Bump_Pressed(void)
{
    return ((P4->IN & BUMP_SWITCH_MASK) != BUMP_SWITCH_MASK);
}

static void Wait_Cycles(uint32_t count)
{
    uint32_t end = *Cycles + count;

    while ((int32_t)(*Cycles - end) < 0)
    {
        // The control ISR advances the counter
    }
}

// Wait for the navigator to finish the move it was just given.
// Stops on bump, timeout, or no progress.
static Motion_Status Wait_For_Done(uint32_t timeout_cycles)
{
    Pose start, now;
    uint32_t begin = *Cycles;
    uint8_t stall_checked = 0;

    Odometry_Get_Pose(&start);

    while (!Nav_Is_Done())
    {
        uint32_t elapsed = *Cycles - begin;

        if (Bump_Pressed())
        {
            Nav_Abort();
            return MOTION_BUMP;
        }

        if (elapsed > timeout_cycles)
        {
            Nav_Abort();
            return MOTION_TIMEOUT;
        }

        if (!stall_checked && (elapsed >= STALL_CHECK_CYCLES))
        {
            stall_checked = 1;
            Odometry_Get_Pose(&now);

            if ((fabsf(now.x_mm - start.x_mm) < 5.0f) &&
                (fabsf(now.y_mm - start.y_mm) < 5.0f) &&
                (fabsf(Wrap_Angle(now.theta_rad - start.theta_rad)) < 0.05f))
            {
                Nav_Abort();
                return MOTION_NO_MOTION;
            }
        }
    }

    return MOTION_OK;
}

// Turn by the requested angle in steps of at most 90 degrees
static Motion_Status Turn_By(float degrees)
{
    float wanted = degrees * PI_F / 180.0f;
    float turned = 0.0f;
    Pose before, after;

    for (uint8_t step_number = 0; step_number < MAX_TURN_STEPS; step_number++)
    {
        float remaining = wanted - turned;

        if (fabsf(remaining) < NAV_TURN_TOL_RAD)
        {
            break;
        }

        Odometry_Get_Pose(&before);
        Nav_Turn_Relative(Clamp(remaining, -TURN_STEP_RAD, TURN_STEP_RAD));

        Motion_Status status = Wait_For_Done(TURN_STEP_TIMEOUT);
        if (status != MOTION_OK)
        {
            return status;
        }

        // Count the rotation that really happened, not the rotation asked for
        Odometry_Get_Pose(&after);
        turned += Wrap_Angle(after.theta_rad - before.theta_rad);
    }

    return MOTION_OK;
}

// Let the wheels come to rest and release the motors
static void Finish_Move(void)
{
    Wait_Cycles(REST_CYCLES);
    WheelControl_Disable();
    Wait_Cycles(10);
}

// Run a path described in the robot's own frame at the moment the command
// starts: u ahead of the starting pose and v to its left. Every point is
// rotated and shifted into the odometry frame, so the path starts where the
// robot is, and a last point of (0, 0) brings it back to the start position.
static Motion_Status Run_Local_Path(const Waypoint *local_path, uint8_t count, Nav_Mode mode,
                                    float path_length_mm, uint8_t clockwise)
{
    Waypoint route[NAV_MAX_WAYPOINTS];
    Pose start;
    Motion_Status status;

    if (Cycles == 0)
    {
        return MOTION_NOT_READY;
    }
    if ((count == 0) || (count > NAV_MAX_WAYPOINTS))
    {
        return MOTION_BAD_ARGUMENT;
    }

    Odometry_Get_Pose(&start);
    float c = cosf(start.theta_rad);
    float s = sinf(start.theta_rad);

    for (uint8_t i = 0; i < count; i++)
    {
        float u = local_path[i].x_mm;
        float v = clockwise ? -local_path[i].y_mm : local_path[i].y_mm;

        route[i].x_mm = start.x_mm + (u * c) - (v * s);
        route[i].y_mm = start.y_mm + (u * s) + (v * c);
    }

    WheelControl_Enable();

    if (Nav_Start(route, count, mode))
    {
        status = Wait_For_Done(PATH_BASE_TIMEOUT + (uint32_t)(1.5f * path_length_mm));
    }
    else
    {
        status = MOTION_BAD_ARGUMENT;
    }

    Finish_Move();
    return status;
}

static uint8_t Is_In_Range(float value, float low, float high)
{
    return (isfinite(value) && (value >= low) && (value <= high)) ? 1 : 0;
}

static uint8_t Is_Valid_Angle(float degrees)
{
    return (isfinite(degrees) && (fabsf(degrees) <= MOTION_MAX_TURN_DEG)) ? 1 : 0;
}

void Motion_Init(volatile uint32_t *cycle_counter)
{
    Cycles = cycle_counter;

    // Bump switch pins: inputs with pull-ups
    P4->SEL0 &= ~BUMP_SWITCH_MASK;
    P4->SEL1 &= ~BUMP_SWITCH_MASK;
    P4->DIR  &= ~BUMP_SWITCH_MASK;
    P4->REN  |=  BUMP_SWITCH_MASK;
    P4->OUT  |=  BUMP_SWITCH_MASK;
}

Motion_Status Motion_Turn(float degrees)
{
    if (Cycles == 0)
    {
        return MOTION_NOT_READY;
    }
    if (!Is_Valid_Angle(degrees))
    {
        return MOTION_BAD_ARGUMENT;
    }
    if (fabsf(degrees) < 0.5f)
    {
        return MOTION_OK;
    }

    WheelControl_Enable();
    Motion_Status status = Turn_By(degrees);
    Finish_Move();
    return status;
}

Motion_Status Motion_Turn_And_Drive(float degrees, float distance_mm)
{
    if (Cycles == 0)
    {
        return MOTION_NOT_READY;
    }
    if (!Is_Valid_Angle(degrees) ||
        !isfinite(distance_mm) ||
        (distance_mm <= 0.0f) ||
        (distance_mm > MOTION_MAX_DISTANCE_MM))
    {
        return MOTION_BAD_ARGUMENT;
    }

    WheelControl_Enable();

    Motion_Status status = MOTION_OK;

    if (fabsf(degrees) >= 0.5f)
    {
        status = Turn_By(degrees);
    }

    if (status == MOTION_OK)
    {
        // Aim straight ahead along the heading the turn really ended on
        Pose pose;
        Waypoint goal;

        Odometry_Get_Pose(&pose);
        goal.x_mm = pose.x_mm + (distance_mm * cosf(pose.theta_rad));
        goal.y_mm = pose.y_mm + (distance_mm * sinf(pose.theta_rad));

        if (Nav_Start(&goal, 1, NAV_TURN_THEN_DRIVE))
        {
            status = Wait_For_Done(DRIVE_BASE_TIMEOUT + (uint32_t)(1.5f * distance_mm));
        }
        else
        {
            status = MOTION_BAD_ARGUMENT;
        }
    }

    Finish_Move();
    return status;
}

Motion_Status Motion_Square(float side_mm, uint8_t clockwise)
{
    if (!Is_In_Range(side_mm, MOTION_MIN_SIDE_MM, MOTION_MAX_SIDE_MM))
    {
        return MOTION_BAD_ARGUMENT;
    }

    const Waypoint square[4] =
    {
        { side_mm, 0.0f },
        { side_mm, side_mm },
        { 0.0f,    side_mm },
        { 0.0f,    0.0f }
    };

    return Run_Local_Path(square, 4, NAV_TURN_THEN_DRIVE, 4.0f * side_mm, clockwise);
}

Motion_Status Motion_Triangle(float side_mm, uint8_t clockwise)
{
    if (!Is_In_Range(side_mm, MOTION_MIN_SIDE_MM, MOTION_MAX_SIDE_MM))
    {
        return MOTION_BAD_ARGUMENT;
    }

    // Apex at (side/2, side * sin(60 degrees)); each corner is a 120 degree turn
    const Waypoint triangle[3] =
    {
        { side_mm,        0.0f },
        { 0.5f * side_mm, 0.8660254f * side_mm },
        { 0.0f,           0.0f }
    };

    return Run_Local_Path(triangle, 3, NAV_TURN_THEN_DRIVE, 3.0f * side_mm, clockwise);
}

Motion_Status Motion_Circle(float radius_mm, uint8_t clockwise)
{
    Waypoint circle[CIRCLE_SEGMENTS];

    if (!Is_In_Range(radius_mm, MOTION_MIN_RADIUS_MM, MOTION_MAX_RADIUS_MM))
    {
        return MOTION_BAD_ARGUMENT;
    }

    // Centre at (0, radius) in the start frame, so the circle is tangent to the
    // heading at the start. Vertex k is at angle phi around the centre.
    for (uint8_t k = 1; k <= CIRCLE_SEGMENTS; k++)
    {
        float phi = 2.0f * PI_F * (float)k / (float)CIRCLE_SEGMENTS;

        circle[k - 1].x_mm = radius_mm * sinf(phi);
        circle[k - 1].y_mm = radius_mm * (1.0f - cosf(phi));
    }

    // The last vertex is the start point: set it exactly
    circle[CIRCLE_SEGMENTS - 1].x_mm = 0.0f;
    circle[CIRCLE_SEGMENTS - 1].y_mm = 0.0f;

    return Run_Local_Path(circle, CIRCLE_SEGMENTS, NAV_CONTINUOUS, 2.0f * PI_F * radius_mm, clockwise);
}

const char *Motion_Status_Text(Motion_Status status)
{
    switch (status)
    {
        case MOTION_OK:           return "OK";
        case MOTION_BAD_ARGUMENT: return "BAD ARGUMENT";
        case MOTION_NOT_READY:    return "NOT READY (call Motion_Init)";
        case MOTION_BUMP:         return "STOPPED BY BUMP SWITCH";
        case MOTION_NO_MOTION:    return "NO MOTION DETECTED";
        case MOTION_TIMEOUT:      return "TIMED OUT";
        default:                  return "UNKNOWN";
    }
}
