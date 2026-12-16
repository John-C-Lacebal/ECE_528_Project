/**
 * @file Odometry.c
 * @brief Midpoint dead-reckoning odometry.
 *
 *   dL, dR = wheel distances from tick deltas
 *   dS     = (dR + dL) / 2
 *   dTheta = (dR - dL) / b
 *   x     += dS * cos(theta + dTheta/2)
 *   y     += dS * sin(theta + dTheta/2)
 *   theta += dTheta   (wrapped to [-pi, pi])
 *
 * @author John Lacebal
 */

#include <math.h>
#include "../inc/Odometry.h"
#include "../inc/Robot_Config.h"

static Pose Current_Pose = {0.0f, 0.0f, 0.0f};

// Sequence counter: odd while the ISR is writing the pose. The reader retries
// if it sees an odd value or a change, so it never returns a half-updated pose.
static volatile uint32_t Pose_Sequence = 0;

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

void Odometry_Set_Pose(float x_mm, float y_mm, float theta_rad)
{
    Pose_Sequence++;
    Current_Pose.x_mm = x_mm;
    Current_Pose.y_mm = y_mm;
    Current_Pose.theta_rad = Wrap_Angle(theta_rad);
    Pose_Sequence++;
}

void Odometry_Reset(void)
{
    Odometry_Set_Pose(0.0f, 0.0f, 0.0f);
}

void Odometry_Update(int32_t delta_left_ticks, int32_t delta_right_ticks)
{
    float d_left  = (float)delta_left_ticks  * MM_PER_TICK;
    float d_right = (float)delta_right_ticks * MM_PER_TICK;

    float d_s     = (d_right + d_left) * 0.5f;
    float d_theta = (d_right - d_left) / WHEEL_BASE_MM;

    float heading_mid = Current_Pose.theta_rad + 0.5f * d_theta;

    Pose_Sequence++;
    Current_Pose.x_mm += d_s * cosf(heading_mid);
    Current_Pose.y_mm += d_s * sinf(heading_mid);
    Current_Pose.theta_rad = Wrap_Angle(Current_Pose.theta_rad + d_theta);
    Pose_Sequence++;
}

void Odometry_Get_Pose(Pose *pose)
{
    uint32_t before;
    uint32_t after;

    do
    {
        before = Pose_Sequence;
        *pose = Current_Pose;
        after = Pose_Sequence;
    }
    while ((before & 1u) || (before != after));
}
