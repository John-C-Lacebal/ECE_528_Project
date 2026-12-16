/**
 * @file Odometry.h
 * @brief Differential-drive dead-reckoning (midpoint integration).
 *
 * Frame: x forward and y to the left at the start pose, theta = 0 along +x,
 * counter-clockwise positive.
 * Units: millimeters and radians.
 *
 * Update once per control cycle from the control ISR. Read the pose from
 * anywhere with Odometry_Get_Pose().
 *
 * @author John Lacebal
 */

#ifndef INC_ODOMETRY_H_
#define INC_ODOMETRY_H_

#include <stdint.h>

typedef struct
{
    float x_mm;
    float y_mm;
    float theta_rad;    // wrapped to [-pi, pi]
} Pose;

/**
 *  @brief Set the pose to (0, 0, 0).
 *
 *  @param none
 *
 *  @return none
 */
void Odometry_Reset(void);

/**
 *  @brief Set the pose to a known value (for example a taped start pose).
 *
 *  @param x_mm       How far the robot has moved along the x axis, in millimeters. The x axis points in the
 *                    direction the robot was facing at start, so driving straight forward increases x.
 *
 *  @param y_mm       The robot's sideways position, in millimeters. Positive y is to the robot's left as it
 *                    faced at start.
 *
 *  @param theta_rad  Heading in radians, measured from the +x axis. 0 means still facing the start
 *                    direction, positive is counter-clockwise (left turn), and π/2  means facing 90°
 *                    left. Range limited to (-pi,+pi)
 *
 *  @return none
 */
void Odometry_Set_Pose(float x_mm, float y_mm, float theta_rad);

/**
 * @brief Integrate one control cycle.
 *
 * @param delta_left_ticks   Left tick change since the previous call (signed)
 *
 * @param delta_right_ticks  Right tick change since the previous call (signed)
 *
 * @return none
 */
void Odometry_Update(int32_t delta_left_ticks, int32_t delta_right_ticks);

/**
 *  @brief Copy out a consistent snapshot of the pose (safe against the ISR).
 *
 *  @param pose  Contains x_mm, y_mm, and delta_rad
 *
 *  @return none
*/
void Odometry_Get_Pose(Pose *pose);

#endif /* INC_ODOMETRY_H_ */
