/**
 * @file Navigation.h
 * @brief Waypoint navigation on top of odometry and the wheel controller.
 *
 * Two modes:
 *   NAV_TURN_THEN_DRIVE (Version A): turn in place to face the waypoint, then
 *       drive to it while correcting heading. Easy to debug; use for the square.
 *   NAV_CONTINUOUS (Version B): no turn-in-place phase. Speed is reduced when
 *       the heading error is large, so the robot sweeps through curves.
 *       Intermediate waypoints are captured within NAV_PASS_RADIUS_MM.
 *
 * Call Nav_Update() once per control cycle from the control ISR, after
 * Odometry_Update() and before WheelControl_Update(). Everything else is
 * called from the main loop.
 *
 * Units: mm, rad, mm/s, rad/s. Frame: the odometry frame (x forward at start,
 * y left, theta counter-clockwise).
 *
 * @author John Lacebal
 */

#ifndef INC_NAVIGATION_H_
#define INC_NAVIGATION_H_

#include <stdint.h>
#include "../inc/Odometry.h"

#define NAV_MAX_WAYPOINTS       16

// ---------------------------------------------------------------------------
// Tunable parameters (starting values)
// ---------------------------------------------------------------------------
#define NAV_V_MAX               200.0f  // mm/s cruise speed
#define NAV_V_MIN               40.0f   // mm/s floor near the goal (wheels barely move below this)
#define NAV_KP_RHO              1.5f    // 1/s: v = KP_RHO * distance. Decel = KP_RHO * v (300 mm/s^2 at 200)
#define NAV_KP_ALPHA            2.0f    // 1/s: omega = KP_ALPHA * heading error
#define NAV_OMEGA_MAX           2.0f    // rad/s (wheel speed = omega * 70 mm)
#define NAV_OMEGA_MIN           0.30f   // rad/s floor while turning in place
#define NAV_TURN_TOL_RAD        0.035f  // about 2 degrees
#define NAV_TURN_SETTLE_CYCLES  5       // cycles inside tolerance before driving
#define NAV_DIST_TOL_MM         10.0f   // arrival radius for the final waypoint
#define NAV_PASS_RADIUS_MM      40.0f   // arrival radius for intermediate waypoints (continuous mode)
#define NAV_ALPHA_SLOW_RAD      0.5f    // forward speed reaches zero at this heading error

typedef struct
{
    float x_mm;
    float y_mm;
} Waypoint;

typedef enum
{
    NAV_TURN_THEN_DRIVE = 0,
    NAV_CONTINUOUS      = 1
} Nav_Mode;

/**
 *  @brief  Reset the navigator to idle.
 *
 *  @param  none
 *
 *  @return none
 */
void Nav_Init(void);

/**
 * @brief  Start driving through a list of waypoints (copied internally).
 *
 * @param  *waypoints pointer to the first element of an array of waypoints. Each waypoint is a struct with two
 *         floats, x_mm and y_mm, giving a goal position in millimeters in the odometry frame. The robot goes to
 *         each of them in array order.
 *
 * @param  count Number of waypoints in the array
 *
 * @param  mode  Driving style:
 *               NAV_TURN_THEN_DRIVE (Version A): At each waypoint, the robot stops, turns in place to face
 *               the next one, then drives to it while steering.
 *               NAV_CONTINUOUS (Version B): no turn-in-place phase. Forward speed drops when the heading error
 *               is large, and intermediate waypoints count as reached within 40 mm, so the robot sweeps through
 *               curves.
 *
 * @return uint8_t  1 if started, 0 if count is 0 or above NAV_MAX_WAYPOINTS
 *
 * @note The caller must have enabled WheelControl and reset or set the pose.
 */
uint8_t Nav_Start(const Waypoint *waypoints, uint8_t count, Nav_Mode mode);

/**
 *  @brief  Stop movement and terminate current navigation.
 *
 *  @param  none
 *
 *  @return none
 */
void Nav_Abort(void);

/** @brief  Determine if navigation is done
 *
 *  @param  none
 *
 *  @return 1 if the last waypoint has been reached.
 */
uint8_t Nav_Is_Done(void);

/**
 * @brief  Index of the waypoint currently being pursued.
 *
 * @param  none
 *
 * @return Index number
 */
uint8_t Nav_Get_Index(void);

/**
 *  @brief  Returns a number indicating the movement state of the robot
 *
 *  @param  none
 *
 *  @return Current state: 0 = idle, 1 = turning, 2 = driving, 3 = done, 4 = turning in place (no waypoint).
 */
uint8_t Nav_Get_State(void);

/**
 * @brief Turn in place by a relative angle, then report done (Nav_Is_Done()).
 *
 * @param delta_rad  positive = left (counter-clockwise); keep |delta| <= pi,
 *                   since the shorter way round is always taken
 *
 * @return 1 if started
 */
uint8_t Nav_Turn_Relative(float delta_rad);

/**
 *  @brief  Copies out the robot's odometry pose at the moment it reached waypoint number i
 *
 *  @param  i    Waypoint index
 *
 *  @param  pose Contains x_mm, y_mm, and theta_rad
 *
 *  @return none
 */
void Nav_Get_Arrival_Pose(uint8_t i, Pose *pose);

/**
 *  @brief  One navigation step.
 *
 *  @note   Call from the 100 Hz control ISR only.
 *
 *  @param  none
 *
 *  @return none
 */
void Nav_Update(void);

#endif /* INC_NAVIGATION_H_ */
