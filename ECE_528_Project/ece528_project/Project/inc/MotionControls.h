/**
 * @file Motion_Commands.h
 * @brief Blocking motion commands built on the navigator: turn, turn then drive,
 *        square, triangle and circle.
 *
 *   Motion_Turn(90.0f);                     // turn 90 degrees left, in place
 *   Motion_Turn(-45.0f);                    // turn 45 degrees right
 *   Motion_Turn_And_Drive(90.0f, 500.0f);   // turn 90 degrees left, then drive 500 mm straight
 *   Motion_Square(600.0f, MOTION_COUNTER_CLOCKWISE);   // 600 mm square, back to the start
 *   Motion_Triangle(600.0f, MOTION_CLOCKWISE);         // equilateral triangle, 600 mm sides
 *   Motion_Circle(300.0f, MOTION_COUNTER_CLOCKWISE);   // circle of radius 300 mm
 *
 * Each function returns only when the move has finished, been stopped, or
 * failed, and the motors are released before it returns. Nothing is printed
 * while the robot moves, so the USB cable does not drag on it.
 *
 * Needs the 100 Hz control ISR running Odometry_Update(), Nav_Update() and
 * WheelControl_Update() (as in main_paths.c), and the Navigation module that
 * has Nav_Turn_Relative().
 *
 * The square, triangle and circle start from wherever the robot is, in the
 * direction it faces, and end back at that start position (the heading at the
 * end differs). The square and triangle stop and turn at each corner. The
 * circle runs continuously: it is a 16-sided polygon whose corners lie on the
 * circle, and the robot cuts each corner by up to 40 mm, so the real path runs
 * slightly inside the ideal circle. Counter-clockwise puts the centre of the
 * circle to the robot's left.
 *
 * Angles: degrees, positive = left (counter-clockwise), as in the odometry
 * frame. Distances: millimeters, forward only. To go backward, turn 180 first.
 *
 * Safety: any bump switch stops the move (MOTION_BUMP). A move that makes no
 * progress for 3 s is aborted (MOTION_NO_MOTION), so a blocked robot is never
 * left pushing against the stall. A move that takes too long is aborted too.
 *
 * @author John Lacebal
 */

#ifndef INC_MOTION_COMMANDS_H_
#define INC_MOTION_COMMANDS_H_

#include <stdint.h>

#define MOTION_MAX_TURN_DEG         720.0f      // two full turns
#define MOTION_MAX_DISTANCE_MM      5000.0f
#define MOTION_MIN_SIDE_MM          150.0f      // square and triangle
#define MOTION_MAX_SIDE_MM          3000.0f
#define MOTION_MIN_RADIUS_MM        200.0f      // circle (smaller cuts the corners too much)
#define MOTION_MAX_RADIUS_MM        1500.0f

#define MOTION_COUNTER_CLOCKWISE    0           // left turns
#define MOTION_CLOCKWISE            1           // right turns

typedef enum
{
    MOTION_OK = 0,              // finished normally
    MOTION_BAD_ARGUMENT,        // angle or distance out of range, or not a number
    MOTION_NOT_READY,           // Motion_Init() was not called
    MOTION_BUMP,                // a bump switch was pressed
    MOTION_NO_MOTION,           // no movement for 3 s: wheels blocked or encoders dead
    MOTION_TIMEOUT              // took too long
} Motion_Status;

/**
 * @brief Set up the module. Call once, after the control ISR is running.
 * @param cycle_counter  address of the 100 Hz control-cycle counter that the
 *                       control ISR increments (for example &Cycle_Count)
 * @note Also configures the bump switch pins P4.0, 2, 3, 5, 6, 7 as inputs
 *       with pull-ups, which is safe to repeat if main already did it.
 */
void Motion_Init(volatile uint32_t *cycle_counter);

/**
 * @brief Turn in place by the given angle.
 * @param degrees  positive = left, negative = right, |degrees| <= 720.
 *                 Angles above 90 degrees are done in 90-degree steps, each
 *                 measured with odometry, so errors do not add up per step.
 *                 Angles smaller than 0.5 degrees do nothing.
 * @return MOTION_OK or the reason the move stopped
 */
Motion_Status Motion_Turn(float degrees);

/**
 * @brief Turn in place by the given angle, then drive straight forward.
 * @param degrees      turn angle as in Motion_Turn(); 0 drives without turning
 * @param distance_mm  distance to drive after the turn, 0 < distance <= 5000
 * @return MOTION_OK or the reason the move stopped
 */
Motion_Status Motion_Turn_And_Drive(float degrees, float distance_mm);

/**
 * @brief Drive a square and return to the start position.
 * @param side_mm    side length, MOTION_MIN_SIDE_MM to MOTION_MAX_SIDE_MM
 * @param clockwise  MOTION_COUNTER_CLOCKWISE (0) or MOTION_CLOCKWISE (1)
 * @note Needs side_mm clear floor ahead and to the side (left for counter-clockwise).
 */
Motion_Status Motion_Square(float side_mm, uint8_t clockwise);

/**
 * @brief Drive an equilateral triangle and return to the start position.
 *        The first side runs straight ahead; each corner is a 120 degree turn.
 * @param side_mm    side length, MOTION_MIN_SIDE_MM to MOTION_MAX_SIDE_MM
 * @param clockwise  MOTION_COUNTER_CLOCKWISE (0) or MOTION_CLOCKWISE (1)
 */
Motion_Status Motion_Triangle(float side_mm, uint8_t clockwise);

/**
 * @brief Drive a circle starting tangent to the current heading and return to the start.
 * @param radius_mm  circle radius, MOTION_MIN_RADIUS_MM to MOTION_MAX_RADIUS_MM
 * @param clockwise  MOTION_COUNTER_CLOCKWISE (0) or MOTION_CLOCKWISE (1)
 * @note Needs a clear 2 x radius square beside the robot (on its left for counter-clockwise).
 */
Motion_Status Motion_Circle(float radius_mm, uint8_t clockwise);

/** @brief Short text for a status, for printing. */
const char *Motion_Status_Text(Motion_Status status);

#endif /* INC_MOTION_COMMANDS_H_ */
