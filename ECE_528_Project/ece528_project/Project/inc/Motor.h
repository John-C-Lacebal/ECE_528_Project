/**
 * @file Motor.h
 * @brief Header file for the Motor driver.
 *
 * This file contains the function definitions for controlling the DC motors using Pulse Width Modulation (PWM).
 * It provides functions for initializing the motor driver, controlling motor movement in various directions,
 * adjusting motor speed with PWM, and stopping the motors.
 *
 * @author Aaron Nanas
 *
 */

#ifndef INC_MOTOR_H_
#define INC_MOTOR_H_

#include <stdint.h>
#include "msp.h"
#include "../inc/CortexM.h"
#include "../inc/Timer_A0_PWM.h"

#define MOTOR_DUTY_MAX   14900

/**
 * @brief Initializes the DC motors.
 *
 * This function configures the necessary GPIO pins and initializes Timer A0 to control the motors.
 * It sets up P5.4 and P5.5 as GPIO output pins to control the direction of the motors
 * and P3.6 and P3.7 as GPIO output pins to enable the motors. Additionally, it initializes Timer A0
 * with the specified period for generating PWM signals to control the motor speed.
 *
 * @param None
 *
 * @return None
 */
void Motor_Init();

/**
 * @brief Moves the motors forward with specified duty cycles.
 *
 * This function configures the motors to move in a forward direction by setting the appropriate GPIO pins.
 * It also updates the duty cycle for both left and right motors using Timer A0 PWM control to adjust motor speed.
 *
 * @param left_duty_cycle The duty cycle for the left motor (0-99%).
 *
 * @param right_duty_cycle The duty cycle for the right motor (0-99%).
 *
 * @return None
 */
void Motor_Forward(uint16_t left_duty_cycle, uint16_t right_duty_cycle);

/**
 * @brief Move the motors backward with specified duty cycles.
 *
 * This function configures both motors to move backward. It updates the duty cycle for both left
 * and right motors using Timer A0 PWM control to adjust motor speed.
 *
 * @param left_duty_cycle The duty cycle for the left motor (0-99%).
 *
 * @param right_duty_cycle The duty cycle for the right motor (0-99%).
 *
 * @return None
 */
void Motor_Backward(uint16_t left_duty_cycle, uint16_t right_duty_cycle);

/**
 * @brief Move the motors to turn left with specified duty cycles.
 *
 * This function configures the left motor to move backward and the right motor to move forward,
 * effectively making the robot turn left. It updates the duty cycle for both left and right motors
 * using Timer A0 PWM control to adjust motor speed.
 *
 * @param left_duty_cycle The duty cycle for the left motor (0-99%).
 * @param right_duty_cycle The duty cycle for the right motor (0-99%).
 *
 * @return None
 */
void Motor_Left(uint16_t left_duty_cycle, uint16_t right_duty_cycle);

/**
 * @brief Move the motors to turn right with specified duty cycles.
 *
 * This function configures the left motor to move forward and the right motor to move backward,
 * effectively making the robot turn right. It updates the duty cycle for both left and right motors
 * using Timer A0 PWM control to adjust motor speed.
 *
 * @param left_duty_cycle The duty cycle for the left motor (0-99%).
 * @param right_duty_cycle The duty cycle for the right motor (0-99%).
 *
 * @return None
 */
void Motor_Right(uint16_t left_duty_cycle, uint16_t right_duty_cycle);

/**
 * @brief Stop the motors and set the duty cycle to 0%.
 *
 * This function disables both motors, effectively stopping them, and sets the duty cycle for both motors to 0%.
 *
 * @return None
 */
void Motor_Stop();

/**
 * @brief Sets speed and direction of each motor independently of each other.
 *
 * @note Magnitudes above MOTOR_DUTY_MAX (14900) are clamped, because the PWM driver silently ignores any duty
 * at or above 15000, which would leave the motor at its previous speed.
 *
 * @param left_duty Controls speed and direction of left motor. The sign sets direction; positive is forward,
 * negative is backward. The magnitude sets speed, in Timer_A0 counts.
 *
 * @param right_duty Controls speed and direction of right motor. The sign sets direction; positive is forward,
 * negative is backward. The magnitude sets speed, in Timer_A0 counts.
 *
 * @return None
 */
void Motor_SetWheels(int16_t left_duty, int16_t right_duty);

#endif /* INC_MOTOR_H_ */
