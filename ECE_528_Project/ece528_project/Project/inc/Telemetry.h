/**
 * @file Telemetry.h
 * @brief Single-producer / single-consumer ring buffer for control-loop samples.
 *
 * The control ISR pushes samples; the main loop pops and prints them, so no
 * UART call ever runs inside the ISR. If the buffer fills, new samples are
 * dropped and counted (Telemetry_Dropped).
 *
 * @author John Lacebal
 */

#ifndef INC_TELEMETRY_H_
#define INC_TELEMETRY_H_

#include <stdint.h>

#define TELEMETRY_SIZE      64u         // must be a power of two

typedef struct
{
    uint32_t cycle;
    float    ref_left, ref_right;       // mm/s
    float    meas_left, meas_right;     // mm/s
    int16_t  duty_left, duty_right;     // PWM counts
    float    x_mm, y_mm, theta_rad;
} Telemetry_Sample;

void     Telemetry_Clear(void);
int      Telemetry_Push(const Telemetry_Sample *sample);   // ISR side; 0 if dropped
int      Telemetry_Pop(Telemetry_Sample *sample);          // main side; 0 if empty
uint32_t Telemetry_Dropped(void);

#endif /* INC_TELEMETRY_H_ */
