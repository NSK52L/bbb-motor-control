#ifndef CONTROL_C_LIB_H
#define CONTROL_C_LIB_H

#include <stdint.h>

/* Controller gains */
extern int64_t KP;
extern int64_t KI;
extern int64_t KD;

/* Calibration */
int inter_lin(int x);

/*
 * PID returns a SIGNED PWM correction, not an absolute PWM value.
 * Application: pwm_command = pwm_reference
 *                            + pid_update(pwm_reference,
 *                                         measured_pwm_equivalent,
 *                                         dt_ns);
 */
int64_t pid_update(int64_t desired,
                   int64_t actual,
                   int64_t dt_ns);

int64_t smc_update(int64_t desired,
                   int64_t actual,
                   int64_t dt_ns);

int64_t robust_pid_update(int64_t desired,
                          int64_t actual,
                          int64_t dt_ns);

/* Motor PWM */
int setMotorSpeed(int pwmDutyCycle,
                  int pwmMin,
                  int pwmMax);

#endif
