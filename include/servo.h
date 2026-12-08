// ****************************************************************
// * servo.h - continuous-rotation servo PWM output (TIM4) and
// *           servo feedback input capture (TIM1)
// ****************************************************************
#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

void Servo_Init(void);                  // TIM4 PWM on PD12 (left) and PD14 (right), starts at 1500 us (stopped)
void Servo_SetLeftUs(uint16_t us);      // left  servo pulse width in microseconds (1280..1720)
void Servo_SetRightUs(uint16_t us);     // right servo pulse width in microseconds (1280..1720)
void Feedback_Init(void);               // TIM1 input capture on PE13 (left) and PE9 (right) + capture interrupt

#endif