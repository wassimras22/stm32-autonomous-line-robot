#ifndef ROBOT_HW_H
#define ROBOT_HW_H

#include <stdint.h>
#include <stdbool.h>

// Radar servo (PC6 = TIM3_CH1) pulse widths in microseconds
// Verify directions during testing and swap LEFT/RIGHT if your servo horn is inverted
#define RADAR_CENTER_US  1400U
#define RADAR_LEFT_US    2000U   // ~45-55 deg left of center
#define RADAR_RIGHT_US   1000U   // ~45-55 deg right of center

// Hardware Init
void HW_Init(void);

// Microsecond timer (TIM2 @ 1 MHz)
void Delay_Us(uint32_t us);

// IR Sensors (ADC3: IR1=PA3/Ch3, IR2=PC0/Ch10, IR3=PC3/Ch13, IR4=PF3/Ch9, IR5=PF5/Ch15)
// Index order: [0]=IR1 (far right), [1]=IR2, [2]=IR3 (mid), [3]=IR4, [4]=IR5 (far left)
void IR_ReadAll(uint16_t raw_out[5]);
void IR_ShowOnLEDs(const bool seen[5]);

// Shield LEDs (PD0..PD7) and Nucleo onboard LEDs (PB0, PB7, PB14)
void LEDs_SetShieldMask(uint8_t mask);
void LEDs_SetNucleo(bool green, bool blue, bool red);

// Radar Servo (PC6 = TIM3_CH1)
void Radar_SetUs(uint16_t us);

// Ultrasonic Sensor (PE3 = TRIG, PG1 = ECHO)
// Returns distance in cm (400 = open / no echo within range)
uint16_t Ultrasonic_ReadCm(void);
uint16_t Ultrasonic_ReadMedianCm(void);

// Buttons (Active-LOW: return true while pressed)
bool Btn_UpPressed(void);      // PF7 - Start full competition run
bool Btn_CenterPressed(void);  // PF8 - Emergency stop / reset anytime
bool Btn_DownPressed(void);    // PE5 - Shortcut: test Stage 2+3 from the end T-bar

// Wheel Drive Helper (wraps servo.c with mirroring & clamping)
// Positive = forward, negative = reverse, 0 = stop (range: -220 to +220)
void Drive_Wheels(int16_t left_spd, int16_t right_spd);

#endif // ROBOT_HW_H