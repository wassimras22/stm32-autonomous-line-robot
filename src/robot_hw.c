#include "stm32f4xx.h"
#include "robot_hw.h"
#include "servo.h"

// ADC3 channel mapping: IR1 (far right) -> IR5 (far left)
static const uint8_t ir_adc_ch[5] = { 3U, 10U, 13U, 9U, 15U };

void HW_Init(void) {
    // 1. Enable peripheral clocks
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN |
                    RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIODEN |
                    RCC_AHB1ENR_GPIOEEN | RCC_AHB1ENR_GPIOFEN |
                    RCC_AHB1ENR_GPIOGEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC3EN;

    // 2. Shield LEDs: PD0..PD7 as Digital Outputs (leave PD12/PD14 alone for TIM4)
    GPIOD->MODER &= ~0x0000FFFFU;
    GPIOD->MODER |=  0x00005555U;
    GPIOD->BSRR   = (0xFFU << 16); // All 8 shield LEDs OFF

    // 3. Nucleo Onboard LEDs: PB0 (Green), PB7 (Blue), PB14 (Red) as Outputs
    GPIOB->MODER &= ~((3U << (0 * 2)) | (3U << (7 * 2)) | (3U << (14 * 2)));
    GPIOB->MODER |=  ((1U << (0 * 2)) | (1U << (7 * 2)) | (1U << (14 * 2)));
    GPIOB->BSRR   = ((1U << 0) | (1U << 7) | (1U << 14)) << 16;

    // 4. Buttons: PF7 (UP), PF8 (CENTER), PE5 (DOWN) as Inputs with Pull-Ups
    GPIOF->MODER &= ~((3U << (7 * 2)) | (3U << (8 * 2)));
    GPIOF->PUPDR &= ~((3U << (7 * 2)) | (3U << (8 * 2)));
    GPIOF->PUPDR |=  ((1U << (7 * 2)) | (1U << (8 * 2)));

    GPIOE->MODER &= ~(3U << (5 * 2));
    GPIOE->PUPDR &= ~(3U << (5 * 2));
    GPIOE->PUPDR |=  (1U << (5 * 2));

    // 5. IR Sensor Pins as Analog Inputs: PA3, PC0, PC3, PF3, PF5
    GPIOA->MODER |= (3U << (3 * 2));
    GPIOC->MODER |= (3U << (0 * 2)) | (3U << (3 * 2));
    GPIOF->MODER |= (3U << (3 * 2)) | (3U << (5 * 2));

    // 6. Configure ADC3 (APB2 = 90 MHz -> /4 prescaler = 22.5 MHz <= 36 MHz)
    ADC->CCR &= ~ADC_CCR_ADCPRE;
    ADC->CCR |=  ADC_CCR_ADCPRE_0; // Divide by 4

    // Longest sample time (480 cycles = 7) for channels 3, 9, 10, 13, 15
    ADC3->SMPR2 |= (7U << (3 * 3)) | (7U << (9 * 3));
    ADC3->SMPR1 |= (7U << ((10 - 10) * 3)) |
                   (7U << ((13 - 10) * 3)) |
                   (7U << ((15 - 10) * 3));

    ADC3->SQR1 = 0U;            // 1 conversion per sequence
    ADC3->CR2 |= ADC_CR2_ADON;  // Turn ADC3 ON

    // 7. TIM2: 32-bit free-running microsecond counter (APB1 timer = 90 MHz)
    TIM2->PSC = 89U;            // 90 MHz / 90 = 1 MHz (1 count = 1 us)
    TIM2->ARR = 0xFFFFFFFFU;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 = TIM_CR1_CEN;

    // 8. TIM3_CH1 on PC6 (AF2): Radar Pan Servo (50 Hz, 1 us/tick)
    GPIOC->MODER &= ~(3U << (6 * 2));
    GPIOC->MODER |=  (2U << (6 * 2));       // Alternate function
    GPIOC->AFR[0] &= ~(0xFU << (6 * 4));
    GPIOC->AFR[0] |=  (2U   << (6 * 4));    // AF2 = TIM3_CH1

    TIM3->PSC   = 89U;                      // 90 MHz / 90 = 1 MHz
    TIM3->ARR   = 19999U;                   // 20 ms period (50 Hz)
    TIM3->CCR1  = RADAR_CENTER_US;          // Start centered
    TIM3->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM3->CCER  = TIM_CCER_CC1E;
    TIM3->CR1   = TIM_CR1_ARPE;
    TIM3->EGR   = TIM_EGR_UG;
    TIM3->CR1  |= TIM_CR1_CEN;

    // 9. Ultrasonic Pins: PE3 (TRIG = Output), PG1 (ECHO = Input with Pull-Down)
    GPIOE->MODER &= ~(3U << (3 * 2));
    GPIOE->MODER |=  (1U << (3 * 2));
    GPIOE->BSRR   = (1U << (3 + 16));       // TRIG LOW

    GPIOG->MODER &= ~(3U << (1 * 2));       // Input
    GPIOG->PUPDR &= ~(3U << (1 * 2));
    GPIOG->PUPDR |=  (2U << (1 * 2));       // Pull-down so floating pin never hangs
}

void Delay_Us(uint32_t us) {
    uint32_t start = TIM2->CNT;
    while ((TIM2->CNT - start) < us) {
        __NOP();
    }
}

static uint16_t ADC3_ReadChannel(uint8_t ch) {
    ADC3->SQR3 = ch;
    ADC3->CR2 |= ADC_CR2_SWSTART;
    while (!(ADC3->SR & ADC_SR_EOC)) {
        __NOP();
    }
    return (uint16_t)ADC3->DR;
}

void IR_ReadAll(uint16_t raw_out[5]) {
    for (int i = 0; i < 5; i++) {
        raw_out[i] = ADC3_ReadChannel(ir_adc_ch[i]);
    }
}

// Matches your Wiring Table (Option A):
// IR1 -> LED1 (PD0), IR2 -> LED2 (PD1), IR3 -> LED4&5 (PD3,PD4),
// IR4 -> LED7 (PD6), IR5 -> LED8 (PD7)
void IR_ShowOnLEDs(const bool seen[5]) {
    uint8_t mask = 0;
    if (seen[0]) mask |= (1U << 0);             // IR1 (far right) -> LED1 (PD0)
    if (seen[1]) mask |= (1U << 1);             // IR2 (inner right) -> LED2 (PD1)
    if (seen[2]) mask |= (1U << 3) | (1U << 4); // IR3 (middle) -> LED4 & LED5 (PD3, PD4)
    if (seen[3]) mask |= (1U << 6);             // IR4 (inner left) -> LED7 (PD6)
    if (seen[4]) mask |= (1U << 7);             // IR5 (far left) -> LED8 (PD7)
    LEDs_SetShieldMask(mask);
}

void LEDs_SetShieldMask(uint8_t mask) {
    // Only modify PD0..PD7 via BSRR so PD12/PD14 (wheel PWM) are untouched
    uint32_t set_bits   = mask;
    uint32_t reset_bits = ((uint32_t)(~mask) & 0xFFU) << 16;
    GPIOD->BSRR = set_bits | reset_bits;
}

void LEDs_SetNucleo(bool green, bool blue, bool red) {
    uint32_t bsrr = 0;
    bsrr |= green ? (1U << 0)  : (1U << (0 + 16));
    bsrr |= blue  ? (1U << 7)  : (1U << (7 + 16));
    bsrr |= red   ? (1U << 14) : (1U << (14 + 16));
    GPIOB->BSRR = bsrr;
}

void Radar_SetUs(uint16_t us) {
    if (us < 500U)  us = 500U;
    if (us > 2500U) us = 2500U;
    TIM3->CCR1 = us;
}

uint16_t Ultrasonic_ReadCm(void) {
    // Send 10 us trigger pulse on PE3
    GPIOE->BSRR = (1U << (3 + 16));
    Delay_Us(2);
    GPIOE->BSRR = (1U << 3);
    Delay_Us(10);
    GPIOE->BSRR = (1U << (3 + 16));

    // Wait for ECHO (PG1) to go HIGH (timeout 25 ms)
    uint32_t wait_start = TIM2->CNT;
    while ((GPIOG->IDR & (1U << 1)) == 0U) {
        if ((TIM2->CNT - wait_start) > 25000U) {
            return 400U; // No echo -> open space
        }
    }

    // Measure HIGH pulse width (timeout 25 ms ~= 4.3 m)
    uint32_t echo_start = TIM2->CNT;
    while ((GPIOG->IDR & (1U << 1)) != 0U) {
        if ((TIM2->CNT - echo_start) > 25000U) {
            return 400U;
        }
    }
    uint32_t pulse_us = TIM2->CNT - echo_start;

    return (uint16_t)(pulse_us / 58U);
}

// Takes 3 readings spaced 30 ms apart and returns the median to reject glitch echoes
uint16_t Ultrasonic_ReadMedianCm(void) {
    uint16_t r[3];
    for (int i = 0; i < 3; i++) {
        r[i] = Ultrasonic_ReadCm();
        Delay_Us(30000U); // 30 ms between pings so hallway echoes die out
    }
    // Simple 3-element sort
    if (r[0] > r[1]) { uint16_t t = r[0]; r[0] = r[1]; r[1] = t; }
    if (r[1] > r[2]) { uint16_t t = r[1]; r[1] = r[2]; r[2] = t; }
    if (r[0] > r[1]) { uint16_t t = r[0]; r[0] = r[1]; r[1] = t; }
    return r[1];
}

bool Btn_UpPressed(void)     { return (GPIOF->IDR & (1U << 7)) == 0U; }
bool Btn_CenterPressed(void) { return (GPIOF->IDR & (1U << 8)) == 0U; }
bool Btn_DownPressed(void)   { return (GPIOE->IDR & (1U << 5)) == 0U; }

static int16_t ClampSpeed(int16_t spd) {
    if (spd >  220) return  220;
    if (spd < -220) return -220;
    return spd;
}

void Drive_Wheels(int16_t left_spd, int16_t right_spd) {
    left_spd  = ClampSpeed(left_spd);
    right_spd = ClampSpeed(right_spd);

    // Mirrored continuous-rotation servos:
    // Left forward  > 1500 us | Right forward < 1500 us
    Servo_SetLeftUs((uint16_t)(1500 + left_spd));
    Servo_SetRightUs((uint16_t)(1500 - right_spd));
}