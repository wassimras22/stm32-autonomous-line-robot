// ****************************************************************
// * servo.c - Parallax Feedback 360 servo helper
// *
// * OUTPUT (TIM4, PWM):
// *   TIM4 is on APB1: timer clock = 45 MHz x 2 = 90 MHz.
// *   PSC = 89  -> 1 MHz -> 1 count = 1 us.   ARR = 19999 -> 20 ms period (50 Hz).
// *   So CCR (compare value) = the pulse width in microseconds.
// *   1500 us = stop, 1280 us / 1720 us = full speed either way.
// *   Left servo  : PD12 = TIM4_CH1 (AF2)      Right servo : PD14 = TIM4_CH3 (AF2)
// *
// * INPUT CAPTURE (TIM1):
// *   Each servo sends back a ~910 Hz PWM signal whose duty cycle is its shaft angle.
// *   TIM1 is on APB2: timer clock = 90 MHz x 2 = 180 MHz.  PSC = 179 -> 1 MHz (1 count = 1 us),
// *   ARR = 0xFFFF (free running, wraps every 65.5 ms).
// *   Each feedback pin feeds TWO channels of the same timer input:
// *       Right servo PE9  = TIM1_CH1 : CH1 captures the RISING edge,  CH2 (same pin, indirect) the FALLING edge
// *       Left  servo PE13 = TIM1_CH3 : CH3 captures the RISING edge,  CH4 (same pin, indirect) the FALLING edge
// *   High time = falling - rising, cycle time = rising - previous rising.
// *   The capture interrupt itself (TIM1_CC_IRQHandler) lives in the main file.
// ****************************************************************
#include "stm32f4xx.h"
#include "servo.h"

void Servo_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;

    // PD12 (TIM4_CH1) and PD14 (TIM4_CH3) -> alternate function 2
    GPIOD->MODER &= ~((0x3U << (12U * 2U)) | (0x3U << (14U * 2U)));
    GPIOD->MODER |=  ((0x2U << (12U * 2U)) | (0x2U << (14U * 2U)));
    GPIOD->AFR[1] &= ~((0xFU << ((12U - 8U) * 4U)) | (0xFU << ((14U - 8U) * 4U)));
    GPIOD->AFR[1] |=  ((2U   << ((12U - 8U) * 4U)) | (2U   << ((14U - 8U) * 4U)));

    TIM4->PSC  = 89U;                // 90 MHz / 90 = 1 MHz
    TIM4->ARR  = 19999U;             // 20 ms period
    TIM4->CCR1 = 1500U;              // left  servo: stopped
    TIM4->CCR3 = 1500U;              // right servo: stopped
    TIM4->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;   // CH1: PWM mode 1, preload
    TIM4->CCMR2 = (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE;   // CH3: PWM mode 1, preload
    TIM4->CCER  = TIM_CCER_CC1E | TIM_CCER_CC3E;                  // enable both output pins
    TIM4->CR1   = TIM_CR1_ARPE;
    TIM4->EGR   = TIM_EGR_UG;
    TIM4->CR1  |= TIM_CR1_CEN;
}

void Servo_SetLeftUs(uint16_t us)  { TIM4->CCR1 = us; }
void Servo_SetRightUs(uint16_t us) { TIM4->CCR3 = us; }

void Feedback_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;

    // PE9 (TIM1_CH1) and PE13 (TIM1_CH3) -> alternate function 1
    GPIOE->MODER &= ~((0x3U << (9U * 2U)) | (0x3U << (13U * 2U)));
    GPIOE->MODER |=  ((0x2U << (9U * 2U)) | (0x2U << (13U * 2U)));
    GPIOE->AFR[1] &= ~((0xFU << ((9U - 8U) * 4U)) | (0xFU << ((13U - 8U) * 4U)));
    GPIOE->AFR[1] |=  ((1U   << ((9U - 8U) * 4U)) | (1U   << ((13U - 8U) * 4U)));

    TIM1->PSC = 179U;                // 180 MHz / 180 = 1 MHz (1 count = 1 us)
    TIM1->ARR = 0xFFFFU;             // free-running 16-bit counter

    // CH1 / CH2 both look at input TI1 (PE9): CC1S = 01 (direct), CC2S = 10 (indirect, same pin)
    TIM1->CCMR1 = (1U << 0) | (2U << 8);
    // CH3 / CH4 both look at input TI3 (PE13): CC3S = 01 (direct), CC4S = 10 (indirect, same pin)
    TIM1->CCMR2 = (1U << 0) | (2U << 8);

    // CH1, CH3 = rising edge (CCxP = 0).  CH2, CH4 = falling edge (CCxP = 1).  All four enabled.
    TIM1->CCER = TIM_CCER_CC1E |
                 TIM_CCER_CC2E | TIM_CCER_CC2P |
                 TIM_CCER_CC3E |
                 TIM_CCER_CC4E | TIM_CCER_CC4P;

    TIM1->DIER = TIM_DIER_CC1IE | TIM_DIER_CC2IE | TIM_DIER_CC3IE | TIM_DIER_CC4IE;
    TIM1->EGR  = TIM_EGR_UG;
    TIM1->SR   = 0;
    TIM1->CR1 |= TIM_CR1_CEN;

    NVIC_SetPriority(TIM1_CC_IRQn, 0);           // most urgent: edge times must be accurate
    NVIC_EnableIRQ(TIM1_CC_IRQn);
}