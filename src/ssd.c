#include "ssd.h"

// Active-LOW segment mapping for numbers 0-9 (a, b, c, d, e, f, g)
// Bit 0 = Segment A, Bit 1 = Segment B, ..., Bit 6 = Segment G (0 = ON, 1 = OFF)
static const uint8_t digit_map[10] = {
    0b11000000, // 0
    0b11111001, // 1
    0b10100100, // 2
    0b10110000, // 3
    0b10011001, // 4
    0b10010010, // 5
    0b10000010, // 6
    0b11111000, // 7
    0b10000000, // 8
    0b10010000  // 9
};

// Smallest value for which each digit position (0 = left-most) is shown instead of blanked
static const uint16_t blank_threshold[4] = {1000, 100, 10, 1};

// Tracks which digit position is currently active (0 to 3)
static volatile uint8_t current_digit_idx = 0;

void SSD_Init(void) {
    // Enable clocks for GPIO Ports B, E, F, G
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOEEN |
                    RCC_AHB1ENR_GPIOFEN | RCC_AHB1ENR_GPIOGEN;

    // Configure Cathodes (CA1: PE10, CA2: PE7, CA3: PB5, CA4: PB3) as General Output
    GPIOE->MODER &= ~((3U << (10 * 2)) | (3U << (7 * 2)));
    GPIOE->MODER |=  ((1U << (10 * 2)) | (1U << (7 * 2)));

    GPIOB->MODER &= ~((3U << (5 * 2)) | (3U << (3 * 2)));
    GPIOB->MODER |=  ((1U << (5 * 2)) | (1U << (3 * 2)));

    // Configure Segments (A: PG9, B: PF12, C: PF13, D: PG14, E: PE8, F: PF15, G: PB4, DP: PF14) as Output
    GPIOG->MODER &= ~((3U << (9 * 2)) | (3U << (14 * 2)));
    GPIOG->MODER |=  ((1U << (9 * 2)) | (1U << (14 * 2)));

    GPIOF->MODER &= ~((3U << (12 * 2)) | (3U << (13 * 2)) | (3U << (14 * 2)) | (3U << (15 * 2)));
    GPIOF->MODER |=  ((1U << (12 * 2)) | (1U << (13 * 2)) | (1U << (14 * 2)) | (1U << (15 * 2)));

    GPIOE->MODER &= ~(3U << (8 * 2));
    GPIOE->MODER |=  (1U << (8 * 2));

    GPIOB->MODER &= ~(3U << (4 * 2));
    GPIOB->MODER |=  (1U << (4 * 2));

    // Turn off all digits (Common Anode driver transistors off -> PE10, PE7, PB5, PB3 set HIGH)
    GPIOE->BSRR = (1U << 10) | (1U << 7);
    GPIOB->BSRR = (1U << 5)  | (1U << 3);
}

void SSD_UpdateDigitDP(uint16_t value, uint8_t dp) {
    // Step 1: Blackout Phase (Turn off all cathodes to eliminate ghosting)
    GPIOE->BSRR = (1U << 10) | (1U << 7); // CA1, CA2 OFF (HIGH)
    GPIOB->BSRR = (1U << 5)  | (1U << 3); // CA3, CA4 OFF (HIGH)

    // Step 2: Extract individual decimal digits
    uint8_t digits[4];
    digits[0] = (value / 1000) % 10;
    digits[1] = (value / 100)  % 10;
    digits[2] = (value / 10)   % 10;
    digits[3] = value % 10;

    // Step 3: Pick the segment pattern for the active digit.
    // Digits at or after the decimal point are always shown; leading digits before it
    // are blanked when they would just be a leading zero.
    uint8_t idx = current_digit_idx;
    uint8_t always_from = (dp > 3) ? 3 : dp;   // dp = 4 means "no decimal point": ones digit still always shown
    uint8_t segments = 0xFF; // all OFF (active-LOW)
    if (idx >= always_from || value >= blank_threshold[idx]) {
        segments = digit_map[digits[idx]];
    }

    // Step 4: Output segment data to GPIO pins
    // Segment A (PG9)
    if (segments & (1 << 0)) GPIOG->BSRR = (1U << 9); else GPIOG->BSRR = (1U << (9 + 16));
    // Segment B (PF12)
    if (segments & (1 << 1)) GPIOF->BSRR = (1U << 12); else GPIOF->BSRR = (1U << (12 + 16));
    // Segment C (PF13)
    if (segments & (1 << 2)) GPIOF->BSRR = (1U << 13); else GPIOF->BSRR = (1U << (13 + 16));
    // Segment D (PG14)
    if (segments & (1 << 3)) GPIOG->BSRR = (1U << 14); else GPIOG->BSRR = (1U << (14 + 16));
    // Segment E (PE8)
    if (segments & (1 << 4)) GPIOE->BSRR = (1U << 8); else GPIOE->BSRR = (1U << (8 + 16));
    // Segment F (PF15)
    if (segments & (1 << 5)) GPIOF->BSRR = (1U << 15); else GPIOF->BSRR = (1U << (15 + 16));
    // Segment G (PB4)
    if (segments & (1 << 6)) GPIOB->BSRR = (1U << 4); else GPIOB->BSRR = (1U << (4 + 16));

    // Decimal Point (PF14): lit (pin LOW) only on digit 'dp', off (pin HIGH) on the others
    if (idx == dp) GPIOF->BSRR = (1U << (14 + 16));
    else           GPIOF->BSRR = (1U << 14);

    // Step 5: Enable active digit cathode (Pull transistor base LOW)
    switch (idx) {
        case 0: GPIOE->BSRR = (1U << (10 + 16)); break; // CA1 (PE10) LOW
        case 1: GPIOE->BSRR = (1U << (7 + 16));  break; // CA2 (PE7) LOW
        case 2: GPIOB->BSRR = (1U << (5 + 16));  break; // CA3 (PB5) LOW
        case 3: GPIOB->BSRR = (1U << (3 + 16));  break; // CA4 (PB3) LOW
    }

    // Advance to next digit position (cycles 0 -> 1 -> 2 -> 3)
    current_digit_idx = (current_digit_idx + 1) % 4;
}

// Whole number with no decimal point (Project 9: target RPM, 0 shows as "0")
void SSD_UpdateDigitInt(uint16_t value) {
    SSD_UpdateDigitDP(value, 4);
}

// Project 7 behaviour: xxx.x
void SSD_UpdateDigit(uint16_t value) {
    SSD_UpdateDigitDP(value, 2);
}