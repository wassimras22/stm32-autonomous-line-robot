#ifndef SSD_H
#define SSD_H

#include "stm32f4xx.h"

// Function Prototypes for Seven-Segment Display Helper
void SSD_Init(void);

// Shows 'value' with the decimal point after digit number 'dp' (0 = left-most digit).
//   dp = 1 -> xx.xx  (Project 8: value 7932 shows "79.32")
//   dp = 2 -> xxx.x  (Project 7: value 4400 shows "440.0")
// Call once per ~1 ms from a timer interrupt; each call lights ONE digit.
void SSD_UpdateDigitDP(uint16_t value, uint8_t dp);

// Whole number, no decimal point (e.g. 70 shows "  70", 0 shows "   0")
void SSD_UpdateDigitInt(uint16_t value);

// Old Project 7 call, kept for compatibility: xxx.x
void SSD_UpdateDigit(uint16_t value);

#endif // SSD_H