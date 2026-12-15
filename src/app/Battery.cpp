#include <Arduino.h>
#include "Battery.h"

// PC3 = ADC1 channel 13, through a divider by two: V = raw * 3.3 / 4095 * 2
// (as read by FNIRSIDSO510-Firmware, docs/hardware.md). ADC1 is free: the
// probe has its own converter on PB0..PB7 (Acquire.cpp). The FNIRSI levels
// for its battery symbol: 4.06 V full, then 3.98, 3.92, 3.87, 3.82, 3.79,
// 3.77, 3.74, 3.68 V, a tenth each.

namespace Battery {

static const uint16_t LOW_MV      = 3300;   // switched off under this...
static const uint32_t LOW_HOLD_MS = 15000;  // ...held this long
static const uint16_t SANE_MV     = 2800;   // under this it is not a cell (a reading gone wrong)

static bool     g_up = false;
static uint16_t g_mv = 0, g_vdda = 0;
static const uint32_t VREF_MV = 1200;       // the AT32F403A's internal reference, typical
static uint32_t g_lastMs = 0, g_lowSince = 0;

static bool waitBit(volatile uint32_t& reg, uint32_t bit, bool set) {
    for (uint32_t n = 0; n < 200000; n++) if (((reg & bit) != 0) == set) return true;
    return false;
}

static void setup() {
    RCC->APB2ENR |= RCC_APB2ENR_IOPCEN | RCC_APB2ENR_ADC1EN;
    GPIOC->CRL &= ~(0xFu << 12);                    // PC3: analog in
    ADC1->CR1 = 0;
    ADC1->CR2 = ADC_CR2_ADON;
    delayMicroseconds(10);
    ADC1->CR2 |= ADC_CR2_RSTCAL;
    waitBit(ADC1->CR2, ADC_CR2_RSTCAL, false);
    ADC1->CR2 |= ADC_CR2_CAL;
    waitBit(ADC1->CR2, ADC_CR2_CAL, false);
    // channels 13 and 17 (the internal reference): the longest sample
    ADC1->SMPR1 = (ADC1->SMPR1 & ~(7u << 9 | 7u << 21)) | (7u << 9) | (7u << 21);
    ADC1->SQR1 = 0;                                 // one conversion
    ADC1->CR2 |= ADC_CR2_EXTTRIG | ADC_CR2_EXTSEL | ADC_CR2_TSVREFE;  // SWSTART; the reference on
    delayMicroseconds(20);
    g_up = true;
}

static int32_t readRaw(uint8_t ch) {
    // the ADC clock, APB2 / 8: 15 MHz at 240 MHz, 9 at 72 (under the 28 allowed);
    // bit 28 is the AT32's third bit of the divider
    RCC->CFGR = (RCC->CFGR & ~(0x3u << 14 | 1u << 28)) | (0x3u << 14);
    ADC1->SQR3 = ch;
    uint32_t sum = 0;
    for (uint8_t i = 0; i < 16; i++) {
        ADC1->CR2 |= ADC_CR2_SWSTART;
        if (!waitBit(ADC1->SR, ADC_SR_EOC, true)) return -1;
        sum += ADC1->DR & 0xFFF;
    }
    return (int32_t)(sum / 16);
}

void poll() {
    if (millis() - g_lastMs < 1000 && g_mv) return;
    g_lastMs = millis();
    if (!g_up) setup();
    int32_t raw = readRaw(13), ref = readRaw(17);
    if (raw < 0 || ref < 100) return;
    // against the internal reference (1.20 V), not the 3.3 V supply taken
    // as exact: on the unit that read 4.52 V on USB (v0.39s, 2026-12-15)
    g_vdda = (uint16_t)(VREF_MV * 4095 / ref);
    uint16_t now = (uint16_t)(raw * 2 * VREF_MV / ref);
    g_mv = g_mv ? (uint16_t)((g_mv * 3u + now) / 4u) : now;
    if (g_mv >= SANE_MV && g_mv < LOW_MV) { if (!g_lowSince) g_lowSince = millis() | 1; }
    else g_lowSince = 0;
}

uint16_t mv() { return g_mv; }
uint16_t vddaMv() { return g_vdda; }

int8_t percent() {
    static const uint16_t LV[] = { 4060, 3980, 3920, 3870, 3820, 3790, 3770, 3740, 3680, 3500, 3300 };
    if (!g_mv) return -1;
    if (g_mv >= LV[0]) return 100;
    for (uint8_t i = 1; i < sizeof(LV) / sizeof(LV[0]); i++)
        if (g_mv >= LV[i])      // between LV[i] and LV[i-1]: 100 - 10 i .. 100 - 10 (i - 1)
            return (int8_t)(100 - 10 * i + 10 * (g_mv - LV[i]) / (LV[i - 1] - LV[i]));
    return 0;
}

bool low() { return g_lowSince && millis() - g_lowSince >= LOW_HOLD_MS; }

}
