#pragma once
#include <stdint.h>

// The battery, read on PC3 (ADC1 channel 13) through the board's divider by
// two. Charging is the board's own (it charges with the unit off too): this
// only reads, for the menu, and switches the unit off when the cell is low.
namespace Battery {
void     poll();            // now and then from loop(); reads once a second
uint16_t mv();              // the cell, in mV; 0 until the first reading
uint16_t vddaMv();          // the converter's supply, from the internal reference
int8_t   percent();         // 0..100, -1 without a reading
bool     low();             // under LOW_MV for LOW_HOLD_MS: time to switch off
}
