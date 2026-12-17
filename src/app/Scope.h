// The scope view, reached from the Logger with MODE: the BNC input drawn as
// a bench scope draws it, and a capture taken on a trigger that can be gone
// through whole, zoomed in and out.
//
// The converter's samples go by DMA (DMA1 ch7, as Acquire's) straight into
// the RAM above the 64 kB the build knows of, 0x20010000 on, up to 64 000 of
// them (the DMA counts to 65 535). The trigger is the unit's own comparator:
// its output is on PA0, its threshold is DAC2 (PA5), and it sees the signal
// where the converter does (docs/hardware.md, 2026-12-16). EXTI0 takes the
// edge, notes where the DMA was, and TMR7 stops the converter's clock once
// the samples after the trigger are in. TMR2 counts the edges on PA0 for the
// frequency.
//
//   running   ◄ ► time/div, ▲ ▼ volts/div (the range), RUN stop,
//             OK single (a long capture on the next trigger), AUTO autoset,
//             AUTO held the edge (rising, falling)
//   stopped   ◄ ► through the capture, ▲ ▼ zoom, RUN run, OK single again
//   MODE      back to the Logger; OK held, the menu
#ifndef SCOPE_H
#define SCOPE_H

#include "Lcd.h"

namespace Scope {

void begin(Lcd& tft);           // takes the converter over, the screen drawn
void end();                     // gives it back: Acquire's DMA set up again
void poll(Lcd& tft, uint8_t ok); // every turn; ok: Keys::press(OK), read by the Logger
bool active();                  // the view is on
const char* runState();         // "run", "single" (waiting), "stop"
// The page's commands while the view is on ("capture": the stopped capture
// announced again, or a part of it; apre-protocol.html). False: not this one's.
bool command(const char* what, const char* line);

}
#endif
