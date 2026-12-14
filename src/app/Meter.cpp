// The DSO-510 has no multimeter (Meter.h is the DST-210's, apre-210): nothing
// is powered, no position is ever read and no reading ever comes, so the
// Logger, built with NO_METER, shows the scope input alone.
#include "Meter.h"

namespace Meter {

static const Value g_none = {};

void begin() {}
void end() {}
bool on() { return false; }
void poll() {}
void command(uint16_t) {}
uint8_t position() { return 0; }
const Value& value() { return g_none; }

}
