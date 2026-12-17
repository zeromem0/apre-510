// The scope view (Scope.h).
#include <Arduino.h>
#include "Scope.h"
#include "Acquire.h"
#include "Frontend.h"
#include "Keys.h"
#include "Link.h"
#include "Pins.h"
#include "Theme.h"

#define REG(a) (*(volatile uint32_t *)(a))

#ifdef ZX
extern unsigned char zx_ram[];             // Zx.cpp: the Spectrum's 48 kB
#endif

namespace Scope {

// --- the capture ------------------------------------------------------------
// Above the build's 64 kB; the screen picture for the page (Link.cpp) uses the
// same place, so while the scope is on, Link reads the screen a row at a time.
// With the Spectrum the build's own variables reach past 0x20026000: there the
// capture goes in the Spectrum's 48 kB, idle while the tester runs (a first try
// at 0x20010000 wrote over the tester's variables, 2026-12-16). With EOPB0
// leaving 96 kB of RAM the stack starts at 0x20018000: 24 kB only.
#ifdef ZX
static volatile uint8_t* const BUF = (volatile uint8_t*)::zx_ram;
static const uint32_t N_MAX = 48000;
#else
static volatile uint8_t* const BUF = (volatile uint8_t*)0x20010000u;
static const uint32_t N_MAX = 64000;        // the DMA counts to 65 535
#endif
static uint32_t N_SINGLE = N_MAX;
static const uint32_t N_RUN    = 900;       // three screens: room to find the edge
static const uint32_t PRE_RUN  = 300;       // the trigger a screen in
// From 3 MS/s up the interrupt comes late by more samples than a screen (the
// core's EXTI dispatch, the moments USB or the screen keep interrupts off):
// at 2 us/div the edge was found nowhere near (2026-12-16). There the capture
// keeps more before the trigger, for the search back to reach the edge.
static const uint32_t FAST_HZ  = 3000000;
static const uint32_t N_FAST   = 1800, PRE_FAST = 900;

// The plot: 300 samples across at the closest, 10 divisions of 30; 200 rows
// for the converter's 256 levels, 8 divisions of 25.
static const int16_t  PW = 300, PY = 21, PH = 200, DIVX = 30, DIVY = 25;
static const int16_t  TRIG_X = 75;          // where the trigger sits on a running screen

// time/div in ns and the rate for it (30 samples a division, every one a
// whole divisor of the 240 MHz the timer runs at).
static const uint32_t TDIV_NS[] = { 1000, 2000, 5000, 10000, 20000, 50000, 100000, 200000, 500000,
                                    1000000, 2000000, 5000000, 10000000, 20000000, 50000000, 100000000 };
static const uint8_t  NTB = sizeof(TDIV_NS) / sizeof(TDIV_NS[0]);

enum { RUNNING, SINGLE, STOPPED };
static uint8_t  g_state;
static uint8_t  g_tb = 6;                   // 100 us/div
static bool     g_falling;
static bool     g_dc = true;                // the coupling: DC, or AC (POWER, short)
static uint8_t  g_level = 128;              // the trigger level, a converter byte
static uint32_t g_n, g_pre, g_post;         // the capture under way
static uint32_t g_armUs, g_armMs;
static bool     g_armed;                    // EXTI0 on
static bool     g_auto;                     // the last capture was taken without a trigger
static uint8_t  g_autoset;                  // steps of AUTO still to go

static volatile bool     g_trig, g_done;
static volatile uint32_t g_trigAt;          // the DMA's write index when the edge came

// What is on screen: the capture in time order, sample k at BUF[(g_old + k) % g_len].
static uint32_t g_len, g_old, g_t;          // its length, the oldest, the trigger (in order)
static uint32_t g_rate;                     // its sample rate
static uint32_t g_zoom = 1, g_pos;          // samples a column; the first one shown
static bool     g_have;
static uint8_t  g_lo = 255, g_hi = 0;       // of the last capture

static uint32_t g_freq, g_fMs;              // PA0 edges a second, from TMR2
static bool     g_on;                       // the view is on
static bool     g_fresh;                    // a capture taken and not yet sent as a live frame
static uint16_t g_capId;                    // counts the stopped captures offered to the page

static inline uint8_t at(uint32_t k) {
    uint32_t i = g_old + k;
    if (i >= g_len) i -= g_len;
    return BUF[i];
}

static uint32_t timerClock() {
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    return ((RCC->CFGR >> 8) & 0x4u) ? pclk1 * 2u : pclk1;
}

static uint32_t rateOf(uint8_t tb) { return (uint32_t)(30000000000ull / TDIV_NS[tb]); }

// The comparator's threshold for a converter byte: DAC2 against the counts
// (byte x 16), from two points measured on range 6 (docs/hardware.md).
static void setLevel(uint8_t b) {
    g_level = b;
    int32_t dac = 2080 + ((int32_t)b * 16 - 2007) * 2914 / 10000;
    if (dac < 0) dac = 0;
    if (dac > 4095) dac = 4095;
    REG(0x40007414) = (uint32_t)dac;                    // DHR12R2
}

static void stopConverter() { TIM4->CR1 &= ~TIM_CR1_CEN; }

// The comparator's output is high while the signal is under the threshold
// (DAC2 swept, 2026-12-16): the signal rising is PA0 falling.
static void setEdge() {
    EXTI->RTSR = (EXTI->RTSR & ~1u) | (g_falling ? 1u : 0u);
    EXTI->FTSR = (EXTI->FTSR & ~1u) | (g_falling ? 0u : 1u);
}

// The converter running into BUF, n samples round, the trigger let in once
// `pre` of them are there.
static void arm(uint32_t n, uint32_t pre) {
    stopConverter();
    TIM7->CR1 = 0;
    EXTI->IMR &= ~1u;
    g_n = n; g_pre = pre; g_post = n - pre;

    uint32_t tclk = timerClock(), rate = Acq::sampleRate();
    uint64_t ticks = (uint64_t)tclk * g_post / rate;
    uint32_t psc = (uint32_t)(ticks >> 16);
    TIM7->PSC = psc;
    uint32_t arr = (uint32_t)(ticks / (psc + 1u));
    TIM7->ARR = arr > 1 ? arr - 1 : 1;
    TIM7->CR1 = TIM_CR1_URS | TIM_CR1_OPM;
    TIM7->EGR = TIM_EGR_UG;                             // the prescaler in, no interrupt (URS)
    TIM7->SR  = 0;
    TIM7->DIER = TIM_DIER_UIE;

    DMA1_Channel7->CCR &= ~(DMA_CCR_EN | DMA_CCR_HTIE | DMA_CCR_TCIE);
    DMA1_Channel7->CMAR  = (uint32_t)BUF;
    DMA1_Channel7->CNDTR = n;
    DMA1->IFCR = DMA_IFCR_CGIF7;
    DMA1_Channel7->CCR |= DMA_CCR_EN;

    g_trig = g_done = false;
    g_armed = false;
    g_armUs = micros() + (uint32_t)((uint64_t)pre * 1000000u / rate) + 20;
    g_armMs = millis();
    TIM4->CNT = 0;
    TIM4->CR1 |= TIM_CR1_CEN;
}

static void armRun() {
    if (Acq::sampleRate() >= FAST_HZ) arm(N_FAST, PRE_FAST);
    else arm(N_RUN, PRE_RUN);
    g_state = RUNNING;
}
static void armSingle() { arm(N_SINGLE, N_SINGLE / 10); g_state = SINGLE; }

// EXTI0 belongs to the core (attachInterrupt): this is its callback, the
// pending flag already cleared. Which edge, and whether at all, is set here
// in EXTI's registers.
static void onEdge() {
    EXTI->IMR &= ~1u;                                   // one edge: the comparator rings on
    uint32_t left = DMA1_Channel7->CNDTR;
    g_trigAt = (g_n - left) % g_n;
    TIM7->CNT = 0;
    TIM7->CR1 |= TIM_CR1_CEN;
    g_trig = true;
}

extern "C" void TIM7_IRQHandler(void) {
    TIM7->SR = 0;
    TIM4->CR1 &= ~TIM_CR1_CEN;                          // the samples after the trigger are in
    TIM7->CR1 &= ~TIM_CR1_CEN;
    g_done = true;
}

// The edge chosen between samples k - 1 and k, through the level.
static bool crossAt(uint32_t k) {
    uint8_t a = at(k - 1), b = at(k);
    return g_falling ? (a >= g_level && b < g_level) : (a < g_level && b >= g_level);
}

// The capture taken: where it starts, where its trigger is (the comparator's
// edge, moved onto the crossing in the samples: the interrupt comes some
// samples late at the fast rates).
static void take(bool triggered) {
    uint32_t left = DMA1_Channel7->CNDTR;
    g_len  = g_n;
    g_old  = (g_n - left) % g_n;                        // the next write: the oldest
    g_rate = Acq::sampleRate();
    g_auto = !triggered;
    if (triggered) {
        uint32_t t = (g_trigAt + g_n - g_old) % g_n;
        uint32_t best = t;
        bool found = false;
        uint32_t back = g_pre > 1 ? g_pre - 1 : 1;
        for (uint32_t d = 0; d < back; d++) {           // the crossing at or before the interrupt
            if (t < d + 1) break;
            if (crossAt(t - d)) { best = t - d; found = true; break; }
        }
        // The comparator rings on the other edge too, and now and then the
        // interrupt came on it: the crossing found back was then the one before,
        // too near the start to sit where the trigger is drawn (at x 3, not 75,
        // 2026-12-16). Then the next crossing on.
        if (!found || best < (uint32_t)TRIG_X)
            for (uint32_t k = t + 1; k + (uint32_t)(PW - TRIG_X) < g_n; k++)
                if (crossAt(k)) { best = k; break; }
        g_t = best;
    } else {
        g_t = g_n > g_post ? g_n - g_post : 0;
    }
    uint8_t lo = 255, hi = 0;
    for (uint32_t k = 0; k < g_len; k += (g_len > 4000 ? 7 : 1)) {
        uint8_t v = at(k);
        if (v < lo) lo = v;
        if (v > hi) hi = v;
    }
    g_lo = lo; g_hi = hi;
    g_have = true;
    g_fresh = true;
}

// --- to the page (apre-protocol.html: capture, capdata, wave src "scope") ---------

#define g_out (Link::msgBuffer())                 // 3 kB, Link's own: a message at a time

static char* b64At(char* p, uint32_t from, uint16_t n) {     // samples from..from+n-1, in time order
    static const char B[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    for (uint16_t i = 0; i < n; i += 3) {
        uint32_t v = (uint32_t)at(from + i) << 16;
        if (i + 1 < n) v |= (uint32_t)at(from + i + 1) << 8;
        if (i + 2 < n) v |= at(from + i + 2);
        *p++ = B[(v >> 18) & 63];
        *p++ = B[(v >> 12) & 63];
        *p++ = i + 1 < n ? B[(v >> 6) & 63] : '=';
        *p++ = i + 2 < n ? B[v & 63] : '=';
    }
    return p;
}

static uint32_t crcAt(uint32_t from, uint16_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (uint16_t i = 0; i < n; i++) {
        c ^= at(from + i);
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

// What every message about samples carries: the rate, zero and the volt in
// sample units (the counts / 16), the range, the trigger.
static char* meta(char* p) {
    uint32_t pv = (uint32_t)Frontend::countsPerVolt() * 1000u / 16u;
    return p + sprintf(p, "\"hz\":%lu,\"zero\":%u,\"perVolt\":%lu.%03lu,\"range\":%u,\"trig\":%lu,"
                          "\"level\":%u,\"th\":%u,\"edge\":\"%s\",\"auto\":%s,\"coupling\":\"%s\"",
                       (unsigned long)g_rate, (Frontend::zeroCounts() + 8) / 16,
                       (unsigned long)(pv / 1000), (unsigned long)(pv % 1000), Frontend::range(),
                       (unsigned long)g_t, g_level, g_level, g_falling ? "fall" : "rise", g_auto ? "true" : "false",
                       g_dc ? "dc" : "ac");
}

// A stopped capture is there to be fetched: {"t":"capture","cap","cnt",…}.
static void announce() {
    if (!g_have || !Link::room()) return;
    char* p = g_out + sprintf(g_out, "{\"t\":\"capture\",\"cap\":%u,\"cnt\":%lu,", g_capId, (unsigned long)g_len);
    p = meta(p);
    strcpy(p, "}");
    Link::send(g_out);
}

// A running capture as it is drawn, five a second at most, while the queue has room.
static void sendLive() {
    static uint32_t lastMs;
    if (!g_fresh) return;
    g_fresh = false;
    uint16_t n = (uint16_t)(g_len > 1800 ? 1800 : g_len);
    if (millis() - lastMs < 200 || Link::room() < (uint16_t)(n / 3 * 4 + 600)) return;
    lastMs = millis();
    char* p = g_out + sprintf(g_out, "{\"t\":\"wave\",\"src\":\"scope\",\"kind\":\"live\",\"cnt\":%u,", n);
    p = meta(p);
    p += sprintf(p, ",\"d\":\"");
    p = b64At(p, 0, n);
    strcpy(p, "\"}");
    Link::send(g_out);
}

static void offer() { g_capId++; g_fresh = false; announce(); }

bool active() { return g_on; }
const char* runState() { return g_state == STOPPED ? "stop" : g_state == SINGLE ? "single" : "run"; }

bool command(const char* what, const char* line) {
    if (!g_on || strcmp(what, "capture")) return false;
    if (g_state != STOPPED || !g_have) return false;            // nothing that stays put
    int32_t from = Link::fieldNum(line, "from", -1);
    if (from < 0) { announce(); return true; }                   // tell again what is there
    int32_t n = Link::fieldNum(line, "n", 1536);
    if (n > 1536) n = 1536;
    if ((uint32_t)from >= g_len) return false;
    if ((uint32_t)(from + n) > g_len) n = (int32_t)(g_len - (uint32_t)from);
    char* p = g_out + sprintf(g_out, "{\"t\":\"capdata\",\"cap\":%u,\"at\":%ld,\"cnt\":%ld,\"crc\":%lu,\"d\":\"",
                              g_capId, (long)from, (long)n, (unsigned long)crcAt((uint32_t)from, (uint16_t)n));
    p = b64At(p, (uint32_t)from, (uint16_t)n);
    strcpy(p, "\"}");
    Link::send(g_out);
    return true;
}

// --- the screen ---------------------------------------------------------------

static int16_t yOf(uint8_t b) { return (int16_t)(PH - 1 - (int32_t)b * PH / 256); }

static void fmtTime(char* s, uint64_t ns) {
    if (ns >= 1000000000ull)  sprintf(s, "%lus", (unsigned long)(ns / 1000000000ull));
    else if (ns >= 1000000u)  sprintf(s, "%lums", (unsigned long)(ns / 1000000u));
    else if (ns >= 1000u)     sprintf(s, "%luus", (unsigned long)(ns / 1000u));
    else                      sprintf(s, "%luns", (unsigned long)ns);
}

static void fmtVdiv(char* s) {
    uint32_t mv = 512000u / Frontend::countsPerVolt();  // a division is 32 levels, 512 counts
    if (mv >= 1000) sprintf(s, "%lu.%02luV", (unsigned long)(mv / 1000), (unsigned long)(mv % 1000 / 10));
    else sprintf(s, "%lumV", (unsigned long)mv);
}

static void bar(Lcd& tft) {
    char a[16], b[16];
    tft.fillRect(0, 0, 320, 20, TH.bar);
    tft.setTextSize(1);
    tft.setCursor(2, 6);
    tft.setTextColor(TH.barText, TH.bar);
    tft.print("Scope");
    tft.setCursor(40, 6);
    if (g_state == STOPPED)     { tft.setTextColor(TH.err, TH.bar); tft.print("STOP"); }
    else if (g_state == SINGLE) { tft.setTextColor(TH.barHi, TH.bar); tft.print("WAIT"); }
    else if (g_auto)            { tft.setTextColor(TH.barHi, TH.bar); tft.print("Auto"); }
    else                        { tft.setTextColor(TH.ok, TH.bar); tft.print("Trig"); }
    tft.setTextColor(TH.barText, TH.bar);
    tft.setCursor(76, 6);
    uint64_t ns = g_state == STOPPED ? (uint64_t)DIVX * g_zoom * 1000000000ull / (g_rate ? g_rate : 1)
                                     : TDIV_NS[g_tb];
    fmtTime(a, ns);
    fmtVdiv(b);
    tft.print(a); tft.print("/  ");
    tft.print(b); tft.print("/  R");
    tft.print(Frontend::range());
    tft.print(g_dc ? " DC" : " AC");
    tft.setCursor(230, 6);
    tft.print(g_falling ? "\\ " : "/ ");
    if (g_freq) {
        if (g_freq >= 1000000) { tft.print(g_freq / 1000000); tft.print('.'); tft.print(g_freq / 100000 % 10); tft.print("MHz"); }
        else if (g_freq >= 1000) { tft.print(g_freq / 1000); tft.print('.'); tft.print(g_freq / 100 % 10); tft.print("kHz"); }
        else { tft.print(g_freq); tft.print("Hz"); }
    }
}

static void footer(Lcd& tft) {
    tft.fillRect(0, 222, 320, 18, TH.bg);
    tft.setTextSize(1);
    tft.setTextColor(TH.muted, TH.bg);
    tft.setCursor(4, 228);
    if (g_state == STOPPED && g_have) {
        // the whole capture as a strip, the part on screen marked
        int16_t x0 = 4, w = 120;
        tft.drawRect(x0, 225, w, 10, TH.line);
        int16_t a = (int16_t)((uint64_t)g_pos * w / g_len);
        int16_t b = (int16_t)((uint64_t)(g_pos + (uint64_t)PW * g_zoom) * w / g_len);
        if (b > w) b = w;
        tft.fillRect(x0 + a, 226, (b - a) < 2 ? 2 : b - a, 8, TH.trace);
        int16_t tx = (int16_t)((uint64_t)g_t * w / g_len);
        tft.drawFastVLine(x0 + tx, 224, 12, TH.mark);
        tft.setCursor(130, 228);
        char s[16];
        tft.print("x");
        tft.print(g_zoom);
        tft.print("  ");
        int64_t dt = ((int64_t)g_pos - (int64_t)g_t) * 1000000000ll / (int64_t)(g_rate ? g_rate : 1);
        if (dt < 0) { tft.print('-'); dt = -dt; }
        fmtTime(s, (uint64_t)dt);
        tft.print(s);
        tft.print("  RUN run  OK single");
    } else {
        tft.print("RUN stop  OK single  AUTO set  PWR AC/DC  MODE back");
    }
}

// The plot, a column at a time: the grid, the trace as the span of the
// samples the column covers (and the next one, so that steps join up), the
// trigger. Everything outside the capture stays empty.
static void plot(Lcd& tft) {
    static uint16_t col[PH];
    int16_t ly = yOf(g_level);
    for (int16_t x = 0; x < PW; x++) {
        bool vdiv = x % DIVX == 0;
        for (int16_t y = 0; y < PH; y++) {
            uint16_t c = TH.bg;
            if (vdiv && (y % 5 == 0)) c = TH.line;
            else if (y % DIVY == 0 && (x % 5 == 0)) c = TH.line;
            col[y] = c;
        }
        if (g_have) {
            uint64_t k0 = (uint64_t)g_pos + (uint64_t)x * g_zoom;
            if (k0 < g_len) {
                uint64_t k1 = k0 + g_zoom;              // the next column's first: joins the steps
                if (k1 >= g_len) k1 = g_len - 1;
                uint8_t lo = 255, hi = 0;
                for (uint64_t k = k0; k <= k1; k++) {
                    uint8_t v = at((uint32_t)k);
                    if (v < lo) lo = v;
                    if (v > hi) hi = v;
                }
                int16_t ya = yOf(hi), yb = yOf(lo);
                for (int16_t y = ya; y <= yb; y++) col[y] = TH.trace;
                if (g_t >= k0 && g_t < k0 + g_zoom)    // the trigger: a short mark at the top
                    for (int16_t y = 0; y < 6; y++) col[y] = TH.mark;
            }
        }
        if (x >= PW - 4 && ly >= 0 && ly < PH) col[ly] = TH.mark;
        tft.pushColumn(x, PY, PH, col);
    }
    // the level, an arrow on the right
    tft.fillRect(PW, PY, 320 - PW, PH, TH.bg);
    if (ly < 4) ly = 4;
    if (ly > PH - 5) ly = PH - 5;
    for (int16_t d = 0; d < 5; d++) tft.drawFastVLine(PW + 2 + d, PY + ly - (4 - d), 2 * (4 - d) + 1, TH.mark);
}

static void showStopped() {
    // the trigger a quarter of the way in, at the closest zoom that holds a screen
    g_zoom = 1;
    g_pos = g_t > (uint32_t)TRIG_X ? g_t - TRIG_X : 0;
}

static void draw(Lcd& tft) { bar(tft); plot(tft); footer(tft); }

// --- frequency: TMR2 counting the comparator's edges ----------------------------

static void freqBegin() {
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    TIM2->CR1 = 0;
    TIM2->PSC = 0;
    TIM2->ARR = 0xFFFF;
    TIM2->CCMR1 = 0x01;                                 // CC1S = TI1
    TIM2->CCER  = 0x01;
    TIM2->SMCR  = (5u << 4) | 7u;                       // TI1FP1, external clock 1
    TIM2->EGR   = 1;
    TIM2->CNT   = 0;
    TIM2->CR1   = 1;
    g_fMs = millis();
}

static void freqPoll() {
    uint32_t now = millis();
    if (now - g_fMs < 250) return;
    uint32_t c = TIM2->CNT;
    TIM2->CNT = 0;
    g_freq = c * 1000u / (now - g_fMs);
    g_fMs = now;
}

// --- autoset --------------------------------------------------------------------
// A step per capture: the range until the trace fills the screen without
// clipping, the level to the middle, then the time base for two or three periods.
static bool autosetStep() {
    uint8_t r = Frontend::range();
    if ((g_lo <= 2 || g_hi >= 253) && r < Frontend::RANGE_MAX) { Frontend::setRange(r + 1); return true; }
    // The most sensitive range that holds the signal: its farthest point from
    // zero (the middle of the screen) under 110 of the 128 levels either side.
    // Counted from zero, it does for AC (round zero) as for DC (0 to 3.3 V on
    // AC went no finer than R6 with the old rule, a span under 60 levels).
    int32_t z = (Frontend::zeroCounts() + 8) / 16;
    int32_t far = (int32_t)g_hi - z > z - (int32_t)g_lo ? (int32_t)g_hi - z : z - (int32_t)g_lo;
    if (far < 1) far = 1;
    for (uint8_t k = 0; k < r; k++)
        if ((int64_t)far * Frontend::countsPerVoltAt(k) / Frontend::countsPerVolt() < 110) { Frontend::setRange(k); return true; }
    setLevel((uint8_t)((g_lo + g_hi) / 2));
    if (g_freq > 0) {
        // 2.5 periods on the 10 divisions: time/div >= 0.25 / f
        uint64_t want = 250000000ull / g_freq;           // ns
        uint8_t tb = NTB - 1;
        for (uint8_t i = 0; i < NTB; i++) if (TDIV_NS[i] >= want) { tb = i; break; }
        if (tb != g_tb) { g_tb = tb; Acq::setSampleRate(rateOf(g_tb)); }
    }
    return false;
}

// --- the outside ------------------------------------------------------------------

void begin(Lcd& tft) {
#ifndef ZX
    N_SINGLE = (*(volatile uint8_t*)0x1FFFF810u & 1u) ? 24576u : N_MAX;    // EOPB0: 96 kB or 224 kB
#endif
    Acq::pause();
    Acq::onBlock(nullptr);
    NVIC_DisableIRQ(DMA1_Channel7_IRQn);
    Frontend::setCouplingDC(g_dc);

    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN | RCC_APB2ENR_IOPAEN;
    RCC->APB1ENR |= (1u << 29) | RCC_APB1ENR_TIM7EN;    // DAC, TMR7
    Pins::mode(PIN_A(5), 0x0);                          // DAC2 out, analogue
    REG(0x40007400) |= 1u << 16;                        // EN2, no trigger
    Pins::mode(PIN_A(0), 0x4);                          // the comparator, floating in
    AFIO->EXTICR[0] &= ~0xFu;                           // EXTI0 <- PA0
    EXTI->IMR &= ~1u; EXTI->EMR &= ~1u;
    setEdge();
    attachInterrupt(digitalPinToInterrupt(PA0), onEdge, RISING);
    EXTI->IMR &= ~1u;                                   // armed only once the samples before are in
    EXTI->PR = 1;
    NVIC_SetPriority(EXTI0_IRQn, 0);
    NVIC_SetPriority(TIM7_IRQn, 0);
    NVIC_EnableIRQ(EXTI0_IRQn);
    NVIC_EnableIRQ(TIM7_IRQn);
    freqBegin();
    Link::liveScreen(true);
    g_on = true;

    setLevel(g_level);
    Acq::setSampleRate(rateOf(g_tb));
    NVIC_DisableIRQ(DMA1_Channel7_IRQn);
    g_have = false;
    g_zoom = 1; g_pos = 0;
    tft.fillScreen(TH.bg);
    armRun();
    draw(tft);
    Keys::sync();
}

void end() {
    stopConverter();
    EXTI->IMR &= ~1u;
    detachInterrupt(digitalPinToInterrupt(PA0));
    TIM7->CR1 = 0;
    NVIC_DisableIRQ(TIM7_IRQn);
    TIM2->CR1 = 0;
    Link::liveScreen(false);
    g_on = false;
    Frontend::setCouplingDC(true);                      // the Logger and AprecID read DC
    Acq::begin(Acq::sampleRate());                      // its own buffer again
}

static void retime() {                                  // a new time base: the rate (the caller captures again)
    stopConverter();
    Acq::setSampleRate(rateOf(g_tb));
    NVIC_DisableIRQ(DMA1_Channel7_IRQn);
}

void poll(Lcd& tft, uint8_t ok) {
    freqPoll();
    bool redraw = false;
    bool rearm = false;                 // after the drawing: the next capture writes over this one

    if (g_state != STOPPED) {
        if (!g_armed && (int32_t)(micros() - g_armUs) >= 0) {
            setEdge();
            EXTI->PR = 1;
            EXTI->IMR |= 1u;
            g_armed = true;
        }
        if (g_done) {
            take(true);
            if (g_state == SINGLE) { g_state = STOPPED; showStopped(); offer(); }
            else {
                g_pos = g_t > (uint32_t)TRIG_X ? g_t - TRIG_X : 0;
                if (g_hi > g_lo + 8) setLevel((uint8_t)((g_lo + g_hi) / 2));   // the level follows the signal
            }
            redraw = true;
            if (g_autoset) {
                g_autoset--;
                if (!autosetStep()) g_autoset = 0;
            }
            rearm = g_state == RUNNING;
        } else if (g_state == RUNNING && g_armed && !g_trig) {
            // no edge: a picture all the same (Auto), after a while
            uint32_t wait = 150 + (uint32_t)((uint64_t)g_n * 1000u / Acq::sampleRate());
            if (millis() - g_armMs > wait) {
                EXTI->IMR &= ~1u;
                stopConverter();
                take(false);
                g_pos = g_t > (uint32_t)TRIG_X ? g_t - TRIG_X : 0;
                redraw = true;
                if (g_autoset) {
                    g_autoset--;
                    if (!autosetStep()) g_autoset = 0;
                }
                if (g_hi > g_lo + 8) setLevel((uint8_t)((g_lo + g_hi) / 2));   // the level follows the signal
                rearm = true;
            }
        }
    }

    // keys
    if (g_state == STOPPED) {
        int32_t step = (int32_t)DIVX * (int32_t)g_zoom;
        if (Keys::hit(Keys::LEFT))  { g_pos = g_pos > (uint32_t)step ? g_pos - step : 0; redraw = true; }
        if (Keys::hit(Keys::RIGHT)) {
            uint32_t last = g_len > (uint32_t)PW * g_zoom ? g_len - (uint32_t)PW * g_zoom : 0;
            g_pos = g_pos + step < last ? g_pos + step : last;
            redraw = true;
        }
        bool zin = Keys::hit(Keys::UP), zout = Keys::hit(Keys::DOWN);
        if (zin || zout) {
            static const uint16_t Z[] = { 1, 2, 5, 10, 20, 50, 100, 200, 500 };
            bool in = zin;
            uint8_t i = 0;
            while (i + 1 < sizeof(Z) / sizeof(Z[0]) && Z[i] < g_zoom) i++;
            uint32_t mid = g_pos + (uint32_t)PW * g_zoom / 2;
            if (in && i > 0) i--;
            else if (!in && i + 1 < sizeof(Z) / sizeof(Z[0]) && (uint32_t)PW * Z[i] < g_len) i++;
            g_zoom = Z[i];
            uint32_t half = (uint32_t)PW * g_zoom / 2;
            g_pos = mid > half ? mid - half : 0;
            uint32_t last = g_len > (uint32_t)PW * g_zoom ? g_len - (uint32_t)PW * g_zoom : 0;
            if (g_pos > last) g_pos = last;
            redraw = true;
        }
        if (Keys::hit(Keys::RUN)) { g_zoom = 1; g_state = RUNNING; rearm = true; redraw = true; }
        if (ok == Keys::SHORT) { g_zoom = 1; armSingle(); redraw = true; }
        Keys::press(Keys::AUTO);
    } else {
        if (Keys::hit(Keys::LEFT)  && g_tb > 0)       { g_tb--; retime(); rearm = true; redraw = true; }
        if (Keys::hit(Keys::RIGHT) && g_tb + 1 < NTB) { g_tb++; retime(); rearm = true; redraw = true; }
        uint8_t r = Frontend::range();
        if (Keys::hit(Keys::UP)   && r > 0)                    { stopConverter(); Frontend::setRange(r - 1); rearm = true; redraw = true; }
        if (Keys::hit(Keys::DOWN) && r < Frontend::RANGE_MAX)  { stopConverter(); Frontend::setRange(r + 1); rearm = true; redraw = true; }
        if (Keys::hit(Keys::RUN)) {
            // the capture under way: with its trigger if that came (the samples
            // after it are a moment at most), else the latest samples as they are
            EXTI->IMR &= ~1u;
            uint32_t t0 = millis();
            while (g_trig && !g_done && millis() - t0 < 200) { }
            stopConverter();
            TIM7->CR1 &= ~TIM_CR1_CEN;
            take(g_done);
            g_state = STOPPED;
            showStopped();
            offer();
            rearm = false;
            redraw = true;
        }
        if (ok == Keys::SHORT) { armSingle(); redraw = true; }
        uint8_t a = Keys::press(Keys::AUTO);
        if (a == Keys::SHORT) { g_autoset = 6; if (g_state == SINGLE) { stopConverter(); g_state = RUNNING; rearm = true; } }
        if (a == Keys::LONG)  { g_falling = !g_falling; stopConverter(); rearm = true; redraw = true; }
        // POWER, short: AC or DC. With AC a signal of 0..3.3 V sits round zero and
        // fits a range four times as fine (R5, +-2.5 V) as DC lets it (R7).
        if (Keys::hit(Keys::RELEARN)) {
            g_dc = !g_dc;
            stopConverter();
            Frontend::setCouplingDC(g_dc);
            rearm = true; redraw = true;
        }
    }

    static uint32_t barMs;
    if (redraw) { draw(tft); barMs = millis(); }
    else if (millis() - barMs > 500) { bar(tft); barMs = millis(); }   // the frequency, the state
    if (rearm && g_state == RUNNING) { sendLive(); armRun(); }
}

}  // namespace Scope
