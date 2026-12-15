#include <Arduino.h>
#include "Rs232.h"

// The decoder runs on every sample, up to 1.25 MS/s from the DMA interrupt:
// worth the speed over the size the rest of the build is optimised for.
#pragma GCC optimize("O2")
#include "Frontend.h"
#include "Acquire.h"          // T232_RAM

namespace Rs232 {

// --- level discrimination -------------------------------------------------
static uint16_t g_lo = 4095, g_hi = 0;
static uint16_t g_blkLo = 0, g_blkHi = 0;   // of the last block, for the screen
static bool     g_haveLevels = false;

// A block has to swing at least this far to count as traffic. The front end
// idles with about a dozen counts of noise; an RS232 line on the least
// sensitive range still gives about a hundred.
static const uint16_t MIN_SPAN = 48;

// A span alone does not make traffic. With the cable on and the line at
// rest, a real adapter put bumps of some sixty counts on range 7, a quarter
// of a millisecond wide, all of them on the mark side of zero; taken for
// bits they gave 3846 baud and a stream of FF. Two more things are asked of
// a block before it is believed:
//
//   Both levels are held for a while, PLATEAU samples running in the upper
//   third and as many in the lower. A spike does not do that.
//
//   For an RS232 line, the swing goes through zero volts. Mark is negative
//   and space positive, so a block that stays on one side is a line at rest
//   whatever rides on it. Zero volts sat at 2078 counts on the DSO-152
//   measured, on range 10 and on range 7 alike; on the DST-210 the offset
//   puts it at Frontend::zeroCounts(). ZERO_MARGIN allows for a unit being a
//   little off that.
static const uint16_t PLATEAU     = 6;
#define ADC_ZERO (Frontend::zeroCounts())
static const uint16_t ZERO_MARGIN = 16;
static uint16_t g_th = 2048, g_hyst = 16;
static uint16_t g_thManual = 0;             // 0: the middle of the levels
static bool     g_inverted = true;
static bool     g_zeroCross = true;         // an inverted line must swing through zero (RS232)
static bool     g_one = true;               // current logical level
static bool     g_rawHigh = false;          // the level before the RS232 sense

// --- bit time -------------------------------------------------------------
static uint16_t g_shortest[8];
static uint16_t g_runCount;                 // stretches between edges measured so far
static uint32_t g_runLen;                   // samples since the last edge
static uint32_t g_bitQ8;
static uint32_t g_baud;
static bool     g_locked;
// The bit is the shortest run divided by this. A line whose characters have no
// bit on its own (digits with a pause after each, say) has runs of two bits
// at the shortest: the speed came out half, and no shape was ever learnt. When
// learning fails, the kept line is read again at a half and a third of the
// bit (tryHarmonic(); the check is OpenOSC's, 2026-12-15).
static uint8_t  g_div = 1;

// Until traffic has been measured the line is taken to be 9600 baud, which
// is what it nearly always is. A first message too short to measure, three
// characters say, is then still read. `g_assumed` marks a bit time that is
// this guess rather than a measurement, so that the first real estimate is
// allowed to replace it.
static const uint32_t DEFAULT_BAUD = 9600;
static bool     g_assumed;

// Not zero: this speed, 8N1, and none of the learning below takes part.
static uint32_t g_fixedBaud = 9600;
static bool     g_fixedLearn;       // ... but the frame is learnt all the same
static uint8_t  g_fixedFmt = 5;     // ... or the frame given with it (CAND index; 5 = 8N1)

// --- frame shape ----------------------------------------------------------
// Every candidate, in the order they are preferred when more than one still
// fits. Most constrained first, which is the opposite of most common, and
// deliberately so: 8N1 is never contradicted by 7E1 traffic, because it
// simply reads the parity bit as the top data bit and finds the stop where
// it expects it. 7E1 put first, a wrong parity guess dies within a few
// characters -- surviving twelve parity checks by luck is one chance in
// four thousand -- while a wrong 8N1 guess would never die at all.
// Within one data and parity pair the shorter frame comes first, since an
// idle line looks exactly like a second stop bit.
struct Cand { uint8_t data; uint8_t par; uint8_t stop; };   // par 0 N, 1 E, 2 O
static const Cand CAND[] = {
    { 7, 1, 1 }, { 7, 2, 1 }, { 8, 1, 1 }, { 8, 2, 1 }, { 7, 0, 1 }, { 8, 0, 1 },
    { 7, 1, 2 }, { 7, 2, 2 }, { 8, 1, 2 }, { 8, 2, 2 }, { 7, 0, 2 }, { 8, 0, 2 }
};
static const uint8_t NCAND = sizeof(CAND) / sizeof(CAND[0]);
static const uint8_t LEARN_BITS = 12;       // captured after the start bit
static const uint8_t LEARN_FRAMES = 12;     // before the answer is trusted
static uint32_t g_bytesDecided;             // characters read when the shape was decided

static uint16_t g_alive;                    // one bit a candidate
static uint8_t  g_fails[NCAND];             // frames each has been contradicted by (finishFrame())
static uint8_t  g_streak[NCAND];            // ... and frames held in a row since the last
static uint16_t g_probe;                    // longer, preferred shapes being tried (finishFrame()), all one length
static uint16_t g_excluded;                 // shapes that failed their try: out until the speed is learnt again
static uint8_t  g_chkN, g_chkBad;           // frames since the last check, and bad ones
static uint8_t  g_framesSeen;               // frames since learning began
static bool     g_decided;
static uint8_t  g_fmtIdx;
static bool     g_pend;                     // a frame the window was too short for (finishFrame())
static uint16_t g_pendBits;
static uint8_t  g_pendN;

// --- frame assembly -------------------------------------------------------
static bool     g_inFrame;                  // between a start bit and the end of its frame
static int32_t  g_phaseQ8;
static uint8_t  g_frameBitN;                // bits captured after the start
static uint16_t g_frameBits;                // bit i of the frame in position i
static uint8_t  g_wantBits;                 // how many to take once decided
static int32_t  g_frameStart;
static int32_t  g_firstStart = -1;          // first start bit of the last feed

// --- output ---------------------------------------------------------------
// Filled by feed(), which may run in an interrupt, and emptied by the main
// loop once a turn. A turn that repaints the screen takes a good part of a
// second, and at 9600 baud a file being sent delivers 960 characters in
// that second: 256 places lost one character in five. 2048 was two seconds;
// 1024, one, gave half its room to the line kept while the frame is learnt
// (below), the RAM being full (2026-12-13).
static const uint16_t FIFO_MASK = 1023;
static uint16_t g_fifo[FIFO_MASK + 1];          // bytes, and BREAK
static volatile uint16_t g_head, g_tail;
static uint32_t g_bytes, g_ferr, g_perr, g_over, g_drop;
static uint32_t g_framesAll;                    // every frame read to its end (Stats::frames)
static uint32_t g_edgeOn, g_edgeOff;            // edges in frames on and off the bit boundaries (Stats)
// The stop bits from the gaps between characters back to back. A frame read
// with one stop ends at the middle of it (its last sample); the next start
// bit comes half a bit later if one stop is all there is, a bit and a half if
// there are two: the second one, at rest, looks like rest and nothing in the
// frames can tell (8N2 read 8N1, 7E2 read 7E1: test/host, matrix.py). Gaps
// longer than two bits are pauses and say nothing.
static uint32_t g_sampleNow, g_blkBase;         // samples fed so far; where this block starts
static uint32_t g_nowAbs;                       // the sample being taken, for finishFrame()
static uint32_t g_lastEnd;                      // where the last frame read ended, 0: none
static uint16_t g_gap0, g_gap1;                 // next start half a bit on, and a bit and a half

// --- the line kept while the frame is learnt ------------------------------
// While the shape of the frame is not known, characters were read with a
// window for the shapes still standing and some were lost on the way: on
// 9600 8N1, starting fresh, "Apreciometru RS232" came out "Arecioetru"
// (2026-12-13; test/host/learnloss.py). So, from the first start bit while
// learning, the runs between edges are kept and nothing is put out; once the
// shape is decided (or the line rests, or the room runs out, with the shape
// that reads the runs with the fewest errors) the runs are read again with
// it, from the first start bit, and every character goes out in order.
static const uint16_t LOG_MAX = 256;
static uint16_t g_log[LOG_MAX];                 // run lengths, from a start bit's (space) on
static uint16_t g_logN;
static bool     g_logOn;                        // keeping runs
static bool     g_reviewing;                    // review(): nothing kept
static uint32_t g_runNow;                       // the run under way, for finishFrame()
static void logRead(uint32_t lastRun);
static bool tryHarmonic(uint32_t lastRun);

// --- what the screen draws ------------------------------------------------
static uint16_t g_marks[MARKS_MAX];
static uint8_t  g_markN;
static uint16_t g_byteAt[BYTES_MAX];
static uint8_t  g_byteVal[BYTES_MAX];
static uint8_t  g_byteN;

static uint16_t v_marks[MARKS_MAX];
static uint8_t  v_markN;
static uint16_t v_byteAt[BYTES_MAX];
static uint8_t  v_byteVal[BYTES_MAX];
static uint8_t  v_byteN;

static const uint32_t STD_BAUD[] = {
    1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400
};
// (LIN's 10417 and 20000 are left out on purpose: 4 % from 9600 and 19200,
// a 9600 line read at 100 kS/s, ten samples a bit, would land on 10417. The
// inspector gives LIN its speed outright, measured.)

static inline uint8_t candBits(const Cand& c) {
    return (uint8_t)(c.data + (c.par ? 1 : 0) + c.stop);
}

T232_RAM static void pushByte(uint16_t b) {
    uint16_t next = (uint16_t)((g_head + 1) & FIFO_MASK);
    if (next == g_tail) { g_drop++; return; }
    g_fifo[g_head] = b;
    g_head = next;
    g_bytes++;
}

void begin() { reset(); }

static void relearnFormat() {
    g_pend = false;
    g_alive = (uint16_t)(((1u << NCAND) - 1u) & ~g_excluded);
    memset(g_fails, 0, sizeof(g_fails));
    memset(g_streak, 0, sizeof(g_streak));
    g_probe = 0;
    g_gap0 = g_gap1 = 0; g_lastEnd = 0;
    g_framesSeen = 0; g_decided = false; g_fmtIdx = 5;   // 8N1 until shown otherwise
    g_wantBits = 9;      // 8N1 and 7E1 both, the usual two
    g_chkN = 0; g_chkBad = 0;
}

// Forget the speed and the shape but not the levels.
static void relearn() {
    for (uint8_t i = 0; i < 8; i++) g_shortest[i] = 0xFFFF;
    g_runCount = 0; g_runLen = 0;
    g_bitQ8 = 0; g_baud = 0; g_locked = false; g_assumed = false; g_div = 1;
    g_excluded = 0;
    g_logOn = false; g_logN = 0;
    relearnFormat();
    g_inFrame = false; g_frameBitN = 0; g_frameBits = 0; g_frameStart = -1;

    if (g_fixedBaud && g_fixedLearn) {
        g_locked   = true;
        g_baud     = g_fixedBaud;           // the bit time follows in feed()
    } else if (g_fixedBaud) {
        g_fmtIdx   = g_fixedFmt;            // 8N1, or the frame given
        g_alive    = (uint16_t)(1u << g_fixedFmt);
        g_framesSeen     = LEARN_FRAMES;
        g_decided  = true;
        g_bytesDecided = g_bytes;
        g_wantBits = candBits(CAND[g_fixedFmt]);
        g_locked   = true;
        g_baud     = g_fixedBaud;           // the bit time follows in feed()
    }
}

void     setFixedBaud(uint32_t baud, bool learnFrame) { g_fixedBaud = baud; g_fixedLearn = baud && learnFrame; g_fixedFmt = 5; }
bool     setFixedFrame(uint8_t dataBits, char parity, uint8_t stopBits) {
    uint8_t par = parity == 'E' ? 1 : parity == 'O' ? 2 : 0;
    for (uint8_t i = 0; i < NCAND; i++)
        if (CAND[i].data == dataBits && CAND[i].par == par && CAND[i].stop == stopBits) {
            g_fixedFmt = i;
            g_fixedLearn = false;
            return true;
        }
    return false;
}
bool     isStandard(uint32_t baud) {
    for (uint8_t i = 0; i < sizeof(STD_BAUD) / sizeof(STD_BAUD[0]); i++) if (STD_BAUD[i] == baud) return true;
    return false;
}
uint32_t fixedBaud() { return g_fixedBaud; }

void reset() {
    relearn();
    g_markN = 0; g_byteN = 0;
    v_markN = 0; v_byteN = 0;
    g_lo = 4095; g_hi = 0;
    g_haveLevels = false;
    g_thManual = 0;
}

void setThreshold(uint16_t counts) {
    g_thManual = counts;
    if (counts)            g_th = counts;
    else if (g_haveLevels) g_th = (uint16_t)((g_lo + g_hi) >> 1);    // back to the middle at once
}
uint16_t manualThreshold() { return g_thManual; }
uint16_t zeroCounts() { return ADC_ZERO; }

void setInverted(bool inv) { g_inverted = inv; }
void setZeroCross(bool on) { g_zeroCross = on; }

static bool g_breaks;
void setBreaks(bool on) { g_breaks = on; }
bool inverted() { return g_inverted; }
void noteOverrun() { g_over++; }
void clearCounts() { g_bytes = g_ferr = g_perr = g_over = g_drop = g_framesAll = 0; g_bytesDecided = 0; g_edgeOn = g_edgeOff = 0; }

int available() { return (int)((g_head - g_tail) & FIFO_MASK); }

int read() {
    if (g_head == g_tail) return -1;
    uint16_t b = g_fifo[g_tail];
    g_tail = (uint16_t)((g_tail + 1) & FIFO_MASK);
    return b;
}

T232_RAM static void offerRun(uint32_t len) {
    if (len == 0 || len > 60000u) return;
    uint16_t v = (uint16_t)len;
    for (uint8_t i = 0; i < 8; i++) {
        if (v < g_shortest[i]) { uint16_t t = g_shortest[i]; g_shortest[i] = v; v = t; }
    }
    g_runCount++;

    // Once the bit time has been pulled onto a standard speed it is a
    // fraction of a sample better than any whole run length, so a new
    // estimate replaces it only if the two really disagree.
    if (g_runCount >= 24 && g_shortest[4] != 0xFFFF) {
        uint32_t bit = g_shortest[4];
        if (bit >= 2) {
            uint32_t q = (bit << 8) / g_div;
            uint32_t d = q > g_bitQ8 ? q - g_bitQ8 : g_bitQ8 - q;
            if (!g_locked || d * 8u > g_bitQ8) g_bitQ8 = q;
            g_locked  = true;
            g_assumed = false;
        }
    }

    // Start the measurement again every so often. The set only ever shrinks,
    // so a single glitch early on would otherwise hold the estimate too short
    // for as long as the instrument stayed on.
    if (g_runCount >= 512) {
        for (uint8_t i = 0; i < 8; i++) g_shortest[i] = 0xFFFF;
        g_runCount = 0;
    }
}

// The standard speed a measured bit time (in 1/256 samples) stands for, the
// closest one, or 0. A run is a whole number of samples, so the measure is
// out by up to a sample: eight per cent was allowed, which at ten samples a
// bit is less than that. 57600 at 500 kS/s is 8.68 samples a bit and its
// shortest runs are 8, 115200 at 1.25 MS/s is 10.85 and they are 10; both
// were taken for 62500 and 125000 (2026-10-26). So a sample either way is
// allowed too. The closest two standard speeds are half as far again apart,
// which even at four samples a bit is more than a sample.
T232_RAM static uint32_t standardFor(uint32_t sampleHz, uint32_t bitQ8) {
    uint32_t best = 0, bestD = 0xFFFFFFFFu;
    for (uint8_t i = 0; i < sizeof(STD_BAUD) / sizeof(STD_BAUD[0]); i++) {
        uint32_t s   = STD_BAUD[i];
        uint32_t q   = (sampleHz << 8) / s;
        uint32_t d   = bitQ8 > q ? bitQ8 - q : q - bitQ8;
        uint32_t tol = q * 2u / 25u;
        if (tol < 256u) tol = 256u;
        if (d <= tol && d < bestD) { best = s; bestD = d; }
    }
    return best;
}

T232_RAM static void snapBaud(uint32_t sampleHz) {
    if (!g_locked || g_bitQ8 == 0) { g_baud = 0; return; }
    uint32_t s = standardFor(sampleHz, g_bitQ8);
    if (s) {
        g_baud  = s;
        g_bitQ8 = (uint32_t)((sampleHz << 8) / s);
    } else {
        g_baud = (uint32_t)((sampleHz << 8) / g_bitQ8);
    }
}

// Extract the data of one frame under a given candidate, or return -1 if the
// frame contradicts it.
T232_RAM static int16_t tryCand(const Cand& c, uint16_t bits, uint8_t have) {
    uint8_t need = candBits(c);
    if (have < need) return -1;

    uint8_t data = 0, ones = 0;
    for (uint8_t i = 0; i < c.data; i++) {
        if (bits & (1u << i)) { data |= (uint8_t)(1u << i); ones++; }
    }
    uint8_t at = c.data;
    if (c.par) {
        if (bits & (1u << at)) ones++;
        at++;
        // even parity wants an even count over data and parity together
        if (c.par == 1 && (ones & 1)) return -1;
        if (c.par == 2 && !(ones & 1)) return -1;
    }
    for (uint8_t i = 0; i < c.stop; i++) {
        if (!(bits & (1u << (at + i)))) return -1;    // a stop bit must be mark
    }
    return (int16_t)data;
}

// While the shape is being learnt a frame is read with a window for the
// shortest shapes still standing (9 bits at first: 8N1, 7E1). On 8E1 a
// character whose parity bit is 0 fits none of them, and it was lost (on 8E1
// "<" and "e", on 8O1 ">"). Such a frame is kept instead, and read again with
// the shape the next frame holds to, as far as its bits go (a model of this
// on the PC gave the whole text on 8N1, 8E1, 8O1, 7E1 and 8N2).

T232_RAM static int16_t tryCandPartial(const Cand& c, uint16_t bits, uint8_t have) {
    if (have < c.data) return -1;
    uint8_t data = 0, ones = 0;
    for (uint8_t i = 0; i < c.data; i++)
        if (bits & (1u << i)) { data |= (uint8_t)(1u << i); ones++; }
    uint8_t at = c.data;
    if (c.par && at < have) {
        if (bits & (1u << at)) ones++;
        if (c.par == 1 && (ones & 1)) return -1;
        if (c.par == 2 && !(ones & 1)) return -1;
    }
    if (c.par) at++;
    for (uint8_t i = 0; i < c.stop && at + i < have; i++)
        if (!(bits & (1u << (at + i)))) return -1;
    return (int16_t)data;
}

// The kept runs read with one shape, as scan() reads the line: a start bit at
// each edge into space after the last frame's last bit, its bits taken at
// the same samples scan() takes them. Runs alternate, the first in space.
// lastRun: the run under way, after the kept ones. Returns the frames that
// contradict the shape; *frames, all of them; with put, the characters go
// out. A frame the kept line ends in the middle of is left to scan().
static uint16_t logReadAs(uint8_t ci, uint32_t lastRun, bool put, uint16_t* frames) {
    const Cand& c = CAND[ci];
    const uint8_t nb = candBits(c);
    const uint32_t q = g_bitQ8, q15 = q + (q >> 1);
    uint32_t total = lastRun;
    for (uint16_t k = 0; k < g_logN; k++) total += g_log[k];
    uint16_t bad = 0, n = 0;
    uint16_t k = 0;                     // the run the cursor is in
    uint32_t ks = 0;                    // where it starts
    uint32_t from = 0;                  // a start bit is looked for from here
    for (;;) {
        // the next run in space (even) that starts at or after `from`
        while (k <= g_logN && (ks < from || (k & 1))) {
            if (k == g_logN) { k++; break; }
            ks += g_log[k++];
        }
        if (k > g_logN) break;
        uint32_t start = ks;
        uint32_t last = start + ((q15 + (uint32_t)(nb - 1) * q + 255) >> 8) - 1;
        if (last >= total) break;       // not all here yet
        uint16_t bits = 0;
        uint16_t j = k; uint32_t js = ks;
        for (uint8_t b = 0; b < nb; b++) {
            uint32_t t = start + ((q15 + (uint32_t)b * q + 255) >> 8) - 1;
            while (j < g_logN && js + g_log[j] <= t) js += g_log[j++];
            if (j & 1) bits |= (uint16_t)(1u << b);     // odd runs are mark
        }
        n++;
        int16_t v = tryCand(c, bits, nb);
        if (v < 0) bad++;
        else if (put) pushByte((uint8_t)v);
        from = last + 1;
    }
    if (frames) *frames = n;
    return bad;
}

// Puts out what was kept. Every shape is tried on it, not only those learning
// left standing: on the instrument, now and then (1 in 40 at 9600, COM6,
// 2026-12-13), learning on clean 8N1 text was left with 8E2 alone, and the
// text came out as rubbish; read with 8N1 the kept line has no error at all,
// with 8E2 its frames run off the boundaries. So, before the decision, the
// shape that reads it with the fewest errors (the preferred one of those that
// tie, as learning prefers them). After it, the one decided: taking instead
// one that read the kept line with fewer errors turned 7E1, 7O1, 7E2 and 7N2
// into 8N1, 8N2, 8O1 in matrix.py, where reading starts in the middle of a
// message and the first frames are wrong under every shape.
static void logRead(uint32_t lastRun) {
    if (!g_logOn) return;
    uint8_t  best = 0xFF;
    uint16_t bestBad = 0xFFFF;
    for (uint8_t i = 0; i < NCAND && !g_decided; i++) {
        uint16_t fr = 0, bad = logReadAs(i, lastRun, false, &fr);
        if (fr && bad < bestBad) { bestBad = bad; best = i; }
    }
    uint8_t ci = g_fmtIdx;
    if (best != 0xFF && !g_decided) ci = best;
    g_fmtIdx = ci;                      // what the characters were read as (before the decision: the best guess shown)
    uint16_t fr = 0;
    g_ferr += logReadAs(ci, lastRun, true, &fr);
    g_logOn = false;
    g_logN = 0;
}

// The line at rest for twenty bits with runs kept: the message is over before
// the shape was decided (a short one, a scanned barcode). Read now.
static void logRest() {
    if (g_logOn && !g_inFrame && g_one && g_bitQ8 && (g_runLen << 8) >= 20u * g_bitQ8)
        if (!tryHarmonic(g_runLen)) logRead(g_runLen);
}

// The kept runs on the grid of bit q: each within a quarter bit of a whole
// number of bits (pauses over twelve bits left out), one in eight off at most.
// Under four samples a bit a run is out by too much of a bit to tell.
static bool logOnGrid(uint32_t q) {
    if (q < 1024) return true;
    uint16_t on = 0, off = 0;
    for (uint16_t k = 0; k < g_logN; k++) {
        uint32_t r = (uint32_t)g_log[k] << 8, m = (r + q / 2) / q;
        if (m > 12) continue;
        uint32_t e = m * q > r ? m * q - r : r - m * q;
        if (m && e * 4u <= q) on++; else off++;
    }
    return on && (uint32_t)off * 8u <= on + off;
}

// Learning failed, or the message ended before it was done: the kept line is
// read at the bit, a half and a third of it. If exactly one of them reads it
// clean and that is not the bit itself, it is the bit (with two, a harmonic:
// left as it is). Clean: the runs on the bit's grid, and eight frames or more,
// one bad in eight at most, under any shape. Not with the speed given.
static bool tryHarmonic(uint32_t lastRun) {
    if (g_fixedBaud || g_div != 1 || !g_logOn || g_reviewing || g_logN < 24) return false;
    const uint32_t q0 = g_bitQ8;
    uint8_t pass = 0, div = 0;
    for (uint8_t d = 1; d <= 3; d++) {
        g_bitQ8 = q0 / d;
        if (g_bitQ8 < 512) continue;        // under two samples a bit
        if (!logOnGrid(g_bitQ8)) continue;  // edges between the bits: not this one
        for (uint8_t i = 0; i < NCAND; i++) {
            uint16_t fr = 0, bad = logReadAs(i, lastRun, false, &fr);
            if (fr >= 8 && (uint32_t)bad * 8u <= fr) { pass++; div = d; break; }
        }
    }
    g_bitQ8 = q0;
#ifdef HOST_TEST
    if (getenv("RS232_TRACE")) printf("harmonic: runs %u pass %u div %u\n", g_logN, pass, div);
#endif
    if (pass != 1 || div == 1) return false;
    g_div = div;
    g_bitQ8 = q0 / div;
    g_excluded = 0;
    relearnFormat();
    logRead(lastRun);                       // the kept line, read at the new bit with its best shape
    return true;
}

T232_RAM static void finishFrame() {
    if (!g_reviewing) g_framesAll++;
    if (!g_decided) {
        // strike out every candidate this character contradicts
        // A candidate longer than what was captured is neither confirmed nor
        // struck out: there is nothing to judge it on yet.
        bool longer = false;                 // shapes alive that this window cannot judge
        uint16_t still = 0;
        // Two contradictions are forgiven: learning that starts in the middle
        // of characters back to back takes a wrong start bit or two before it
        // falls in step, and that struck out 7O1 on clean 7O1 text (the sigrok
        // capture hello_world_7o1_115200) and 7E1 on 7E1 text (test/host,
        // matrix.py), leaving 8N1, which neither ever contradicts. A wrong
        // shape fails half its frames or more, and still dies within a few.
        // While longer shapes are tried (g_probe), only they are judged: the
        // window, longer than the frame of a shorter one, misreads the frames
        // that follow it, and that is not their fault.
        for (uint8_t i = 0; i < NCAND; i++) {
            if (!(g_alive & (1u << i))) continue;
            if (g_probe && !(g_probe & (1u << i))) { still |= (uint16_t)(1u << i); continue; }
            if (candBits(CAND[i]) > g_frameBitN) { still |= (uint16_t)(1u << i); longer = true; continue; }
            if (tryCand(CAND[i], g_frameBits, g_frameBitN) >= 0) {
                if (g_streak[i] < 255) g_streak[i]++;
                still |= (uint16_t)(1u << i);
            } else {
                g_streak[i] = 0;
                if (++g_fails[i] < 3) still |= (uint16_t)(1u << i);
            }
        }
        if (g_probe && !(still & g_probe)) {
            // The longer shape failed. Its window has misread the frames after
            // each of its own, so learning starts again from the top, the
            // others all standing, that one out (taking up again where it was,
            // four frames on, 8N1 binary back to back came out 7E2 or not
            // serial at all: matrix.py).
            if (tryHarmonic(g_runNow)) { g_inFrame = false; g_frameStart = -1; return; }
            g_excluded |= g_probe;
            relearnFormat();
            g_inFrame = false;
            g_frameStart = -1;
            return;
        }
        if (!still) {
            // Every shape struck out: learning fell out of step (7N1 binary
            // back to back at 19200 was left with 8O2 alone, failing frame
            // after frame and never settled: matrix.py). From the top again.
            if (tryHarmonic(g_runNow)) { g_inFrame = false; g_frameStart = -1; return; }
            g_div = 1;                       // a divided bit that fails too: the line changed, the next estimate as it comes
            g_excluded = 0;
            relearnFormat();
            g_inFrame = false;
            g_frameStart = -1;
            return;
        }
        g_alive = still;
        if (g_framesSeen < 255) g_framesSeen++;

        // Two different questions, and answering both with one candidate is
        // what went wrong twice over. The window must follow the SHORTEST
        // candidate still standing, because a window longer than the frame
        // eats the next character's start bit and every frame after it is
        // read off its boundary. What gets reported must be the most
        // preferred candidate that has actually been judged: one too long
        // for the window has never been tested at all, and reporting it
        // would be reporting a guess nothing has yet contradicted.
        uint8_t shortest = 0xFF;
        uint8_t best = 0xFF;
        for (uint8_t i = 0; i < NCAND; i++) {
            if (!(g_alive & (1u << i))) continue;
            uint8_t cb = candBits(CAND[i]);
            if (cb < shortest) shortest = cb;
            if (best == 0xFF && cb <= g_frameBitN) best = i;
        }
        if (best != 0xFF) g_fmtIdx = best;
        int16_t v = (candBits(CAND[g_fmtIdx]) <= g_frameBitN)
                  ? tryCand(CAND[g_fmtIdx], g_frameBits, g_frameBitN) : -1;
        if (v >= 0) {
            if (g_pend) {                    // the first frame, read with this shape as far as it goes
                int16_t pv = tryCandPartial(CAND[g_fmtIdx], g_pendBits, g_pendN);
                if (pv >= 0) { if (!g_logOn) pushByte((uint8_t)pv); }
                else if (!g_logOn) g_ferr++;
                g_pend = false;
            }
            if (!g_logOn) pushByte((uint8_t)v);     // kept runs: read again once decided
            if (g_frameStart >= 0 && g_byteN < BYTES_MAX) {
                g_byteAt[g_byteN]  = (uint16_t)g_frameStart;
                g_byteVal[g_byteN] = (uint8_t)v;
                g_byteN++;
            }
        } else if (longer) {
            // too short a window for a shape still standing: kept for the next
            // frame (the one kept before, if any, was not a character)
            if (g_pend && !g_logOn) g_ferr++;
            g_pend = true;
            g_pendBits = g_frameBits;
            g_pendN = g_frameBitN;
        } else {
            if (g_pend) { g_pend = false; if (!g_logOn) g_ferr++; }   // two in a row: neither is a character
            if (!g_logOn) g_ferr++;             // kept runs: counted when read again
        }

        // Follow the current best guess straight away rather than waiting
        // for the answer. On back to back traffic a window longer than the
        // frame runs into the next character and every frame after it is
        // read off its proper boundary, which strikes out the right
        // candidate and leaves the loosest one standing. If the length is
        // wrong the stop bits stop landing on mark, that candidate dies, and
        // the next one brings its own length with it.
        uint8_t probeBits = 0;
        for (uint8_t i = 0; i < NCAND; i++)
            if (g_probe & (1u << i)) { probeBits = candBits(CAND[i]); break; }
        g_wantBits = probeBits ? probeBits : (shortest == 0xFF) ? 9 : shortest;
        // Before settling: a shape preferred to the one found (a parity in
        // it) that is longer than the window has never been judged. 8O1 with
        // its top bit always 1 was read 7N1 at 19200, 8O1 never looked at
        // (matrix.py). So it is tried, with its own window, for six frames;
        // failing, it is out, and the shorter ones are taken up again.
        // All the shapes of one length are tried at once (8E1 and 8O1 on 8N1
        // binary): one after the other, each failure starting learning over,
        // took the time AprecID gives a line (matrix.py, 19200 with pauses).
        if (g_framesSeen >= LEARN_FRAMES && best != 0xFF && !g_probe) {
            uint8_t len = 0xFF;
            for (uint8_t i = 0; i < best; i++)
                if ((g_alive & (1u << i)) && candBits(CAND[i]) > g_frameBitN && candBits(CAND[i]) < len)
                    len = candBits(CAND[i]);
            if (len != 0xFF) {
                for (uint8_t i = 0; i < best; i++)
                    if ((g_alive & (1u << i)) && candBits(CAND[i]) == len) g_probe |= (uint16_t)(1u << i);
                g_wantBits = len;
                g_framesSeen = LEARN_FRAMES - 6;
            }
        }
        if (g_probe && best != 0xFF && (g_probe & (1u << best)) && g_framesSeen >= LEARN_FRAMES) g_probe = 0;   // six frames held
#ifdef HOST_TEST
        if (getenv("RS232_TRACE"))
            printf("learn: seen %u alive %03x excl %03x best %d probe %03x want %u bits %03x/%u\n", g_framesSeen,
                   g_alive, g_excluded, best == 0xFF ? -1 : best, g_probe, g_wantBits, g_frameBits, g_frameBitN);
#endif
        // Settled only on a shape that has held eight frames in a row: with
        // two contradictions forgiven, 7O1 on 8N1 binary (its parity right
        // half the time) lived long enough to be taken, and the reading that
        // followed was not serial (matrix.py). Eight in a row by chance: 1 in 256.
        if (g_framesSeen >= LEARN_FRAMES && best != 0xFF && !g_probe && g_streak[best] >= 8) {
            g_decided = true;
            // what was kept goes out first, as read before the decision: AprecID
            // counts the frames read after it from g_bytesDecided, and with the
            // kept ones among them it stopped reading too soon to see two stop
            // bits (8N2 read 8N1, matrix.py)
            if (g_logOn && !g_reviewing) logRead(g_runNow);
            g_bytesDecided = g_bytes;
            // What went wrong while the speed and the shape were still being
            // worked out says nothing about the line: 200 'U's ahead of clean
            // text at 115200 left P12 standing (2026-10-26). From here on an
            // error count means errors.
            g_ferr = g_perr = g_over = g_drop = 0;
            g_edgeOn = g_edgeOff = 0;
            g_gap0 = g_gap1 = 0; g_lastEnd = 0;
        }
    } else {
        int16_t v = tryCand(CAND[g_fmtIdx], g_frameBits, g_frameBitN);
        if (v >= 0) {
            g_lastEnd = g_nowAbs ? g_nowAbs : 1;    // the middle of its stop: the gap to the next start counts from here
            pushByte((uint8_t)v);
            if (g_frameStart >= 0 && g_byteN < BYTES_MAX) {
                g_byteAt[g_byteN]  = (uint16_t)g_frameStart;
                g_byteVal[g_byteN] = (uint8_t)v;
                g_byteN++;
            }
        } else {
            // tell a bad stop bit from a bad parity, they mean different things
            const Cand& c = CAND[g_fmtIdx];
            uint8_t at = (uint8_t)(c.data + (c.par ? 1 : 0));
            bool stopOk = true;
            for (uint8_t i = 0; i < c.stop; i++)
                if (!(g_frameBits & (1u << (at + i)))) stopOk = false;
            if (g_breaks && !g_frameBits) {
                pushByte(BREAK);                // every bit dominant: a LIN break, not an error
                g_inFrame = false;
                g_frameStart = -1;
                return;
            }
            if (stopOk) g_perr++; else g_ferr++;
            g_chkBad++;
        }
        // A shape can be settled on wrongly, from a dozen characters that
        // were not characters. Nothing used to undo that. Now a settled
        // shape that goes on failing half the time is thrown out and worked
        // out again from what is actually arriving.
        if (++g_chkN >= 16) {
            if (g_chkBad >= 8 && (!g_fixedBaud || g_fixedLearn) && !g_reviewing) relearnFormat();
            g_chkN = 0; g_chkBad = 0;
        }
    }
    g_inFrame = false;
    g_frameStart = -1;
}

T232_RAM static bool looksLikeTraffic(const uint16_t* s, uint16_t n, uint16_t lo, uint16_t hi) {
    if (hi < lo) return false;
    uint16_t span = (uint16_t)(hi - lo);
    if (span < MIN_SPAN) return false;
    if (g_inverted && g_zeroCross
        && !((uint16_t)(lo + ZERO_MARGIN) < ADC_ZERO && hi > (uint16_t)(ADC_ZERO + ZERO_MARGIN)))
        return false;

    uint16_t upper = (uint16_t)(hi - span / 3u);
    uint16_t lower = (uint16_t)(lo + span / 3u);
    uint16_t runHi = 0, runLo = 0, bestHi = 0, bestLo = 0;
    for (uint16_t i = 0; i < n; i++) {
        uint16_t v = s[i] & 0x0FFF;
        if (v >= upper)      { runLo = 0; if (++runHi > bestHi) bestHi = runHi; }
        else if (v <= lower) { runHi = 0; if (++runLo > bestLo) bestLo = runLo; }
        else                 { runHi = 0; runLo = 0; }
    }
    return bestHi >= PLATEAU && bestLo >= PLATEAU;
}

// One pass over a block. `learn` offers the run lengths to the speed
// estimate, `decode` lets frames start. They are apart because the block in
// which the speed is first found is gone over twice: once to find it, and
// again from the top to read the characters that went by before it was known.
//
// Most samples are neither an edge nor the middle of a bit, and nothing
// happens on them but the run growing and the bit clock running down. So they
// are gone over in a tight loop that only looks for the next sample to cross
// the hysteresis, and stops at the next bit to be taken; every sample still
// counts as before. The state lives in locals for the pass (offerRun() and
// finishFrame() see none of it). At 1.25 MS/s a half had to be scanned in
// under 200 000 cycles and took up to 116 000 sample by sample (2026-10-26).
T232_RAM static void scan(const uint16_t* s, uint16_t n, bool learn, bool decode) {
    const uint16_t up   = (uint16_t)(g_th + g_hyst);
    const uint16_t down = (uint16_t)(g_th - g_hyst);
    const bool     inv  = g_inverted;
    bool     rawHigh = g_rawHigh;
    bool     cur     = g_one;
    uint32_t run     = g_runLen;
    int32_t  phase   = g_phaseQ8;

    uint16_t i = 0;
    while (i < n) {
        // how far the tight loop may go: in a frame, not past the next bit
        bool     inFrame = decode && g_inFrame;
        uint16_t lim = n;
        if (inFrame) {
            int32_t m = (phase + 255) >> 8;     // samples to the next bit, this one counted
            uint32_t l = (uint32_t)i + (uint32_t)(m > 1 ? m - 1 : 0);
            if (l < lim) lim = (uint16_t)l;
        }
        uint16_t j = i;
        if (rawHigh) {
            // goes low only below `down` (and not above `up`)
            while (j < lim) { uint16_t v = s[j] & 0x0FFF; if (v < down && v <= up) break; j++; }
        } else {
            while (j < lim && (uint16_t)(s[j] & 0x0FFF) <= up) j++;
        }
        if (j != i) {
            run += (uint32_t)(j - i);
            if (inFrame) phase -= 256 * (int32_t)(j - i);
            i = j;
            if (i >= n) break;
        }

        uint16_t v = s[i] & 0x0FFF;
        if (v > up)        rawHigh = true;
        else if (v < down) rawHigh = false;
        bool one = inv ? !rawHigh : rawHigh;

        if (one != cur) {
            if (learn) offerRun(run);
            if (decode && g_logOn && !g_reviewing) {
                g_log[g_logN++] = run < 0xFFFF ? (uint16_t)run : 0xFFFF;
                if (g_logN == LOG_MAX) logRead(0);   // no more room: read what is kept, and on
            }
            run = 0;
            // An edge in a frame, once the shape is settled: on a boundary the
            // next bit's middle is half a bit away. Off by more than a quarter
            // of a bit, it is not a serial line's edge at this speed.
            if (decode && g_inFrame && g_decided) {
                int32_t d = phase - (int32_t)(g_bitQ8 >> 1);
                if (d < 0) d = -d;
                if (d > (int32_t)(g_bitQ8 >> 2)) g_edgeOff++;
                else                             g_edgeOn++;
            }
            if (decode && !g_inFrame && cur && !one && g_locked) {
                if (g_lastEnd) {                // how long after the last frame's stop
                    uint32_t d = g_blkBase + i - g_lastEnd;
                    if (d < 65536u) {
                        uint32_t dq = d << 8;
                        if (dq < g_bitQ8)           { if (g_gap0 < 0xFFFF) g_gap0++; }
                        else if (dq < 2u * g_bitQ8) { if (g_gap1 < 0xFFFF) g_gap1++; }
                    }
                    g_lastEnd = 0;
                }
                if (!g_decided && !g_logOn && !g_reviewing) { g_logOn = true; g_logN = 0; }
                g_inFrame      = true;
                g_frameStart = (int32_t)i;
                if (g_firstStart < 0) g_firstStart = (int32_t)i;
                phase        = (int32_t)(g_bitQ8 + (g_bitQ8 >> 1));
                g_frameBitN         = 0;
                g_frameBits      = 0;
            }
            cur = one;
        }
        run++;

        if (decode && g_inFrame) {
            phase -= 256;
            if (phase <= 0) {
                if (g_markN < MARKS_MAX) g_marks[g_markN++] = i;
                if (one) g_frameBits |= (uint16_t)(1u << g_frameBitN);
                g_frameBitN++;
                phase += (int32_t)g_bitQ8;

                if (g_frameBitN >= g_wantBits) { g_nowAbs = g_blkBase + i; g_runNow = run; finishFrame(); }
            }
        }
        i++;
    }
    g_rawHigh = rawHigh;
    g_one     = cur;
    g_runLen     = run;
    g_phaseQ8 = phase;
}

// A short message, a scanned barcode say, is over before two dozen runs have
// gone by. So the speed is also taken early, from the second shortest run of
// as few as eight, but only if that lands on a standard speed; the fuller
// estimate in offerRun() takes over once there is enough to go on.
T232_RAM static void earlyLock(uint32_t sampleHz) {
    if ((g_locked && !g_assumed) || g_runCount < 8) return;
    uint16_t bit = g_shortest[1];
    if (bit == 0xFFFF || bit < 2) return;
    if (!standardFor(sampleHz, ((uint32_t)bit << 8) / g_div)) return;
    uint32_t q = ((uint32_t)bit << 8) / g_div;
    uint32_t d = q > g_bitQ8 ? q - g_bitQ8 : g_bitQ8 - q;
    if (!g_locked || d * 8u > g_bitQ8) g_bitQ8 = q;    // else the guess was right
    g_locked  = true;
    g_assumed = false;
}

T232_RAM void feed(const uint16_t* s, uint16_t n, uint32_t sampleHz) {
    if (!s || n == 0) return;
    uint16_t lo = 4095, hi = 0;
    for (uint16_t i = 0; i < n; i++) {
        uint16_t v = s[i] & 0x0FFF;
        if (v < lo) lo = v;
        if (v > hi) hi = v;
    }
    feed(s, n, sampleHz, lo, hi);
}

T232_RAM void feed(const uint16_t* s, uint16_t n, uint32_t sampleHz, uint16_t lo, uint16_t hi) {
    if (!s || n == 0) return;
    g_blkLo = lo;
    g_blkHi = hi;

    // The two levels are an envelope that is held, not an average of what
    // each block happens to contain. A line spends most of its time at rest,
    // and an average over blocks of nothing but rest closes in on the noise
    // around the mark level: the threshold then sits inside that noise, every
    // wiggle reads as an edge, and the speed and the frames are made of them.
    // So a block only moves the levels if it has a real swing in it; it moves
    // them outward at once, so that a message is split correctly from its
    // first block, and inward slowly.
    // Once there are levels, a block moves them only if it goes across the
    // threshold, both ways: a character always does. Some TTL sources, at
    // rest, put bumps on the line that pass for traffic but stay on one side
    // of it; taken in, they drew both levels slowly together round the bumps,
    // and the automatic threshold with them.
    // A block whose two levels are the ones already followed, within an
    // eighth of the swing, is more of the same traffic: going over it again
    // to tell traffic from bumps (47 000 cycles a half at 1.25 MS/s) would
    // only say so.
    bool across = !g_haveLevels || (lo < g_th && hi > g_th);
    uint16_t tol = g_haveLevels && g_hi > g_lo ? (uint16_t)((g_hi - g_lo) >> 3) : 0;
    bool known = g_haveLevels && tol
              && lo + tol >= g_lo && lo <= g_lo + tol
              && hi + tol >= g_hi && hi <= g_hi + tol;
    if (across && (known || looksLikeTraffic(s, n, lo, hi))) {
        if (!g_haveLevels) { g_lo = lo; g_hi = hi; g_haveLevels = true; }
        else if (!g_fixedBaud && (uint32_t)(hi - lo) > 2u * (uint32_t)(g_hi - g_lo)) {
            // A swing more than twice what was being followed is another
            // signal, not more of the same; whatever was learnt from the
            // smaller one is not about this.
            relearn();
            g_lo = lo; g_hi = hi;
        }
        else {
            g_lo = lo < g_lo ? lo : (uint16_t)((7u * g_lo + lo + 7u) >> 3);
            g_hi = hi > g_hi ? hi : (uint16_t)((7u * g_hi + hi) >> 3);
        }
    }

    g_markN = 0;
    g_byteN = 0;
    g_frameStart = -1;                      // a frame under way began earlier
    g_firstStart = -1;

    if (!g_haveLevels && !g_thManual) return;   // nothing to split on yet

    g_blkBase = g_sampleNow;                // where this block lies on the line's own count
    g_sampleNow += n;
    uint16_t span = (g_haveLevels && g_hi > g_lo) ? (uint16_t)(g_hi - g_lo) : 0;
    g_th   = g_thManual ? g_thManual : (uint16_t)((g_lo + g_hi) >> 1);
    g_hyst = (uint16_t)(span >> 3);
    if (g_hyst < 8) g_hyst = 8;

    if (g_fixedBaud) {
        g_bitQ8  = (uint32_t)((sampleHz << 8) / g_fixedBaud);
        g_baud   = g_fixedBaud;
        g_locked = true;
        scan(s, n, false, true);
        logRest();
        return;
    }

    // With the speed measured, one pass does both jobs. Until then the block
    // is gone over twice: first only to measure, then, with the measurement
    // or failing that the 9600 guess, from the top again to read it. The
    // first pass leaves a frame carried over from the block before alone.
    bool measured = g_locked && !g_assumed;
    if (measured) {
        scan(s, n, true, true);
        snapBaud(sampleHz);
        logRest();
        return;
    }

    bool     one0 = g_one, raw0 = g_rawHigh;
    uint32_t run0 = g_runLen;

    scan(s, n, true, false);
    earlyLock(sampleHz);
    if (!g_locked) {
        g_bitQ8   = (uint32_t)((sampleHz << 8) / DEFAULT_BAUD);
        g_locked  = true;
        g_assumed = true;
    }
    snapBaud(sampleHz);

    g_one = one0; g_rawHigh = raw0; g_runLen = run0;
    scan(s, n, false, true);
    logRest();
}

Stats stats() {
    Stats st;
    if (g_haveLevels) { st.lo = g_lo; st.hi = g_hi; st.threshold = g_th; }
    else {
        st.lo = g_blkLo; st.hi = g_blkHi;
        st.threshold = (uint16_t)((g_blkLo + g_blkHi) >> 1);
    }
    if (g_thManual) st.threshold = g_thManual;
    st.baud = g_baud; st.bitSamples = g_bitQ8;
    st.bytes = g_bytes; st.framingErrors = g_ferr; st.frames = g_framesAll;
    st.parityErrors = g_perr; st.overruns = g_over; st.dropped = g_drop;
    st.locked = g_locked;
    st.levels = g_haveLevels;
    st.edgesOn = g_edgeOn; st.edgesOff = g_edgeOff;
    return st;
}

Format format() {
    Format f;
    const Cand& c = CAND[g_fmtIdx];
    f.dataBits   = c.data;
    f.parity     = c.par == 0 ? 'N' : (c.par == 1 ? 'E' : 'O');
    f.stopBits   = c.stop;
    // A second stop, from the gaps: at least six characters back to back a
    // bit and a half after the stop's middle, and none half a bit after.
    if (c.stop == 1 && g_decided && g_gap1 >= 6 && g_gap0 == 0) f.stopBits = 2;
    f.decided    = g_decided;
    f.bytesAt    = g_bytesDecided;
    f.framesSeen = g_framesSeen;
    return f;
}

void latchView() {
    v_markN = g_markN;
    memcpy(v_marks, g_marks, (size_t)g_markN * sizeof(g_marks[0]));
    v_byteN = g_byteN;
    memcpy(v_byteAt,  g_byteAt,  (size_t)g_byteN * sizeof(g_byteAt[0]));
    memcpy(v_byteVal, g_byteVal, (size_t)g_byteN);
}

int32_t firstStart() { return g_firstStart; }

void levelsFrom(const uint16_t* s, uint16_t n) {
    uint16_t lo = 0x0FFF, hi = 0;
    for (uint16_t i = 0; i < n; i++) {
        uint16_t v = s[i] & 0x0FFF;
        if (v < lo) lo = v;
        if (v > hi) hi = v;
    }
    if (hi < lo || hi - lo < MIN_SPAN) return;
    g_lo = lo; g_hi = hi; g_haveLevels = true;
    if (!g_thManual) g_th = (uint16_t)((lo + hi) >> 1);
    g_hyst = (uint16_t)((hi - lo) >> 3);
    if (g_hyst < 8) g_hyst = 8;
}

uint16_t review(const uint16_t* s, uint16_t n, uint8_t maxBytes) {
    v_markN = 0; v_byteN = 0;
    if (!s || n == 0 || (!g_haveLevels && !g_thManual) || !g_locked || g_bitQ8 == 0) return n;

    // The characters in here have been through feed() once already, so the
    // queue and the counts are put back as they were found.
    uint16_t head = g_head;
    uint32_t bytes = g_bytes, ferr = g_ferr, perr = g_perr, drop = g_drop;

    g_inFrame = false; g_frameBitN = 0; g_frameBits = 0; g_frameStart = -1;
    g_one = true; g_rawHigh = !g_inverted; g_runLen = 0;
    g_markN = 0; g_byteN = 0;
    // A capture taken while the frame is still being learnt is read with the
    // best guess as if it were decided: read through learning, with its
    // windows, it lost characters ("Areciome" on the simulated message,
    // 2026-12-13), and it moved learning on with frames already seen. All that
    // reading as decided touches is put back after.
    bool     decided = g_decided;
    uint8_t  want = g_wantBits, chkN = g_chkN, chkBad = g_chkBad;
    uint32_t lastEnd = g_lastEnd, edgeOn = g_edgeOn, edgeOff = g_edgeOff;
    uint16_t gap0 = g_gap0, gap1 = g_gap1;
    if (!g_decided) { g_decided = true; g_wantBits = candBits(CAND[g_fmtIdx]); }
    g_reviewing = true;
    scan(s, n, false, true);
    g_reviewing = false;
    g_decided = decided; g_wantBits = want; g_chkN = chkN; g_chkBad = chkBad;
    g_lastEnd = lastEnd; g_edgeOn = edgeOn; g_edgeOff = edgeOff; g_gap0 = gap0; g_gap1 = gap1;
    g_inFrame = false; g_frameStart = -1;
    g_one = true; g_rawHigh = !g_inverted; g_runLen = 0;

    g_head = head;
    g_bytes = bytes; g_ferr = ferr; g_perr = perr; g_drop = drop;

    // From the first start bit: maxBytes frames, start bit included, and one
    // bit of rest after the last so that its stop bit is seen to end.
    uint32_t shown = n;
    if (g_byteN) {
        uint32_t frameBits = (uint32_t)candBits(CAND[g_fmtIdx]) + 1u;
        shown = g_byteAt[0] + (((uint32_t)maxBytes * frameBits + 1u) * g_bitQ8 >> 8);
        if (shown > n) shown = n;
    }

    while (g_byteN && (g_byteN > maxBytes || g_byteAt[g_byteN - 1] >= shown)) g_byteN--;
    while (g_markN && g_marks[g_markN - 1] >= shown) g_markN--;
    latchView();
    g_markN = 0; g_byteN = 0;
    return (uint16_t)shown;
}

char* stateJson(char* p) {
    p += sprintf(p, "\"decided\":%u,\"fmtIdx\":%u,\"alive\":%u,\"probe\":%u,\"excluded\":%u,\"seen\":%u,"
                    "\"want\":%u,\"pend\":%u,\"chk\":[%u,%u],\"bitQ8\":%lu,\"locked\":%u,\"fixedBaud\":%lu,"
                    "\"fixedLearn\":%u,\"levels\":[%u,%u,%u],\"th\":%u,\"thManual\":%u,\"hyst\":%u,"
                    "\"inv\":%u,\"zeroCross\":%u,\"bytes\":%lu,\"ferr\":%lu,\"perr\":%lu,\"over\":%lu,\"drop\":%lu",
                 g_decided, g_fmtIdx, g_alive, g_probe, g_excluded, g_framesSeen,
                 g_wantBits, g_pend, g_chkN, g_chkBad, (unsigned long)g_bitQ8, g_locked, (unsigned long)g_fixedBaud,
                 g_fixedLearn, g_haveLevels, g_lo, g_hi, g_th, g_thManual, g_hyst,
                 g_inverted, g_zeroCross, (unsigned long)g_bytes, (unsigned long)g_ferr, (unsigned long)g_perr,
                 (unsigned long)g_over, (unsigned long)g_drop);
    return p;
}

uint8_t  markCount() { return v_markN; }
uint16_t markAt(uint8_t i) { return i < v_markN ? v_marks[i] : 0; }

uint8_t  byteCount() { return v_byteN; }
uint16_t byteAt(uint8_t i)  { return i < v_byteN ? v_byteAt[i]  : 0; }
uint8_t  byteVal(uint8_t i) { return i < v_byteN ? v_byteVal[i] : 0; }

}
