#include <Arduino.h>
#include "SetApp.h"
#include "Theme.h"
#include "Keys.h"
#include "Config.h"
#include "Export.h"
#include "CalOut.h"
#include "Link.h"

namespace Settings {

#ifdef NO_USB_SENDER
// Export and Block are the USB Sender's: left out with it (kept in the saved
// record all the same, which stays as in the other builds).
// The calibration output has its row here only: with Export and Block there
// are seven rows already, all that fit above the note. Only where its pin is
// known (CAL_OUT): on the DST-210 PA3, the DSO-510's output, holds the power.
#ifdef CAL_OUT
enum { ROW_THEME, ROW_AUTOOFF, ROW_HANDS, ROW_START, ROW_CAL, ROW_BUFFER, NROW };
static const char* const LABEL[NROW] = { "Theme", "Auto off", "Hands-off", "Startup", "Cal out", "Buffer" };
#elif defined(LINK_UART3)
// With the Wi-Fi bridge (apre-c3): its radio on or off.
enum { ROW_THEME, ROW_AUTOOFF, ROW_HANDS, ROW_START, ROW_WIFI, ROW_BUFFER, NROW };
static const char* const LABEL[NROW] = { "Theme", "Auto off", "Hands-off", "Startup", "Wi-Fi", "Buffer" };
#else
enum { ROW_THEME, ROW_AUTOOFF, ROW_HANDS, ROW_START, ROW_BUFFER, NROW };
static const char* const LABEL[NROW] = { "Theme", "Auto off", "Hands-off", "Startup", "Buffer" };
#endif
#else
enum { ROW_THEME, ROW_FORMAT, ROW_BLOCK, ROW_AUTOOFF, ROW_HANDS, ROW_START, ROW_BUFFER, NROW };
static const char* const LABEL[NROW] = { "Theme", "Export", "Block", "Auto off", "Hands-off", "Startup", "Buffer" };
#endif
static uint8_t g_row = 0;
static int     g_len = 0;           // what the buffer holds
static bool    g_erased = false;

#define ROW_X    8
#define ROW_Y    26
#define ROW_H    19             // seven rows above the note
#define ROW_W    304
#define VALUE_X  146          // after "Hands-off", 9 characters of 12 from x 14
#define NOTE_Y   162

static void printHex(Lcd& tft, uint32_t v, uint8_t digits) {
    while (digits--) tft.print((char)"0123456789ABCDEF"[(v >> (digits * 4)) & 0xF]);
}

static void drawRow(Lcd& tft, uint8_t r) {
    int16_t  y  = (int16_t)(ROW_Y + r * ROW_H);
    bool     on = (r == g_row);
    uint16_t bg = on ? TH.sel : TH.bg;

    tft.fillRect(ROW_X, y, ROW_W, ROW_H - 2, bg);
    tft.setTextSize(2);
    tft.setTextColor(on ? TH.selText : TH.muted, bg);
    tft.setCursor(ROW_X + 6, y + 1);
    tft.print(LABEL[r]);

    tft.setTextColor(on ? TH.selText : TH.text, bg);
    tft.setCursor(VALUE_X, y + 1);
    switch (r) {
        case ROW_THEME:  tft.print(TH.name); break;
#ifndef NO_USB_SENDER
        case ROW_FORMAT: tft.print(Export::name(Config::format)); break;
        case ROW_BLOCK:
            if (Config::blockSize()) { tft.print(Config::blockSize()); tft.print(" bytes"); }
            else                     tft.print("all in one");
            break;
#endif
        case ROW_AUTOOFF:
            tft.print(Config::autoOffName(Config::autoOff));
            break;
        case ROW_HANDS:
            tft.print(Config::handsOff ? "on" : "off");
            break;
        case ROW_START:
            tft.print(Config::startupName(Config::startup));
            break;
#ifdef CAL_OUT
        case ROW_CAL:
            tft.print(Config::calOutName(Config::calOut));
            break;
#endif
#ifdef LINK_UART3
        case ROW_WIFI:
            tft.print(Config::wifi ? "on" : "off");
            break;
#endif
        case ROW_BUFFER:
            tft.print(g_len); tft.print(" bytes");
            break;
    }
}

// What the setting under the bar means, in a line or two.
static void drawNote(Lcd& tft) {
    tft.fillRect(0, NOTE_Y, 320, 44, TH.bg);
    tft.setTextSize(1);
    tft.setTextColor(TH.text2, TH.bg);
    tft.setCursor(ROW_X + 6, NOTE_Y);
    switch (g_row) {
        case ROW_THEME: {
            // the theme's own colours, since its name says little
            tft.print("screen, text, trace, ok, error:");
            const uint16_t sw[5] = { TH.bg, TH.text, TH.trace, TH.ok, TH.err };
            for (uint8_t k = 0; k < 5; k++) {
                int16_t x = (int16_t)(ROW_X + 6 + k * 26);
                tft.fillRect(x, NOTE_Y + 14, 22, 22, sw[k]);
                tft.drawRect(x, NOTE_Y + 14, 22, 22, TH.line);
            }
            if (!strcmp(TH.name, "Halloween")) {        // and a pumpkin
                int16_t x = ROW_X + 6 + 5 * 26 + 30, y = NOTE_Y + 26;
                tft.fillRect(x - 2, y - 17, 4, 7, TH.ok2);
                tft.fillCircle(x - 8, y, 12, TH.text);
                tft.fillCircle(x + 8, y, 12, TH.text);
                tft.fillCircle(x, y, 13, 0xFD20);
                tft.fillTriangle(x - 10, y - 1, x - 3, y - 1, x - 6, y - 7, TH.bg);
                tft.fillTriangle(x + 3, y - 1, x + 10, y - 1, x + 6, y - 7, TH.bg);
                tft.fillTriangle(x - 9, y + 4, x + 9, y + 4, x, y + 9, TH.bg);
            }
            break;
        }
#ifndef NO_USB_SENDER
        case ROW_FORMAT:
            if (Config::format == Export::RAW)       tft.print("the bytes as they are, nothing added");
            else                                     tft.print("offset, hex and text, 16 bytes a line, CRC-32");
            tft.setCursor(ROW_X + 6, NOTE_Y + 14);
            tft.print("on the PC: tools/usb_receive.py COMx");
            break;
        case ROW_BLOCK:
            tft.print("the sender can send one block again on its own");
            break;
#endif
        case ROW_AUTOOFF:
            tft.print("switched off after so long without a key pressed");
            tft.setCursor(ROW_X + 6, NOTE_Y + 14);
            tft.print("or a byte received");
            break;
        case ROW_HANDS:
            tft.print("AprecID starts again when the line under");
            tft.setCursor(ROW_X + 6, NOTE_Y + 14);
            tft.print("the probe changes, and beeps at each result");
            break;
        case ROW_START:
            if (Config::startup == Config::START_GAME) {
#ifdef KEYS_WHEEL
                tft.print("Wave Raid: UP DOWN wheel fly, RUN fire, OK bomb,");
#else
                tft.print("Wave Raid: arrows fly, RUN fire, OK bomb,");
#endif
                tft.setCursor(ROW_X + 6, NOTE_Y + 14);
                tft.print("AUTO autopilot (held: pause), MODE menu");
            } else if (Config::startup == Config::START_DEMO) {
                tft.print("AprecID on made-up lines, not the input;");
                tft.setCursor(ROW_X + 6, NOTE_Y + 14);
                tft.print("LEFT/RIGHT there change them");
            } else {
                tft.print("what the tester opens on; kept in flash,");
                tft.setCursor(ROW_X + 6, NOTE_Y + 14);
                tft.print("with the other settings");
            }
            break;
#ifdef CAL_OUT
        case ROW_CAL:
            if (Config::calOut == Config::CAL_TTL) {
                tft.print("the calibration output: a test line for the");
                tft.setCursor(ROW_X + 6, NOTE_Y + 14);
                tft.print("probe, TTL 3.3V 9600 8N1, a text over and over");
            } else if (Config::calOut == Config::CAL_1K) {
                tft.print("the calibration output: a square wave,");
                tft.setCursor(ROW_X + 6, NOTE_Y + 14);
                tft.print("1 kHz, 3.3V");
            } else {
                tft.print("the calibration output: nothing on it");
            }
            break;
#endif
#ifdef LINK_UART3
        case ROW_WIFI:
            if (Config::wifi) {
                tft.print("network "); tft.print(Link::wifiName()); tft.print(", page at 192.168.4.1");
                tft.setCursor(ROW_X + 6, NOTE_Y + 14);
                tft.print("the name: 192.168.4.1/wifi; off: no current");
            } else {
                tft.print("Wi-Fi bridge off (at every power-on)");
            }
            break;
#endif
        case ROW_BUFFER:
            if (g_erased) {
                tft.setTextColor(TH.err, TH.bg);
                tft.print("ERASED");
            } else {
                tft.print("what the tester received, kept until erased");
                tft.setCursor(ROW_X + 6, NOTE_Y + 14);
                tft.print("AUTO held: erase it");
            }
            break;
    }
}

static void drawSaveFailed(Lcd& tft) {
    // say so, long enough to be read; the settings still hold until power off
    tft.fillRect(0, NOTE_Y, 320, 44, TH.bg);
    tft.setTextSize(2);
    tft.setTextColor(TH.err, TH.bg);
    tft.setCursor(ROW_X + 6, NOTE_Y + 6);
    tft.print("NOT SAVED TO FLASH");
    delay(1500);
}

static void draw(Lcd& tft) {
    tft.fillScreen(TH.bg);
    tft.fillRect(0, 0, 320, 20, TH.bar);
    tft.setTextSize(1);
    tft.setTextColor(TH.barText, TH.bar);
    tft.setCursor(2, 6);
    tft.print("SETTINGS");

    for (uint8_t r = 0; r < NROW; r++) drawRow(tft, r);
    drawNote(tft);

    tft.drawFastHLine(0, 212, 320, TH.line);
    tft.setTextColor(TH.muted, TH.bg);
    tft.setCursor(8, 222);
    tft.print((char)0x1E); tft.print((char)0x1F);       // up and down arrows
    tft.print(" setting   ");
    tft.print((char)0x11); tft.print((char)0x10);       // left and right arrows
    tft.print(" value   OK / MODE menu");
}

void enter(Lcd& tft, int bufLen) {
    Keys::sync();
    g_len = bufLen;
    g_erased = false;
    draw(tft);
}

void erased(Lcd& tft) {
    g_len = 0;
    g_erased = true;
    drawRow(tft, ROW_BUFFER);
    drawNote(tft);
}

// One step of the chosen setting, up or down, going round at the ends.
static void step(int8_t d) {
    uint8_t* v;
    uint8_t  n;
    switch (g_row) {
        case ROW_THEME:  v = &Theme::idx;      n = Theme::count();   break;
#ifndef NO_USB_SENDER
        case ROW_FORMAT: v = &Config::format;  n = Export::NFMT;     break;
        case ROW_BLOCK:  v = &Config::block;   n = Config::NBLOCK;   break;
#endif
        case ROW_AUTOOFF: v = &Config::autoOff; n = Config::NAUTOOFF; break;
        case ROW_HANDS:  Config::handsOff = !Config::handsOff; return;
#ifdef LINK_UART3
        case ROW_WIFI:   Config::wifi = !Config::wifi; return;     // the next tick says it
#endif
        case ROW_START:  v = &Config::startup; n = Config::NSTART;   break;
#ifdef CAL_OUT
        case ROW_CAL:    v = &Config::calOut;  n = Config::NCAL;     break;
#endif
        default:         return;            // the buffer row has no values
    }
    *v = (uint8_t)((*v + n + d) % n);
#ifndef DEMO_SIGNAL
    if (g_row == ROW_START) Config::demo = Config::startup == Config::START_DEMO;
#endif
#ifdef CAL_OUT
    if (g_row == ROW_CAL) CalOut::apply();      // at once: it can be probed from this page
#endif
}

uint8_t poll(Lcd& tft) {
    uint8_t was = g_row;
    if (Keys::hit(Keys::UP))   g_row = (uint8_t)((g_row + NROW - 1) % NROW);   // round, as the main menu
    if (Keys::hit(Keys::DOWN)) g_row = (uint8_t)((g_row + 1) % NROW);
    if (g_row != was) { g_erased = false; drawRow(tft, was); drawRow(tft, g_row); drawNote(tft); }

    int8_t d = 0;
    if (Keys::hit(Keys::RIGHT)) d = +1;
    if (Keys::hit(Keys::LEFT))  d = -1;
    if (d && g_row != ROW_BUFFER) {
        step(d);
        if (g_row == ROW_THEME) draw(tft);  // every colour on the screen has changed
        else { drawRow(tft, g_row); drawNote(tft); }
    }

    if (Keys::press(Keys::AUTO) == Keys::LONG && g_row == ROW_BUFFER) return ERASE;

    if (Keys::hit(Keys::OK) || Keys::hit(Keys::RUN) || Keys::hit(Keys::MODE)) {
        if (!Config::save()) drawSaveFailed(tft);
        return LEAVE;
    }
    return STAY;
}

}
