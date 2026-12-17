# AprecID, RS232 tester and logger for the FNIRSI DSO-510

I wrote an alternative firmware that turns the FNIRSI DSO-510 into a pocket line identifier, an
RS232/TTL serial tester and a logger with a scope view, next to its oscilloscope and signal
generator.

> **Use at your own risk.** This is a hobby project, not affiliated with FNIRSI, and there is no
> warranty of any kind. It is an alternative firmware: it is installed through the FNIRSI update,
> and a mistake there is yours to put right.

Touch a wire with the probe and **AprecID** tells what it is: GND, a supply rail, an RS232 or TTL
serial line with its speed and frame, Modbus RTU, RS485, CAN, I2C, LIN, PWM. A serial line is read
**directly through the oscilloscope input**, without a USART or a MAX3232. The **RS232 Tester**
then shows the waveform with the characters under the bits they were read from, the line's
electrical health, and the data in hex and ASCII.

APRE-510 runs **next to the FNIRSI firmware**, which stays as it is. Held at power-on, RUN starts
APRE-510. Without it, the unit starts the FNIRSI firmware as before. There is also APRE-510 **on
its own**, in the place of the FNIRSI firmware (see *Two ways to install it*).

![APRE-510 on the Moss theme: About, the menu, then AprecID on a sensor line: characters, waveform, messages; the tester in large type](docs/demo.gif)

The same as a video: [`docs/demo.mp4`](docs/demo.mp4).

More pictures in [`docs/screens`](docs/screens).

> **Note:** this is [T232USB](https://github.com/zeromem0/dso152-tester232-usb) for the DSO-152 and
> [dst210-tester232u](https://github.com/zeromem0/dst210-tester232u) for the DST-210, carried over
> to the DSO-510. Its beginnings go back to David's
> [dso152-breakout](https://github.com/davidgiven/dso152-breakout). AprecID's large lines are set in
> Alte DIN 1451 Mittelschrift.

## What it does

- **AprecID** (first in the menu): what is on the probe.
  - Steady levels: GND, 3.3V, 5V, 12V, 24V, RS232 at rest.
  - Serial lines: RS232 or TTL, at the standard speeds from 1200 to 115200 baud (9600 tried
    first), the frame (7 or 8 data bits, parity, stop bits), how many frames fitted, and the text
    read. MODE shows the last five characters in boxes (CR and LF in green), the waveform, or the
    last messages a line each, with the time between them. Characters with no bit on its own
    (digits with a pause after each, or two stop bits) no longer read at half their speed: the line
    is tried at a half and a third of the bit too.
  - An RS232 line at rest is waited on for up to a minute, so a device that sends a message only
    now and then is still read. The result stays on the screen between its messages.
  - Modbus RTU, RS485 (A and B wires), CAN (H and L), I2C (SCL), LIN, PWM (a square wave at a
    rate that is no standard speed is named PWM, not serial), each with details on AUTO.
  - **Hands-off** (Settings): the line is watched and recognised again when it changes, with a
    beep at each result. While watching, the waveform stays live and three squares in the top bar
    move, lighting up together when characters come.
- **RS232 Tester:**
  - RS232 or TTL levels.
  - 9600 or 19200 (the frame worked out from the line), or speed and frame worked out from the
    line, up to 115200 baud; the sample rate then follows the speed by itself. Once found, they can
    be locked (`L`): nothing is learnt any more, and a line that sends a message now and then has
    every one read whole.
  - Views:
    - protocol: the waveform with the decoded characters under it;
    - single character: one frame drawn bit by bit, with the levels, the threshold and where each
      bit was read;
    - bus health: levels, bit rate, rise and fall times and jitter against the EIA-232 limits;
    - large: the last characters in big type;
    - hex;
    - characters: a line for each message, with the time since the one before.
  - **SNAP** waits for the first start bit and keeps the message (up to 128 characters), so that
    the first exchange on a line can be looked at; then it waits for the next one by itself.
- **9600 8N1 Locked** (third in the menu): the tester straight at 9600 8N1, locked (`L`), nothing
  learnt from the line: the speed met most often, every message read from its first edge.
- **Logger:** the scope input as a DC voltmeter over 60 seconds: DC coupling, the mean of 20 ms
  blocks (one period of 50 Hz mains, so the hum averages out), five readings a second, the range
  picked by itself from ±2.5 V to ±50 V. Two views (AUTO): a **60 s recording** started with RUN
  (the readings also go to the page), and **live**, the last 60 s sliding to the left, scaled to
  what it shows; the big value, min, max and mean. It is not a calibrated instrument: for finding
  your way, not for measurements that matter.
- **Scope view** (MODE in the Logger; *Logger / Osc* in the menu): waveform display from 1 µs to
  100 ms per division (30 samples per division, up to 30 MS/s), range set manually or by AUTO,
  trigger on the instrument's comparator (rising or falling edge, level at the middle of the
  signal), AC or DC coupling, frequency in the top bar. OK takes a **single capture** of up to
  64 000 samples, 10 % of them before the trigger. The capture can then be scrolled with the wheel
  and zoomed with ▲ ▼ from 1 to 500 samples per pixel; a bar at the bottom shows the position within
  the capture. On the [apre page](https://zeromem0.github.io/apre/) the running captures show in the
  Waveform view, and a single capture is fetched whole, to be zoomed, measured and saved as CSV.
- **Wave Raid**, a game: a ship flies over a land that is a signal going by (DC, sine, pulse
  trains, UART frames, noise, triangle, ringing, PWM), named on the top bar as a scope would name
  it. Bomb the chips and aerials on the signal, shoot the glitches that fly, or let the autopilot
  fly. Also in a browser: [zeromem0.github.io/waveraid](https://zeromem0.github.io/waveraid/).
- **Settings**, kept in flash: colour theme (eleven of them, Halloween, Xmas and Moss, an amber
  screen, among them), auto off (off, 10 or 30 minutes), hands-off, what it starts on (AprecID,
  the menu, a demo on made-up lines, the Logger / Osc, or the game), what the calibration terminal puts
  out (the 1 kHz square wave, a TTL 9600 8N1 test message to try the probe on, or nothing), and
  erasing the tester's buffer.
- **USB:** the instrument's own USB socket is a serial port (USB CDC). The results go to the
  [apre page](https://zeromem0.github.io/apre/) in a browser, or to the apre Android app. Over the
  same port a PC can take a picture of the screen (`screen`) and press the buttons (`key`, as if
  on the case; switching off stays on the case).

The menu shows the battery under the plug (its voltage and charge). Charging is the board's own
and works with the unit off too; APRE-510 only reads the cell, and switches the unit off when it
stays under 3.3 V.

Zero volts on each range comes from the unit's own FNIRSI calibration. The tester reads it from
flash and never writes there, except its own settings page at the very end of the flash.

## Connecting

- **Probe tip** on the line (TX or RX), **probe ground** on its signal ground. Probe switch on
  ×1.
- AprecID and the Logger choose the range themselves. In the tester, R8 (5 V a division) suits
  RS232 levels and R5–R6 suit TTL; the wheel (◄ ►) changes it.

## Buttons

All the buttons on one printable page: [`docs/buttons.html`](docs/buttons.html)
([view it rendered](https://htmlpreview.github.io/?https://github.com/zeromem0/apre-510/blob/main/docs/buttons.html)).
OK is the wheel pressed; ◄ ► are the wheel turned.

| Button | Press | What it does |
|---|---|---|
| RUN + POWER | at power-on | Starts APRE-510. POWER alone starts the FNIRSI firmware. |
| POWER | held 2 s | Switches the unit off, from anywhere in APRE-510 |
| OK | held | Back to the menu, from AprecID, the tester and the Logger |
| ▲ ▼, OK or RUN | short | Menu: AprecID, RS232 Tester, 9600 8N1 Locked, Logger / Osc, Wave Raid, Settings |
| AUTO | held | Menu: About |

In **AprecID**: RUN looks again; MODE goes through the characters in boxes, the waveform and the
messages a line each; AUTO shows the details, where there are any; ▼ opens bus health; OK opens
the tester, on the line just found, whatever is on the screen.

In the **RS232 Tester**:

| Button | Press | What it does |
|---|---|---|
| RUN | short | `RUN` → `HOLD` → capture (`WAIT`, then `SNAP`, then `WAIT` again by itself); in `WAIT`, back to `RUN` |
| MODE | short | View: protocol → single character → bus health → large → hex → characters; opened from AprecID, after the last view back to AprecID |
| MODE | held | In `WAIT` only: a simulated message, received as if from the line |
| ◄ ► | short | Range down / up |
| ▲ ▼ | short | Sample rate up / down: 100 k, 250 k, 500 k, 1.25 M, 2 M samples/s |
| AUTO | short | Speed: 9600 → 19200 → worked out from the line (`A` in the bar) → locked on what `A` found (`L`, once it has found it) |
| OK | short | RS232 ↔ TTL |
| POWER | short | Learn the speed and the frame again |

In the **Logger**: RUN starts a recording (live: holds the graph); AUTO changes between the
recording and live; MODE goes to the scope view.

In the **scope view**:

| Button | Running | Stopped (a capture on the screen) |
|---|---|---|
| ◄ ► | Time per division, 1 µs … 100 ms | Scroll by one division |
| ▲ ▼ | Range (volts per division) | Zoom in / out |
| RUN | Stop | Run |
| OK short | Single capture on the next trigger | New single capture |
| AUTO | Autoset (range, level, time base); held: rising / falling edge | — |
| POWER short | AC / DC coupling | — |
| MODE | Back to the Logger | Back to the Logger |

In **Wave Raid**: ▲ ▼ fly up and down, the wheel turned left and right (each click moves the ship a
little); RUN fires (held, again and again); OK drops a bomb; AUTO turns the autopilot on and off
(an arrow takes over), held pauses; MODE back to the menu.

In **Settings**, ▲ ▼ choose the row (round, as in the menu) and ◄ ► change the value; OK, RUN or
MODE save and return to the menu. On the Buffer row, AUTO held erases the buffer.

## Two ways to install it

- **Next to the FNIRSI firmware** (RUN held at power-on starts APRE-510, otherwise FNIRSI starts as
  before): [`bin/DSO510_V2.0.5_APRE-510_v0.49.bin`](bin/DSO510_V2.0.5_APRE-510_v0.49.bin), ready to
  put on. It is the FNIRSI application **V2.0.5** as FNIRSI publishes it on its website, with
  APRE-510 after it and one word of it changed (see *Making the update file*). The same file can
  be made on your own PC from the FNIRSI download, or from V2.2.1 if you have its file.
- **On its own**, in the place of the FNIRSI application: [`bin/APRE-510_v0.49s_solo.bin`](bin/APRE-510_v0.49s_solo.bin),
  ready to put on, no FNIRSI file needed. The unit then starts APRE-510 with the power key alone.
  **The oscilloscope and the signal generator are gone** until an FNIRSI file goes back on (V2.0.5
  from the FNIRSI website, with or without APRE-510 next to it).

Both go on the same way (see *Installing through the FNIRSI update*). Neither touches the FNIRSI
bootloader or the calibration page.

## Making the update file

The FNIRSI firmware is FNIRSI's. The ready-made file above holds V2.0.5 as downloaded from the
FNIRSI website; V2.2.1 is not here. `tools/make_update.py` puts an FNIRSI application together
with the tester into one file for the FNIRSI USB update. It needs Python 3; nothing else.

> **The FNIRSI version.** APRE-510 was made with **V2.2.1**, the version the DSO-510 comes with
> now, which FNIRSI has not yet put on its website. It has also been tried with **V2.0.5**, the
> latest on the website (`APP_DSO-510_V2.0.5_250114.bin`), on a unit that came with V2.2.1: the
> FNIRSI oscilloscope worked (the calibration square wave, AUTO) and APRE-510 next to it too. Some
> owners had reported a trace stuck at the top of the screen after putting V2.0.5 on such a unit;
> that was not seen here.

With the FNIRSI application (the `.zip` from the website, or the `APP_*.bin` in it):

```
python tools/make_update.py APP_DSO-510_V2.0.5_250114.bin bin/APRE-510_v0.49.bin
```

or, after a build of your own (see below), with that build:

```
python tools/make_update.py APP_DSO-510_V2.0.5_250114.bin
```

The result is in `update/`, under the same name as the FNIRSI file. Of the FNIRSI application only
one word changes: the address through which its start-up code jumps to its main program now
points to the tester. The tester checks RUN, then goes on to the FNIRSI program, or starts itself.
It is placed after the FNIRSI application, from `0x08086000`, and checks its own CRC at start
("ok" in its menu).

The script finds that jump in any version, checks the file, and tells whether the version is one
the tester has been tried with. If an FNIRSI application reaches past `0x08086000`, it stops and
gives the new address: set it in `platformio.ini` (`board_build.flash_offset` and
`board_upload.offset_address`), build again, and run the script again. A version that has not been
tried is at your own risk.

## Installing through the FNIRSI update

1. Switch the unit off and connect it to a Windows 10/11 PC with a USB **data** cable.
2. **Hold OK (the wheel pressed) and switch it on.** A USB drive named *DSO-510* appears, with
   `Ready.TXT` on it.
3. Copy the update file onto that drive. The unit writes it and restarts by itself: into the FNIRSI
   firmware (next to it), or into APRE-510 (on its own).
4. Next to FNIRSI: **hold RUN and switch it on** for APRE-510. Switched on normally, the unit
   starts the FNIRSI firmware. On its own: the power key alone.

If the unit stays on the *Firmware upgrade* screen after the copy and does not react to the keys,
press the **reset button in the small hole** with a pin (the unit goes off), then hold OK and switch
it on again, and copy the file once more.

**Going back:** the same steps with the FNIRSI file as it came. The FNIRSI bootloader and its
settings page with the calibration are never written by APRE-510 or by the update file.

## Building

You need [PlatformIO](https://platformio.org/): the VS Code extension, or the command line
(`pip install platformio`). The platform (`ststm32@19.0.0`) and the library (Adafruit GFX 1.12.6)
are pinned in `platformio.ini` and are downloaded on the first build.

```
git clone https://github.com/zeromem0/apre-510.git
cd apre-510
pio run
```

The result is `.pio/build/flash_apre/firmware.bin`, the tester alone, linked at `0x08086000`;
`tools/make_update.py` uses it by default. It cannot be uploaded with a debugger: the unit's flash
is read-protected, and the only way in is the FNIRSI update.

APRE-510 on its own is `pio run -e flash_solo`, linked at `0x08007000` where the FNIRSI bootloader
jumps, and made into the file to put on with

```
python tools/make_update.py --solo
```

(`update/APRE-510_solo.bin`; only its length and CRC are filled in, no FNIRSI file is used).

## Notes on the hardware

- **Processor:** the DSO-510 uses an Artery AT32F403A (1 MB flash, Cortex-M4). The build treats it
  as an STM32F103VE. The parts that differ are set by register in `src/hw/Probe.cpp`: the clock
  (240 MHz from the 8 MHz crystal) and the USB clock (from the internal 48 MHz oscillator, as in
  the FNIRSI firmware). The power is held on PD3.
- **Screen:** an ST7789V on the external memory bus (`src/hw/Lcd.cpp`).
- **Converter:** 8 bits read from GPIOB by DMA, clocked by a timer (`src/app/Acquire.cpp`).
- **Front end:** a relay, a 74HC4051 and a PWM offset, switched as the FNIRSI firmware does
  (`src/app/Frontend.cpp`).
- **Keys:** AUTO PD13, MODE PC6, ▲ PC7, ▼ PC8, RUN PC9, the wheel PB13 / PB14 (OK) / PB15, power
  PD2 (`src/app/Keys.h`).

Real RS232 lines have been recognised at 1200 through 115200 baud, 8N1, 8E1 and 8O1, and Modbus
RTU at 9600 8E1, with the verdict over USB in under 4 seconds. A line that sends a message every half
minute is read at each message.
