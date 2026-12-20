# RC Domino Laying Robot - firmware

Firmware written by Hawkridge, not by the original designer. Compile- and unit-tested; not yet run on a physical build.

Arduino sketch for an Arduino Uno (ATmega328P) with a 1602 LCD keypad shield, an L298N motor driver, two servos, two
lever switches and an HM-10 type Bluetooth LE module. It replaces the original phone control, which ran on the Blynk
Legacy app that was shut down in 2022: the robot now takes plain text commands from any Bluetooth LE serial terminal
app. MIT licence (see `LICENSE`). The code is new; no part of the original sketch is used.

## Files

| File | What it is |
|---|---|
| `domino_robot/domino_robot.ino` | open this in the Arduino IDE; reads the pins and drives the motor, servos, LCD and LED |
| `domino_robot/config.h` | **your settings**: the four stored routes, motor speed, servo values, timeouts, key thresholds |
| `domino_robot/pins.h` | pin map |
| `domino_robot/domino_logic.h` | all decisions (modes, commands, counting, timeouts); no Arduino calls, so it is unit-tested on a PC |
| `host-tests/` | the unit tests (`make -C firmware/host-tests`, needs g++) |
| `.github/workflows/firmware.yml` | builds the sketch and runs the tests on GitHub |

## Flashing

1. Arduino IDE 2.x, Tools > Board > Arduino AVR Boards > **Arduino Uno** (FQBN `arduino:avr:uno`).
2. Libraries: **LiquidCrystal** and **Servo** (both by Arduino; Sketch > Include Library > Manage Libraries if the IDE
   does not have them). Tested with arduino:avr 1.8.8, LiquidCrystal 1.0.7, Servo 1.3.0. EEPROM comes with the board
   package.
3. Unplug the battery snap **and** the Bluetooth lead, connect USB, open `domino_robot/domino_robot.ino`, Upload.

Command line: `arduino-cli compile --fqbn arduino:avr:uno firmware/domino_robot`.

## Pins

| Pin | Connection |
|---|---|
| D4-D9, A0 | LCD keypad shield (LCD RS D8, EN D9, D4-D7; keys on A0) |
| D10 | not used (shield backlight); the firmware leaves it as an input |
| D3 | L298N ENA (speed) |
| A1, A5 | L298N IN1, IN2 |
| A2 | carousel switch NO (C to GND) |
| A3 | ejector switch NO (C to GND) |
| D11 | steering servo signal |
| D2 | carousel servo signal (continuous rotation) |
| D0, D1 | Bluetooth module TXD, RXD (RXD through a 1k / 2k divider) |
| D12 | Bluetooth module STATE |
| D13 | lid LED through 220 ohm |

## What it does

**Power-up.** The motor is switched off first. The carousel servo gets its stop pulse and the steering servo its centre
position before they are attached, so neither twitches. The LCD asks you to remove the carousel and press a key; one
crank turn follows (the motor runs until the ejector switch closes, then 300 ms more) so the crank starts in a known
place. Then the mode screen: key **1** = stored routes, key **2** = phone, **up/down** = Setup. Nothing moves before
you press a key.

**Stored routes (key 1).** `Ready: 1 2 Up Dn`: key 1, key 2, up and down start route 1 to 4, the tick key turns the
carousel one stack. A route first turns the carousel once to line it up, then runs its moves; the LCD shows the step
and the turns left. Any key stops the run at the end of the current domino; the cross (reset) key restarts the
Arduino. Defaults (edit them in `config.h` or replace them with `W`):

| Route | Moves | |
|---|---|---|
| 1 | `FS1` | one domino, a first test |
| 2 | `FS24` | straight run |
| 3 | `FS4,FR4,FL4,BS4` | short demo with a reverse |
| 4 | `FS19,FR19,FS19,FL19` | S-bend |

A move is `F` (forward, lays) or `B` (backward), then `S` straight, `L` left or `R` right, then a count 1-99. Up to 16
moves per route. For a `B` move the carousel first parks on its empty (firebreak) position, so nothing drops and the
collector arm cannot jam on a stack; it returns to the stacks after the move.

**Counting.** The carousel has 7 stacks; each stack lasts 22 crank turns (19 dominoes plus 3 empty turns, which leave
a small gap in the line). After 22 laying turns the carousel turns to the next stack. After 154 the robot stops and
shows `Carousel empty / refill,press key`, the lid LED blinks fast and the phone gets `EV REFILL`. Refill, then press
a key or send `R`: the carousel turns to the next stack and the count starts again. Turns with laying off are not
counted.

**Phone (key 2).** `Phone mode / waiting...`, the lid LED blinks slowly. When the module reports a connection (STATE
HIGH for 0.8 s) the LCD shows `Phone connected`, the LED is solid and line 2 shows drive, laying and the dominoes left.
On entering phone mode the firmware sends `AT+PIO11` to the module once (this makes genuine HM-10 modules hold STATE
steady instead of blinking it) and ignores the reply.

### Commands

Any Bluetooth LE serial terminal works, for example **Serial Bluetooth Terminal** by Kai Morich (Android) or
**BLESerial HM-10** (iPhone). A command ends with Enter (CR, LF or CR+LF), a `;`, or a 150 ms pause. Upper or lower
case. Every command is answered with one line; unknown or malformed input gets `ERR <reason>` and nothing moves.
Lines longer than 84 characters are dropped with `ERR long`.

| Command | What it does | Reply |
|---|---|---|
| `F` | drive forward; lays dominoes while laying is on | `OK F` |
| `B` | drive backward; only with laying off | `OK B`, `ERR lay on` |
| `X` (or `0`) | stop now: the motor is cut at once; also clears a jam | `OK X` |
| `S<n>` | steer n degrees from centre, -40..40, negative = left; larger values are clamped | `OK S<n>` |
| `SL`, `SC`, `SR` | full left, centre, full right (40 degrees) | `OK S-40`, `OK S0`, `OK S40` |
| `LAY0`, `LAY1` | laying off (carousel parks on its empty position) / on (back to the stacks); stops the drive first | `OK LAY0`, `OK LAY1` |
| `C` | turn the carousel one stack; stops the drive first (needs laying on) | `OK C`, `ERR lay off` |
| `R` | carousel refilled: reset the count (and continue after `Carousel empty`) | `OK R` |
| `V<n>` | motor speed 60-200 for this session (Setup stores it) | `OK V<n>`, `ERR range` |
| `P<n>` | run route n (1-4); `X` aborts | `OK P<n>`, then `EV DONE` |
| `W<n>=<moves>` | store route n, e.g. `W3=FS4,FR4,FL4,BS4` (kept after power-off) | `OK W<n> <k> moves`, `ERR move <k>`, `ERR too many`, `ERR empty` |
| `L<n>` | list route n | `P<n>=FS4,...` |
| `?` | status | `ST drive=F lay=1 steer=-20 pwm=120 stack=3 left=131 link=1` |
| `H` | help, one line per command (only while standing still) | |

Other replies: `ERR no STATE` (see below), `ERR busy` (a route is running, or `W`/`H` while moving), `ERR jam`,
`ERR refill`, `ERR mode` (command not available on this screen), `ERR arg`, `ERR cmd`.

Events the robot sends by itself: `EV LINK` (phone connected), `EV REFILL`, `EV JAM EJECTOR`, `EV JAM CAROUSEL`,
`EV DONE` (route finished). Each line ends with CR LF.

Suggested macro buttons (Serial Bluetooth Terminal, M1-M14): `F`, `X`, `B`, `SL`, `S-20`, `SC`, `S20`, `SR`, `LAY0`,
`LAY1`, `C`, `R`, `?`, `P3`.

Driving: the motor runs whole crank turns. A new drive command or a key on the robot takes effect at the end of the
current turn; `X` and a lost link cut the motor at once (the cut turn is finished by the next start). After each
forward turn the carousel gets a 30 ms nudge back against its switch, and after a steering change too, as in the
original.

### Safety stops

- **Link lost**: STATE LOW for 0.3 s stops the motor at once, aborts a running route and shows `Link lost`. The robot
  never restarts by itself; send `F` or `B` again after reconnecting.
- **No STATE wire**: if commands arrive while STATE says no phone is connected, `F`, `B` and `P` are refused with
  `ERR no STATE` and the LCD shows `Wire STATE->D12`. Other commands still work.
- **Jam**: if the ejector switch does not close within 4 s of motor time, the motor stops (`JAM ejector`). If a
  carousel switch edge is not seen within 5 s, the carousel servo stops (`JAM carousel`). A key or `X` clears it.
- The motor and the carousel servo never run at the same time.

In stored-route mode the serial port (USB at 9600 baud, or the module) also accepts `X`, `?`, `L`, `W`, `P`, `R` and
`H`, so routes can be written from the Arduino serial monitor. `P` from the serial monitor needs no STATE wire; a key
stops it.

## Setup (up or down on the mode screen)

Left/right change the page, up/down change the value, the tick key saves all pages to EEPROM, the reset key leaves
without saving.

| Page | Setting |
|---|---|
| 1 Motor PWM | 60-200 in steps of 5 (default 120) |
| 2 Carousel stop | 80-100 (default 91). The servo gets this value live: change it until the carousel stands still |
| 3 Steer centre | 80-100 (default 90). The steering servo follows live; set the wheels straight |
| 4 Key test | shows the raw A0 value and the key it decodes |
| 5 Key set | V1.0 or V1.1 key thresholds. If the keys do the wrong thing, try the other set |

Thresholds on A0: V1.0 right < 50, up < 195, down < 380, left < 555, select < 790; V1.1 < 50, < 250, < 450, < 650,
< 850. Settings and routes live in one 141-byte EEPROM block with a check sum; a damaged or empty block falls back to
the defaults in `config.h`.

## Tests

`make -C firmware/host-tests` builds and runs the unit tests on a PC (g++, C++11). They drive the logic with a simple
model of the crank and the carousel and check command framing, every command and its errors, route parsing and
listing, the EEPROM block and its fallback, domino counting (next stack after 22, refill after 154, no count with
laying off), reverse refused with laying on, the steering clamp, the jam timeouts, the link-loss stop and the no-STATE
refusal, key decoding for both threshold sets and timing across the `millis()` rollover. A hardware test has not been
done yet.

## Licences

This firmware: MIT (`LICENSE`). It uses the Arduino LiquidCrystal and Servo libraries (LGPL-2.1, installed separately
through the Library Manager) and the EEPROM library of the Arduino AVR core. The machine design (print files, original
article) is by DIY Machines under CC BY-NC-SA 4.0.
