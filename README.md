# RC Domino Laying Robot with Arduino and Bluetooth

![Photo of the domino laying robot on a wooden floor: a silver printed machine with white wheels and gears, a carousel full of coloured dominoes on top and the LCD keypad at the back, among long curving lines of coloured dominoes it has set down](images/cover.jpg)

A 3D printed robot that lays long lines of wooden dominoes so you can knock them down. A carousel on top holds seven stacks of dominoes. One small gear motor drives the rear wheels and, on its other shaft end, a crank that pulls the bottom domino out of the stack and sets it upright behind the machine on every turn. A steering servo lets it lay curves, and when one stack is empty the carousel turns to the next. Stored routes start from the LCD keypad, or you drive it live from your phone over Bluetooth LE. Arduino Uno, six AA batteries.

Remix of [RC Arduino Domino Layer With Bluetooth App Control](https://www.instructables.com/RC-Arduino-Domino-Layer-With-Bluetooth-App-Control/) by DIY Machines (Lewis), updated/refurbished for modern use. Print files unchanged.

## Install and build guide

The firmware the guide flashes is in `firmware/domino_robot/` (written by Hawkridge, MIT licence, see `firmware/README.md` for every command and reply). It compiles for the Arduino Uno and passes its host unit tests in `firmware/host-tests/` (GitHub Actions runs both on every change), but it has not been run on a physical build by Hawkridge. The 27 print files are in `print-files/`. The files attached to the original Instructable are in `source/upstream/`, the author's Thingiverse copy files in `source/upstream/thingiverse-4694940/` and his original sketch (Blynk app version, reference only, its phone app no longer exists) in `source/upstream/github/`.

This little machine drives across the floor and stands wooden dominoes up behind itself in a neat line. A carousel on
top holds seven stacks of dominoes. One TT gear motor turns the two rear wheels through a pair of printed gears, and
on its other shaft end it turns a crank. Every crank turn hooks the bottom domino out of the current stack and pushes
it out of the rear exit, so the dominoes come out evenly spaced. A 180 degree servo steers the two front wheels, and a
continuous rotation servo turns the carousel to the next stack when one runs empty. You either start a stored route
from the LCD keypad or drive it live from your phone over Bluetooth LE.

Firmware written by Hawkridge, not by the original designer. Compile- and unit-tested; not yet run on a physical build.
The original phone app was shut down in 2022, so the robot now takes plain text commands from a free Bluetooth
terminal app. The firmware is in the `firmware` folder of this repository (MIT licence).

### What you need

- The printed parts (section 2), about 0.9 kg of PLA. PETG also works.
- Everything in the Bill of Material: Arduino Uno, 1602 LCD keypad shield, L298N motor driver, a double shaft TT gear
  motor, an FS90R type continuous rotation servo, an SG90 servo, an LM317 regulator board, an HM-10 type Bluetooth LE
  module on a 6-pin board, two mini roller lever switches, a 5 mm LED, resistors, a 6 x AA battery holder and six AA
  alkaline cells, wire, a 4-way lever connector, jumper wires, heat-shrink, the M3 and M5 screws, dominoes, rubber
  bands, hook and loop tape and super glue.
- Tools: soldering iron, hot glue gun, multimeter, metric hex keys (2.5 mm and 4 mm) and a small screwdriver set. Also
  a wire stripper or sharp knife, small pliers, masking tape and a marker for labels, and a pea-sized lump of
  reusable putty (Blu Tack) for the key caps.
- A computer with the Arduino IDE 2.x and the USB cable of your Uno.
- A phone with Bluetooth LE: Android with **Serial Bluetooth Terminal** (by Kai Morich) or iPhone with
  **BLESerial HM-10**. Both are free.

Screws used (each size is its own row in the Bill of Material):

| Screw | Count | Where |
|---|---|---|
| M3 x 6 mm socket head | 3 | ejector arm (1), steering arms (2) |
| M3 x 10 mm socket head | 23 | motor gear 1, cog to axle 1, body back 2, crank 1, collector arm 2, body halves 7, drive gear 1, wheel support 4, electronics lid 4 |
| M5 x 15 mm socket head | 2 | front steering wheels |
| M5 x 20 mm socket head | 1 | drive wheel on the open side |
| M5 x 25 mm socket head | 2 | drive wheel on the closed side, carousel pivot |

The screws cut their own thread into the plastic. Turn them in slowly the first time and stop when they are snug.

### 1. Flash the Uno first

Flash the board on the bench, before anything is wired to it.

1. Install the Arduino IDE 2.x from arduino.cc. Many Uno clones use a CH340 USB chip; Windows and macOS may need the
   CH340 driver before the board shows up as a port.
2. Download this repository (Code > Download ZIP), unzip it and open
   `firmware/domino_robot/domino_robot.ino`. The other files of the sketch open as tabs; `config.h` holds the settings
   you may want to change (the four stored routes, motor speed, servo values). The sketch needs only the
   `LiquidCrystal` and `Servo` libraries by Arduino (install them from Sketch > Include Library > Manage Libraries if
   the IDE does not have them). It was compiled with LiquidCrystal 1.0.7, Servo 1.3.0 and Arduino AVR Boards 1.8.8.
3. Tools > Board > Arduino AVR Boards > **Arduino Uno**, pick the port, press Upload. On the bench (no shield fitted
   yet) nothing moves; with the shield plugged in, the LCD shows `Remove carousel`.
4. Later uploads: always unplug the battery snap (or take one cell out) **and** unplug the Bluetooth lead first. The
   Bluetooth module shares the Uno's serial pins with USB and makes uploads fail, and USB plus battery at the same time
   can damage the Uno, because the batteries feed its 5V pin.

### 2. Print the parts

All parts print in PLA without slicer supports unless the table says otherwise. A 0.4 mm or 0.6 mm nozzle and 0.2 to
0.3 mm layers are fine. Add a brim to the two large body halves.

| File | Qty | Notes |
|---|---|---|
| MainBody-ClosedSide.STL | 1 | body half with the carousel servo and motor housing; brim |
| MainBody-OpenSide.STL | 1 | body half with the motor driver and lever connector; brim |
| MainBody-Back.STL | 1 | rear domino exit; print it lying on its back (lettering up) so the thin fins print cleanly; remove any support |
| MainBody-Top.STL | 1 | housing for the Uno and the LCD shield |
| MainBody-Arduino+HM10Lid.STL | 1 | electronics lid with room for the Bluetooth module and the LED |
| DCMotorGear.STL | 1 | small gear on the motor shaft |
| DoubleCog.STL | 2 | one goes on each end of the drive axle |
| DriveAxle.STL | 1 | square axle through the body |
| PoweredWheel.STL | 2 | rear drive wheels |
| DCMotorCrank.STL | 1 | crank on the inner motor shaft |
| DominoCollectorArm.STL | 1 | long slotted arm with the hook |
| DominoEjector.STL | 1 | print it upside down (as placed in the file) so the layers run in the sliding direction |
| DominoEjectorArm.STL | 1 | thin arm |
| WheelSupport.STL | 1 | platform with the steering tube and carousel pivot |
| CarouselInnergear.STL | 1 | sits on the carousel servo |
| CarouselAssembly.STL | 1 | has its own breakaway support inside the centre column; see section 12 |
| SteeringColumn.STL | 1 | |
| SteeringWheel.STL | 2 | |
| SteeringControlArm.STL | 2 | |
| BatteryShelf.STL | 1 | |
| Button-No1, Button-No2, Button-Double, Button-Tick, Button-Cross (.STL) | 1 each | key caps; print white and switch to a dark colour for the last two layers so the symbols show |

The package also has MainBody-ArduinoLid.STL and MainBody-ArduinoLid-USB.STL. They are the lids of the version
without Bluetooth (the USB one leaves the Uno's USB port open). This guide uses the Bluetooth lid.

### 3. Closed body half: carousel servo, first switch, motor

1. **Carousel servo.** Cut the plug off the FS90R lead. Hot glue the servo into its pocket near the top of
   MainBody-ClosedSide, shaft up, with the lead running out through the small channel beside it.
2. **Carousel switch.** Solder two 18 cm wires to the switch tabs marked **C** (common) and **NO** (normally open).
   Thread them through the tunnel in the part and hot glue the switch in its place with its back edge against the
   ridge. Keep glue out of the switch lever. Use hot glue (not epoxy) here: you may need to move the switch later.
3. **Motor.** Solder two 10 cm wires to the motor tabs so they leave towards the back of the motor, and put a blob of
   hot glue over the tabs as strain relief. Glue the motor into its housing so that the shaft sits in the centre of
   its hole when you look from the other side.

### 4. Gear train and closed-side wheel

1. Push DCMotorGear onto the outer motor shaft. If the shaft end has a threaded hole that takes an M3 screw, hold the
   gear with an M3 x 10; if not, glue the gear on with a drop of super glue.
2. Join one DoubleCog to the end of DriveAxle with an M3 x 10. Pass the axle through the hole next to the motor gear so
   that the large teeth mesh.
3. Put the M5 x 25 through a PoweredWheel and screw it into the body, small boss against the body and the wide smooth
   rim outside. Tighten, then back it off a little until the wheel turns freely without wobbling.

### 5. Rear exit, ejector and the crank

1. Fix MainBody-Back to the closed half with two M3 x 10: one through the access hole at the front and one from below
   through the square opening.
2. Slide DominoEjectorArm into the slot of DominoEjector and hold it with an M3 x 6 through the side. Slide the
   assembly in from the back, arm end first.
3. Push DCMotorCrank onto the inner motor shaft (screw or glue, as with the motor gear).
4. Put an M3 x 10 through the long slot of DominoCollectorArm into the body, with the hooked end pointing to the back
   of the machine (away from the servo). Leave it loose enough that the arm slides up and down freely.
5. Join both arms to the crank with one more M3 x 10: the collector arm against the crank first, the thin ejector arm
   on top. Leave this screw a little loose too, so both arms pivot without much play.

### 6. Open body half: lever connector, second switch, motor driver

1. Open the levers of the 4-way lever connector and glue it under MainBody-OpenSide. It becomes the common ground
   (GND) block.
2. **Ejector switch.** Solder a 23 cm wire to C and a 35 cm wire to NO. Glue the switch on its platform at the bottom
   of the part, against the right and back stops, with the lever sprung the same way as in the original article's
   step photos. Run both wires through the first two wire loops. The 35 cm NO wire goes up
   through the channel behind the column and out at the top: label it **A3**. The 23 cm C wire goes round the column,
   along the top loops and into the lever connector.
3. **L298N.** Make sure the jumper behind the screw terminals (the 5 V enable jumper) is fitted. It switches on the
   board's 5 V regulator, which powers the Uno and the LCD. Remove any other jumper that blocks the ENA, IN1 or IN2
   pins.
4. Solder three 35 cm wires to ENA, IN1 and IN2 and label them. Route them through the first two loops and the tunnel
   towards the electronics housing.
5. Put a 22 cm wire in the +12V (VCC) terminal and another in GND. Put a 30 cm wire in the +5V terminal and label it
   **5V**. The VCC wire goes through the first two loops and into the free hole below the column (it meets the battery
   later). The GND wire runs through all loops to the lever connector. The 5V wire joins the labelled wires in the
   tunnel.
6. Glue the L298N in place against the ledge at the back and the ledge on the side. Pull the slack of the labelled
   wires through, gently.

### 7. Steering servo and the servo power regulator

1. Cut the plug off the SG90. On both servos peel the orange (signal) wire away from the brown and red pair, and cut the
   brown and red wires of both servos to about 9 cm.
2. Pass all three SG90 wires through the hole in the front of the body and glue the servo in.
3. **Set the LM317 first.** Connect the battery holder (with cells) to the LM317 input terminals and the multimeter to
   its output terminals. Turn the small screw of the blue potentiometer until the meter reads **6.0 V** (5.9 to 6.1 V
   is fine). It can take many turns. Disconnect the batteries and the meter.
4. Twist the two red servo wires together and clamp them in the LM317 output +, the two brown wires in output -.
   Connect two new 21 cm wires to the LM317 input terminals.
5. Glue the LM317 on the printed ledge behind the collector arm and route its input wires through the loops and down
   beside that ledge.
6. Extend both orange signal wires with 40 cm wires; solder, then cover each joint with heat-shrink. Mark the
   carousel servo wire with one ring of marker and the steering servo wire with two rings. Route them behind the bar
   next to the LM317, through the loops of the open half and up the tunnel.

### 8. Power wiring

| Wire | From | To |
|---|---|---|
| battery - | battery holder black lead (17 cm) | lever connector |
| battery + | battery holder red lead | the L298N VCC wire waiting below the column (solder and heat-shrink) |
| ground lead | lever connector (new 30 cm wire, label **GND**) | up the tunnel to the shield (section 9) |
| LM317 input + | LM317 IN+ wire | L298N +12V (VCC) terminal, together with the wire already there |
| LM317 input - | LM317 IN- wire | L298N GND terminal, together with the wire already there |
| motor | top motor wire / bottom motor wire | L298N OUT1 / OUT2 |

The lever connector now holds four wires: ejector switch C, L298N GND, battery - and the GND lead. If your holder
ends in a 9 V snap clip, the clip is the power switch. If it has plain leads, solder them as above and take one cell
out to switch off.

### 9. Close the body and fit the drive gear

1. Bring the two halves together without trapping wires. The false floor under the motor takes the spare wire. Guide
   the square axle into its hole in the other half.
2. Join the halves with five M3 x 10 through the side access holes, plus two more through the rear exit part (one from
   the back, one from below).
3. Fit the second DoubleCog on the free end of the square axle with an M3 x 10 (not so tight that it rubs on the
   body), then the second PoweredWheel with the M5 x 20. Wheels turn freely, no wobble.

### 10. Wire the LCD shield

All leads are soldered to the spare header holes of the LCD keypad shield from below, so the shield still plugs onto
the Uno and fits the housing. The top row of spare holes carries the digital pins (D0 to D13), the bottom row carries
the power pins (5V, GND) and A1 to A5. A0 is taken by the keys. Check the printed labels on your shield.

| Lead | Shield pin |
|---|---|
| carousel switch NO | A2 |
| carousel switch C | GND |
| ejector switch NO (label A3) | A3 |
| L298N ENA | D3 |
| L298N IN1 | A1 |
| L298N IN2 | A5 |
| L298N 5V (label 5V) | 5V |
| GND lead from the lever connector | GND |
| carousel servo signal (one ring) | D2 |
| steering servo signal (two rings) | D11 |

Do not use D10 for anything: the shield uses it for the backlight. Plug the shield onto the Uno, pins aligned, and press
it down evenly.

### 11. Bench test

1. Put the machine on a box so the rear wheels are off the table. Unplug USB, then connect the batteries.
2. The LCD lights up. If you see no text, turn the contrast screw of the blue potentiometer on the shield (it may take
   many turns).
3. The screen asks you to remove the carousel (it is not fitted yet) and press a key. The motor runs one cycle: the
   wheels turn, the collector arm reaches up and the ejector moves back until it presses the ejector switch, then it
   stops. If the motor runs the wrong way (wheels backwards), swap the two motor wires at OUT1/OUT2.
4. The next screen reads `1=Prog 2=Phone`. Press key 1 (stored routes), then the tick key: the carousel servo turns;
   press the carousel switch lever by hand and let it go, and the servo stops. If nothing presses the lever within
   5 seconds the LCD shows `JAM carousel`; any key clears it.
5. If the carousel servo creeps while it should stand still, press reset, confirm the carousel screen and press up or
   down on the `1=Prog 2=Phone` screen to open Setup. Page 2 (`Carousel stop`) moves the servo live: change the value
   with up/down until it stands still, then press tick to save. Left/right change the page; reset leaves Setup.

### 12. Wheel support, steering and carousel

1. Push an M5 x 25 up from the underside of WheelSupport and tighten it firmly: it is the carousel pivot. Fix
   WheelSupport on top of the body with four M3 x 10.
2. Press CarouselInnergear onto the carousel servo and hold it with one of the small sharp screws from the servo bag.
3. Glue a length of rubber band round the rim of each SteeringWheel with super glue, for grip. Mount the wheels on the
   SteeringColumn with the two M5 x 15, small boss inwards, loose enough to roll.
4. Screw the slotted ends of the two SteeringControlArms to the top of the column with the two M3 x 6. The slots give
   a little play on purpose, so the servo does not fight itself.
5. Fix the other ends of the arms to the outer holes of the straight servo horn with the small horn screws, about
   2 mm of screw showing below, so they pass through the slot behind the servo.
6. The firmware leaves the steering servo at centre. Slide the column into its tube, point the wheels straight ahead
   and press the horn onto the servo.
7. **Carousel.** CarouselAssembly has a built-in breakaway support inside the centre column. Check in your slicer that
   the first centimetre or so of the centre column shows a gap where that support is; after printing, turn the part
   over and snap the support out with pliers. Lower the carousel onto the pivot screw, passing the switch lever through
   one of the large gaps in the rim so you do not bend it.

### 13. Bluetooth module and LED

The Bluetooth module needs a 6-pin board with a **STATE** pin (HIGH while a phone is connected): the firmware stops
the motor when STATE drops. AT-09 boards (marked "HM-10 compatible", CC2541) work the same way.

1. Make a 5-wire plug lead from five female-female jumper wires: cut them to 12 cm, strip and tin the cut ends, and keep
   the five plugs side by side with a strip of tape.
2. Build the level divider into the RXD wire: the Uno's TX pin talks at 5 V, the module at 3.3 V. Solder a **1k**
   resistor in series in the RXD wire, and a **2k** resistor (2.2k also works) from the module side of the 1k to the
   GND wire. Cover everything with heat-shrink.
3. Solder the shield ends (from below, like the other leads):

| Module pin | Shield pin |
|---|---|
| VCC | 5V (the module board has its own 3.3 V regulator) |
| GND | GND |
| TXD | D0 (RX) |
| RXD (through the 1k / 2k divider) | D1 (TX) |
| STATE | D12 |

4. **LED.** Solder a 220 ohm resistor and a 12 cm wire to the long leg (anode) of the 5 mm LED and a 12 cm wire to the
   short leg (cathode). Insulate both legs with heat-shrink. The resistor end goes to D13, the cathode wire to GND.
5. Plug the lead onto the module, checking the pin names printed on the module board (EN stays unconnected).
6. Slide the Uno and shield into MainBody-Top. Put the key caps in from the inside first and hold them up with a dab of
   putty so they do not catch. Route the Bluetooth and LED wires under the Uno, check no wire is trapped, push the LED
   into its hole in the Bluetooth lid from inside (a drop of glue if it is loose) and lay the module in its pocket.
   The two posts at the closed end go into the screw holes; fix the lid with four M3 x 10 (two hold the lid, two hold
   the housing on the body). Remove the putty.
7. Slide the battery holder into its open pocket on the side of the body and glue the BatteryShelf across the bottom
   of the pocket opening as a lip that keeps the holder in. Use alkaline cells, not NiMH: the L298N needs about 7 V
   and up to make the 5 V for the Uno.

### 14. Dominoes, the exit brake and the first run

1. Load the carousel: each stack pocket takes dominoes up to about 47 x 23 mm; standard 1000-piece wooden toy domino
   sets (about 45 x 22 x 8 mm) fit.
2. If dominoes fall over as they leave the exit, cut short strips of the soft (loop) side of the hook and loop tape,
   slide two into the slot under the exit on one side, fold them round the exit and glue them. Add two on the other
   side if they still topple.
3. Stored routes: on the mode screen press key 1. The LCD reads `Ready: 1 2 Up Dn`: key 1, key 2, up and down start
   route 1 to 4. Route 1 lays a single domino (a good first test), route 2 a straight run of 24, route 3 a short demo
   with left and right turns and a reverse, route 4 an S-bend. Any key stops the run at the end of the current domino.
   You can change the routes in `firmware/domino_robot/config.h` before flashing, or from the phone (section 15).
4. The carousel turns to the next stack by itself after 22 turns of the crank (19 dominoes and a short gap). When all
   seven stacks are used the LCD shows `Carousel empty` and the lid LED blinks fast: refill, then press a key.

### 15. Phone control

1. Power on, confirm the carousel screen, and press key 2 for phone mode. The LCD shows `Phone mode` and the lid LED
   blinks slowly until a phone connects.
2. Open the app, scan for devices and connect to your module. It usually shows up as HMSoft, BT05, DSD TECH or
   similar. After about a second the lid LED turns solid, the LCD shows `Phone connected` and the app receives
   `EV LINK`. Line 2 of the LCD shows the drive state, laying on/off and the dominoes left.
3. Send the commands as text; each one ends with Enter (or a `;`). Upper or lower case both work. Every command gets a
   one-line answer (`OK ...` or `ERR ...`). Set up macro buttons in the app for the ones you use most, for example
   `F`, `X`, `B`, `SL`, `S-20`, `SC`, `S20`, `SR`, `LAY0`, `LAY1`, `C`, `R`, `?` and `P3`.

| Command | What it does |
|---|---|
| `F` | drive forward and lay dominoes |
| `B` | drive backward (only with laying off, otherwise `ERR lay on`) |
| `X` | stop now |
| `SL`, `SC`, `SR` | steer full left, centre, full right |
| `S-20` ... `S20` | steer by that many degrees (negative is left, up to 40) |
| `LAY0`, `LAY1` | laying off (carousel parks on its empty slot) / on |
| `C` | turn the carousel one stack |
| `R` | carousel refilled, reset the count |
| `V120` | motor speed 60 to 200 for this session |
| `P1` ... `P4` | run stored route 1 to 4 (`X` stops it) |
| `W3=FS4,FR4,FL4,BS4` | store your own route 3 (kept after power-off); `L3` lists it |
| `?` | status line |

A drive command takes effect at the end of the current crank turn; `X` stops the motor at once. The machine stops by
itself when the phone link drops, and it does not restart until you send `F` or `B` again. If the phone is connected
but `F` answers `ERR no STATE`, the STATE wire to D12 is missing (the LCD shows `Wire STATE->D12`). The full command
list and all replies are in `firmware/README.md`.

### Troubleshooting

| Problem | Check |
|---|---|
| LCD lit but blank | turn the contrast screw on the shield |
| keys do the wrong thing | Setup page 4 (`Key test`) shows the A0 value and the key it reads; page 5 switches to the V1.1 key thresholds |
| motor runs, ejector never stops it (JAM ejector) | ejector switch position or lever direction; the C/NO wires; A3 label |
| carousel turns and never stops (JAM carousel) | carousel switch position (move it on its hot glue); C/NO wires to A2/GND |
| carousel servo creeps at rest | set the servo stop point in Setup |
| upload fails | unplug the Bluetooth lead and the battery, then upload over USB |
| phone connects but F is refused (`ERR no STATE`) | STATE wire to D12 missing, or the module has no STATE pin |
| Uno resets when the motor starts | weak cells: the L298N needs about 7 V and up to feed the Uno; use fresh alkaline cells |
| dominoes topple at the exit | add the loop-tape brake (section 14) |
| steering pulls to one side | re-seat the horn one spline, then fine-tune the steering centre in Setup (page 3) |
| a jam message comes back after a key | check that switch's position, lever and wiring |

## Bill of Material and build guide (PDF)

- **Bill of Material (web page):** [open in the browser](https://toolknox.github.io/hawkridge-rc-domino-laying-robot/bill-of-material.html) - click straight through to each part.
- More Hawkridge builds: [browse every project with its parts list](https://toolknox.github.io/?utm_source=github&utm_medium=readme&utm_campaign=rc-domino-laying-robot)
- [Bill of Material (PDF)](docs/RC%20Domino%20Laying%20Robot%20with%20Arduino%20and%20Bluetooth%20-%20Bill%20of%20Material.pdf) - every part to buy, with shop links.
- [Build Guide (PDF)](docs/RC%20Domino%20Laying%20Robot%20with%20Arduino%20and%20Bluetooth%20-%20Build%20Guide.pdf)

## Repository contents

- `firmware/` - Hawkridge's own Arduino Uno firmware (MIT, `firmware/LICENSE`): the sketch `domino_robot/` (`domino_robot.ino`, `domino_logic.h`, `config.h`, `pins.h`), host unit tests in `host-tests/` and a README with the pin map and the Bluetooth commands.
- `print-files/` - the 27 print files (STL) this build uses or offers as alternatives: body halves, back, top, the electronics lids (Bluetooth, plain and USB), gears, drive axle and wheels, crank, collector and ejector arms, wheel support, carousel, steering parts, battery shelf and key caps, unchanged from the original.
- `source/upstream/` - the files attached to the original Instructable (`Instructable, published 2021-01-05`): the STL files in `files/` and the author's step photos and wiring diagram in `images/`; the author's Thingiverse copy files in `thingiverse-4694940/`; and in `github/` the author's original sketch repository (Apache-2.0, pinned commit, Blynk auth token literal replaced with placeholder text).
- `docs/` - this build guide as Markdown and PDF, the Bill of Material PDF, the upstream file manifest with hashes, the Instructable record and its licence record.
- `.github/workflows/firmware.yml` - the firmware check (host tests + Uno compile).
- `images/` - cover image.

## Credits and license

Original design, files and photos: DIY Machines (Lewis), RC Arduino Domino Layer With Bluetooth App Control - https://www.instructables.com/RC-Arduino-Domino-Layer-With-Bluetooth-App-Control/ (Instructable `Instructable, published 2021-01-05`).

Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International (CC BY-NC-SA 4.0) - see `LICENSE.md`. The original Instructable, its print files and photos were published by DIY Machines (Lewis) under CC BY-NC-SA 4.0 (Instructables licence record in `docs/upstream-license.txt`); the Bluetooth lid comes from the author's own Thingiverse copy under the same licence. This remix is shared under the same licence: credit the original author, non-commercial use only, and share changes under the same terms. Two exceptions: the author's original Arduino sketch in `source/upstream/github/` is Apache-2.0 (its `LICENSE` file is kept next to it), and the firmware in `firmware/` was written new by Hawkridge and is MIT licensed (`firmware/LICENSE`).

Changes in this repository: new firmware written by Hawkridge, because the original phone app (Blynk Legacy) was shut down in 2022: plain Bluetooth LE commands from free terminal apps on Android and iPhone, a stop when the phone link drops, jam timeouts and four stored routes editable from the phone (compile- and unit-tested, not yet run on a physical build); the HM-10 STATE pin and a level divider on its RX line; a Bill of Material with US-available parts and every screw size on its own row; and a rewritten build guide. Print files unchanged.
