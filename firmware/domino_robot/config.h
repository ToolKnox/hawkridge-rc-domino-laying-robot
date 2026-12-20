// RC Domino Laying Robot - user settings (Hawkridge firmware, MIT licence).
//
// =====================  EDIT HERE  =====================
// Everything a builder may want to change lives in this file. Pin numbers are in pins.h.
// Values marked "Setup" can also be changed on the robot (keypad Setup screen) and are then stored in EEPROM;
// the values below are only the factory defaults used when the EEPROM holds no valid settings.
#pragma once

// ---- Stored routes (programmes) --------------------------------------------------------------
// A route is up to 16 moves separated by commas. A move is:
//   direction  F (forward, lays dominoes) or B (backward, laying is switched off for it)
//   steering   S (straight), L (left) or R (right)
//   count      1..99  (dominoes for F, the same distance in crank turns for B)
// Example: "FS4,FR4,FL4,BS4". Routes can also be replaced from the phone with W1=... to W4=... .
#define DEFAULT_ROUTE_1 "FS1"                  // lay one domino (first test)
#define DEFAULT_ROUTE_2 "FS24"                 // a straight run
#define DEFAULT_ROUTE_3 "FS4,FR4,FL4,BS4"      // short demo with a reverse
#define DEFAULT_ROUTE_4 "FS19,FR19,FS19,FL19"  // S-bend

// ---- Drive motor ------------------------------------------------------------------------------
#define CFG_MOTOR_PWM        120   // Setup. 60..200 (speed of the TT motor through the L298N ENA pin)
#define CFG_MOTOR_PWM_MIN    60
#define CFG_MOTOR_PWM_MAX    200
#define CFG_CYCLE_RUN_ON_MS  300   // keep turning this long after the ejector switch closes
#define CFG_CYCLE_TIMEOUT_MS 4000  // ejector switch not closed within this time -> stop, "JAM ejector"

// ---- Carousel (continuous rotation servo) -----------------------------------------------------
#define CFG_CAROUSEL_NEUTRAL 91    // Setup. 80..100, the pulse at which your servo stands still
#define CFG_CAROUSEL_RUN_OFS 14    // stack step speed: neutral + 14
#define CFG_CAROUSEL_BUMP_OFS 13   // short reverse "bump": neutral - 13
#define CFG_STEP_BUMP_MS     170   // bump at the end of a stack step
#define CFG_SMALL_BUMP_MS    30    // bump after a phone drive cycle or a steering change
#define CFG_BUMP_PAUSE_MS    100   // pause at neutral before a bump
#define CFG_PARK_RUN_OFS     9     // run to the empty (firebreak) position: neutral + 9
#define CFG_PARK_SETTLE_OFS  11    // then settle: neutral - 11
#define CFG_PARK_SETTLE_MS   110
#define CFG_UNPARK_STEPS     7     // stack steps that bring the carousel back from the firebreak position
#define CFG_CAROUSEL_TIMEOUT_MS 5000 // carousel switch edge not seen within this -> stop, "JAM carousel"
#define CFG_STACK_HEIGHT     22    // crank turns per stack (19 dominoes + 3 empty turns = gap)
#define CFG_STACK_COUNT      7

// ---- Steering (180 degree servo) --------------------------------------------------------------
#define CFG_STEER_CENTRE     90    // Setup ("steering trim"), 80..100
#define CFG_STEER_PROG       40    // degrees for L / R in routes and for SL / SR
#define CFG_STEER_MAX        40    // limit for the phone S<n> command; never set above 60

// ---- Phone link (HM-10 / AT-09 Bluetooth LE module) -------------------------------------------
#define CFG_LINK_UP_MS       800   // STATE must be HIGH this long before the link counts as up
#define CFG_LINK_LOSS_MS     300   // STATE LOW this long -> motor off, "Link lost"
#define CFG_AT_DISCARD_MS    1000  // ignore the module's reply to AT+PIO11 for this long

// ---- Keypad -----------------------------------------------------------------------------------
#define CFG_KEY_SET          0     // Setup. 0 = shield V1.0 thresholds, 1 = shield V1.1 thresholds
#define CFG_KEY_DEBOUNCE_MS  30
// =====================  END OF SETTINGS  =====================
