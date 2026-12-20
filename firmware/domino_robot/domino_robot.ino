// RC Domino Laying Robot - Arduino Uno firmware (Hawkridge firmware, MIT licence).
//
// Firmware written by Hawkridge, not by the original designer. Compile- and unit-tested; not yet run on a physical
// build.
//
// This file only talks to the hardware: it reads the keypad, the two lever switches and the Bluetooth STATE pin,
// passes serial bytes on, and applies what the logic in domino_logic.h decides (motor, servos, LCD, LED, EEPROM).
// User settings: config.h. Pins: pins.h. Board: Arduino Uno (arduino:avr:uno).

#include <EEPROM.h>
#include <LiquidCrystal.h>
#include <Servo.h>

#include "pins.h"
#include "domino_logic.h"

LiquidCrystal lcd(PIN_LCD_RS, PIN_LCD_EN, PIN_LCD_D4, PIN_LCD_D5, PIN_LCD_D6, PIN_LCD_D7);
Servo carouselServo;
Servo steerServo;
dl::Robot robot;

class SerialOut : public dl::Out {
 public:
  void put(char c) override { Serial.write(c); }
};
class EepromSource : public dl::ByteSource {
 public:
  uint8_t at(uint16_t i) override { return EEPROM.read(EEPROM_BASE + i); }
};
SerialOut serialOut;
EepromSource eepromSource;

int8_t appliedMotor = 0;
uint8_t appliedPwm = 0;
uint8_t appliedCarousel = 255;
uint8_t appliedSteer = 255;

static void motorOff() {
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  analogWrite(PIN_MOTOR_ENA, 0);
}

static void applyOutputs(const dl::Outputs& o) {
  if (o.motor != appliedMotor) {
    motorOff();  // always pass through "off" when the direction changes
    if (o.motor > 0) {
      digitalWrite(PIN_MOTOR_IN1, HIGH);
    } else if (o.motor < 0) {
      digitalWrite(PIN_MOTOR_IN2, HIGH);
    }
    appliedMotor = o.motor;
    appliedPwm = 0;
  }
  if (o.pwm != appliedPwm) {
    analogWrite(PIN_MOTOR_ENA, o.pwm);
    appliedPwm = o.pwm;
  }
  if (o.carouselDeg != appliedCarousel) {
    carouselServo.write(o.carouselDeg);
    appliedCarousel = o.carouselDeg;
  }
  if (o.steerDeg != appliedSteer) {
    steerServo.write(o.steerDeg);
    appliedSteer = o.steerDeg;
  }
  digitalWrite(PIN_LINK_LED, o.led ? HIGH : LOW);
}

static void refreshLcd() {
  for (uint8_t row = 0; row < 2; row++) {
    if (robot.lcdDirty(row)) {
      lcd.setCursor(0, row);
      lcd.print(robot.lcdLine(row));
      robot.lcdClean(row);
    }
  }
}

void setup() {
  // 1. Motor off before anything else.
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
  pinMode(PIN_MOTOR_ENA, OUTPUT);
  motorOff();

  // 2. Inputs. D10 (shield backlight) is left as an input on purpose.
  pinMode(PIN_LCD_BACKLIGHT, INPUT);
  pinMode(PIN_CAROUSEL_SWITCH, INPUT_PULLUP);
  pinMode(PIN_EJECTOR_SWITCH, INPUT_PULLUP);
  pinMode(PIN_BT_STATE, INPUT);
  pinMode(PIN_LINK_LED, OUTPUT);
  digitalWrite(PIN_LINK_LED, LOW);

  // 3. Settings from EEPROM (or the defaults in config.h), then the servos: write the safe pose first, then attach,
  //    so the first pulses already hold the carousel still and the steering straight.
  robot.begin(millis(), &serialOut, &eepromSource);
  const dl::Outputs& o = robot.outputs();
  carouselServo.write(o.carouselDeg);
  steerServo.write(o.steerDeg);
  carouselServo.attach(PIN_CAROUSEL_SERVO);
  steerServo.attach(PIN_STEER_SERVO);
  appliedCarousel = o.carouselDeg;
  appliedSteer = o.steerDeg;

  Serial.begin(9600);  // HM-10 default, and the USB serial monitor
  lcd.begin(16, 2);
  refreshLcd();
}

void loop() {
  uint32_t now = millis();
  while (Serial.available() > 0) robot.serialByte((char)Serial.read(), now);

  dl::Inputs in;
  in.keyRaw = (uint16_t)analogRead(PIN_KEYS);
  in.ejector = digitalRead(PIN_EJECTOR_SWITCH) == LOW;
  in.carousel = digitalRead(PIN_CAROUSEL_SWITCH) == LOW;
  in.state = digitalRead(PIN_BT_STATE) == HIGH;
  robot.tick(now, in);

  applyOutputs(robot.outputs());
  refreshLcd();

  if (robot.takeSaveRequest()) {
    for (uint16_t i = 0; i < dl::kBlockSize; i++) EEPROM.update(EEPROM_BASE + i, robot.blockByte(i));
  }
}
