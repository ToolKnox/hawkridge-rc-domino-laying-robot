// RC Domino Laying Robot - pin map (Hawkridge firmware, MIT licence). Matches docs/firmware-spec.md "Pin map".
#pragma once
#include <Arduino.h>

// 1602 LCD keypad shield
const uint8_t PIN_LCD_RS = 8;
const uint8_t PIN_LCD_EN = 9;
const uint8_t PIN_LCD_D4 = 4;
const uint8_t PIN_LCD_D5 = 5;
const uint8_t PIN_LCD_D6 = 6;
const uint8_t PIN_LCD_D7 = 7;
const uint8_t PIN_KEYS = A0;          // resistor ladder
const uint8_t PIN_LCD_BACKLIGHT = 10; // left as INPUT on purpose (backlight stays on, no short on clone shields)

// L298N motor driver
const uint8_t PIN_MOTOR_ENA = 3;      // PWM speed
const uint8_t PIN_MOTOR_IN1 = A1;
const uint8_t PIN_MOTOR_IN2 = A5;

// Limit switches (C to GND, NO to the pin, internal pull-up, LOW = pressed)
const uint8_t PIN_CAROUSEL_SWITCH = A2;
const uint8_t PIN_EJECTOR_SWITCH = A3;

// Servos
const uint8_t PIN_STEER_SERVO = 11;
const uint8_t PIN_CAROUSEL_SERVO = 2;

// Bluetooth LE module on the hardware serial port (D0 RX, D1 TX at 9600 baud)
const uint8_t PIN_BT_STATE = 12;      // HIGH while a phone is connected (INPUT, no pull-up)
const uint8_t PIN_LINK_LED = 13;      // LED in the Bluetooth lid (220 ohm to the anode)

const uint16_t EEPROM_BASE = 0;       // settings + routes block (141 bytes)
