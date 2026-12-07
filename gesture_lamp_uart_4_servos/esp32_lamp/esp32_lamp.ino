#include <Arduino.h>
#include <math.h>

constexpr int LAMP_PIN = 4;
constexpr float FADE_HZ = 3.0f;

void setup() {
  pinMode(LAMP_PIN, OUTPUT);
  analogWriteResolution(LAMP_PIN, 8);
  analogWriteFrequency(LAMP_PIN, 20000);  // PWM carrier: 20 kHz
  analogWrite(LAMP_PIN, 0);
}

void loop() {
  float t = (micros() % 1000000UL) / 1000000.0f;
  float brightness = 0.5f - 0.5f * cosf(2.0f * PI * FADE_HZ * t);

  analogWrite(LAMP_PIN, lroundf(255.0f * brightness));
  delay(1);
}