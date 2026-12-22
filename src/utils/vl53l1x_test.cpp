/**
 * VL53L1X Time-of-Flight Sensor Test Utility
 *
 * Tests the VL53L1X ToF distance sensor with visual feedback.
 * Reads distance measurements and displays them with a color-coded LED.
 *
 * Color coding (easy to read):
 * - Blue: Very close (0-100mm)
 * - Cyan: Close (100-300mm)
 * - Green: Medium (300-600mm)
 * - Yellow: Far (600-1000mm)
 * - Red: Very far (1000-2000mm)
 * - Magenta: Out of range (>2000mm)
 */

#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>
#include <FastLED.h>

#define I2C_SDA 17
#define I2C_SCL 18
#define RGB_LED_PIN 8

// Medium = what the ears use. Long = this test's old setting.
const VL53L1X::DistanceMode DISTANCE_MODE = VL53L1X::Medium;

VL53L1X sensor;
CRGB onboard_led[1];

// Map distance to color with easy-to-read gradient
CRGB distanceToColor(uint16_t distance)
{
  if (distance < 10)
  {
    // Extremely close: Deep purple (almost touching)
    return CRGB(128, 0, 128);
  }
  else if (distance < 200)
  {
    // High resolution close range: Purple through Blue to Cyan
    // 10-70mm: Purple to Blue
    // 70-130mm: Blue to Cyan
    // 130-200mm: Cyan to light cyan
    if (distance < 70)
    {
      uint8_t blend = map(distance, 10, 70, 0, 255);
      return CRGB(128 - blend / 2, 0, 128 + blend / 2); // Purple to Blue
    }
    else if (distance < 130)
    {
      uint8_t blend = map(distance, 70, 130, 0, 255);
      return CRGB(0, blend, 255); // Blue to Cyan
    }
    else
    {
      uint8_t blend = map(distance, 130, 200, 0, 255);
      return CRGB(0, 255, 255 - blend / 3); // Cyan to light cyan
    }
  }
  else if (distance < 300)
  {
    // Close: Cyan to Green gradient
    uint8_t blend = map(distance, 200, 300, 0, 255);
    return CRGB(0, 255, 170 - blend * 170 / 255);
  }
  else if (distance < 600)
  {
    // Medium: Green gradient
    uint8_t blend = map(distance, 300, 600, 0, 255);
    return CRGB(0, 255, 0);
  }
  else if (distance < 1000)
  {
    // Far: Green to Yellow gradient
    uint8_t blend = map(distance, 600, 1000, 0, 255);
    return CRGB(blend, 255, 0);
  }
  else if (distance < 2000)
  {
    // Very far: Yellow to Red gradient
    uint8_t blend = map(distance, 1000, 2000, 0, 255);
    return CRGB(255, 255 - blend, 0);
  }
  else
  {
    // Out of range: Magenta
    return CRGB::Magenta;
  }
}

// Bus clear (I2C spec UM10204, 3.1.16): a reset in the middle of a transfer can leave a
// device half-way through sending a byte, so the first transfer after boot fails.
// Nine clock pulses let it finish its byte; a STOP condition then frees the bus.
void clearI2cBus()
{
  pinMode(I2C_SDA, OUTPUT_OPEN_DRAIN);
  pinMode(I2C_SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(I2C_SDA, HIGH);
  digitalWrite(I2C_SCL, HIGH);
  delayMicroseconds(10);
  for (int pulse = 0; pulse < 9; pulse++)
  {
    digitalWrite(I2C_SCL, LOW);
    delayMicroseconds(10);
    digitalWrite(I2C_SCL, HIGH);
    delayMicroseconds(10);
  }
  // STOP: SDA rises while SCL is high.
  digitalWrite(I2C_SCL, LOW);
  delayMicroseconds(10);
  digitalWrite(I2C_SDA, LOW);
  delayMicroseconds(10);
  digitalWrite(I2C_SCL, HIGH);
  delayMicroseconds(10);
  digitalWrite(I2C_SDA, HIGH);
  delayMicroseconds(10);
}

void setup()
{
  delay(2000);
  Serial.begin(115200);
  Serial.println("\nVL53L1X ToF Sensor Test with LED Feedback");

  // Initialize LED
  FastLED.addLeds<SK6812, RGB_LED_PIN>(onboard_led, 1);
  FastLED.setBrightness(50); // Not too bright
  onboard_led[0] = CRGB::Black;
  FastLED.show();

  // Initialize I2C and sensor
  clearI2cBus();
  Wire.begin(I2C_SDA, I2C_SCL, 100000);

  sensor.setTimeout(500);
  if (!sensor.init())
  {
    Serial.println("Failed to detect and initialize VL53L1X sensor!");
    // Flash red on error
    while (1)
    {
      onboard_led[0] = CRGB::Red;
      FastLED.show();
      delay(200);
      onboard_led[0] = CRGB::Black;
      FastLED.show();
      delay(200);
    }
  }

  sensor.setDistanceMode(DISTANCE_MODE);
  sensor.setMeasurementTimingBudget(50000);
  sensor.startContinuous(50);

  Serial.println("VL53L1X initialized successfully!");
  Serial.println("Distance ranges (high resolution close range):");
  Serial.println("  <10mm: Deep Purple");
  Serial.println("  10-70mm: Purple to Blue");
  Serial.println("  70-130mm: Blue to Cyan");
  Serial.println("  130-200mm: Cyan to Light Cyan");
  Serial.println("  200-300mm: Cyan to Green");
  Serial.println("  300-600mm: Green");
  Serial.println("  600-1000mm: Yellow");
  Serial.println("  1000-2000mm: Red");
  Serial.println("  >2000mm: Magenta");
}

void loop()
{
  // Read the active pixel count before read() clears the measurement.
  // The sensor switches pixels off when a lot of light comes back.
  while (!sensor.dataReady())
  {
  }
  const float activePixels = sensor.readReg16Bit(VL53L1X::RESULT__DSS_ACTUAL_EFFECTIVE_SPADS_SD0) / 256.0f;
  const uint16_t distance = sensor.read(false);

  Serial.printf(">distance:%u\n", distance);
  Serial.printf(">status:%u\n", sensor.ranging_data.range_status);
  Serial.printf(">signal:%f\n", sensor.ranging_data.peak_signal_count_rate_MCPS);
  Serial.printf(">ambient:%f\n", sensor.ranging_data.ambient_count_rate_MCPS);
  Serial.printf(">pixels:%f\n", activePixels);
  Serial.printf(">signalPerPixel:%f\n", sensor.ranging_data.peak_signal_count_rate_MCPS / activePixels);

  onboard_led[0] = distanceToColor(distance);
  FastLED.show();
}
