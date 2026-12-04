/*
 * DHT11 Temperature/Humidity & LDR Light Sensor Reader for ROBOTIS OpenCR 1.0
 *
 * Self-contained implementation (no external sensor libraries required).
 * Compatible with OpenCR 1.0 Arduino core (STM32F746ZGT6 @ 216 MHz).
 *
 * Wiring (OpenCR 1.0 -> DHT11):
 *   3.3V (or 5V) -> VCC
 *   GND          -> GND
 *   Digital Pin  -> DATA (with 4.7k - 10k ohm pull-up resistor to VCC recommended)
 *
 * Wiring (OpenCR 1.0 -> 3-Pin LDR Module):
 *   3.3V         -> VCC   (IMPORTANT: use 3.3V, OpenCR analog pins are 3.3V max)
 *   GND          -> GND
 *   A0           -> AO / SIG
 */

#include <stdint.h>

constexpr uint8_t DHT11_PIN = 4;                  // OpenCR Arduino header digital pin
constexpr uint8_t LDR_PIN = A0;                   // OpenCR analog pin A0 (pin 16)
constexpr unsigned long READ_INTERVAL_MS = 2000;  // DHT11 minimum interval: 1-2 s

// OpenCR STM32F746 ADC configuration (3.3V reference, 12-bit native resolution)
constexpr uint8_t ADC_RESOLUTION_BITS = 12;
constexpr uint16_t ADC_MAX_VALUE = (1U << ADC_RESOLUTION_BITS) - 1; // 4095
constexpr float ADC_VREF_V = 3.3f;
constexpr uint8_t LDR_SAMPLE_COUNT = 16;
constexpr bool LDR_ACTIVE_LOW = true; // Set true if your LDR module's voltage drops in bright light

enum class DhtStatus : uint8_t {
  OK = 0,
  TIMEOUT_START_ACK_HIGH,
  TIMEOUT_RESPONSE_START,
  TIMEOUT_RESPONSE_LOW_END,
  TIMEOUT_RESPONSE_HIGH_END,
  TIMEOUT_BIT_LOW,
  TIMEOUT_BIT_HIGH,
  CHECKSUM_ERROR,
  EMPTY_DATA
};

struct Dht11Reading {
  float temperatureC;
  float humidityPct;
  DhtStatus status;
};

struct LdrReading {
  uint16_t raw;
  float voltage;
  float lightPct;
  bool valid;
};

static bool waitForLevel(uint8_t pin, uint8_t targetLevel, uint32_t timeoutUs, uint32_t *elapsedUs = nullptr) {
  uint32_t start = micros();
  while (digitalRead(pin) != targetLevel) {
    if ((uint32_t)(micros() - start) > timeoutUs) {
      if (elapsedUs != nullptr) {
        *elapsedUs = (uint32_t)(micros() - start);
      }
      return false;
    }
  }
  if (elapsedUs != nullptr) {
    *elapsedUs = (uint32_t)(micros() - start);
  }
  return true;
}

Dht11Reading readDht11(uint8_t pin) {
  Dht11Reading result{0.0f, 0.0f, DhtStatus::OK};
  uint8_t data[5] = {0, 0, 0, 0, 0};

  // 1. Send start signal: pull LOW for >= 18 ms, then release to pull-up
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  delay(20);
  pinMode(pin, INPUT_PULLUP);

  // Wait for host pull-up to settle HIGH, then DHT11 to pull LOW (20-40 us)
  if (!waitForLevel(pin, HIGH, 50)) {
    result.status = DhtStatus::TIMEOUT_START_ACK_HIGH;
    return result;
  }
  if (!waitForLevel(pin, LOW, 100)) {
    result.status = DhtStatus::TIMEOUT_RESPONSE_START;
    return result;
  }

  // 2. DHT11 response pulse: ~80 us LOW followed by ~80 us HIGH
  if (!waitForLevel(pin, HIGH, 120)) {
    result.status = DhtStatus::TIMEOUT_RESPONSE_LOW_END;
    return result;
  }
  if (!waitForLevel(pin, LOW, 120)) {
    result.status = DhtStatus::TIMEOUT_RESPONSE_HIGH_END;
    return result;
  }

  // 3. Read 40 bits (5 bytes, MSB first)
  for (uint8_t i = 0; i < 40; i++) {
    // Each bit begins with ~50 us LOW
    if (!waitForLevel(pin, HIGH, 100)) {
      result.status = DhtStatus::TIMEOUT_BIT_LOW;
      return result;
    }

    // Measure HIGH pulse width: ~26-28 us = '0', ~70 us = '1'
    uint32_t highUs = 0;
    if (!waitForLevel(pin, LOW, 120, &highUs)) {
      result.status = DhtStatus::TIMEOUT_BIT_HIGH;
      return result;
    }

    data[i / 8] <<= 1;
    if (highUs > 45) {
      data[i / 8] |= 1;
    }
  }

  // 4. Verify checksum and guard against all-zero reads
  uint8_t checksum = (uint8_t)(data[0] + data[1] + data[2] + data[3]);
  if (data[4] != checksum) {
    result.status = DhtStatus::CHECKSUM_ERROR;
    return result;
  }
  if (data[0] == 0 && data[1] == 0 && data[2] == 0 && data[3] == 0) {
    result.status = DhtStatus::EMPTY_DATA;
    return result;
  }

  // DHT11 stores integer and fractional (tenths) parts in bytes 0..3
  result.humidityPct = data[0] + (data[1] * 0.1f);
  int8_t tempFrac = (data[3] & 0x7F);
  float temp = data[2] + (tempFrac * 0.1f);
  if (data[3] & 0x80) {
    temp = -temp;
  }
  result.temperatureC = temp;

  return result;
}

LdrReading readLdr(uint8_t pin, uint8_t samples = LDR_SAMPLE_COUNT) {
  LdrReading result{0, 0.0f, 0.0f, false};
  constexpr uint32_t INVALID_ADC = static_cast<uint32_t>(-1);

  if (samples == 0) {
    samples = 1;
  }

  // Dummy read to let the STM32 ADC sample-and-hold capacitor settle
  if (analogRead(pin) == INVALID_ADC) {
    return result;
  }

  uint32_t sum = 0;
  for (uint8_t i = 0; i < samples; i++) {
    uint32_t sample = analogRead(pin);
    if (sample == INVALID_ADC) {
      return result;
    }
    sum += sample;
    delayMicroseconds(50);
  }

  float avgRaw = static_cast<float>(sum) / samples;
  result.raw = static_cast<uint16_t>(avgRaw + 0.5f);
  result.voltage = avgRaw * (ADC_VREF_V / ADC_MAX_VALUE);

  float pct = (avgRaw / ADC_MAX_VALUE) * 100.0f;
  result.lightPct = LDR_ACTIVE_LOW ? (100.0f - pct) : pct;
  result.valid = true;

  return result;
}

const char *statusToString(DhtStatus status) {
  switch (status) {
    case DhtStatus::OK:                        return "OK";
    case DhtStatus::TIMEOUT_START_ACK_HIGH:    return "Timeout waiting for pull-up HIGH";
    case DhtStatus::TIMEOUT_RESPONSE_START:    return "Timeout waiting for sensor response";
    case DhtStatus::TIMEOUT_RESPONSE_LOW_END:  return "Timeout during sensor response LOW";
    case DhtStatus::TIMEOUT_RESPONSE_HIGH_END: return "Timeout during sensor response HIGH";
    case DhtStatus::TIMEOUT_BIT_LOW:           return "Timeout waiting for bit start";
    case DhtStatus::TIMEOUT_BIT_HIGH:          return "Timeout measuring bit HIGH pulse";
    case DhtStatus::CHECKSUM_ERROR:            return "Checksum mismatch";
    case DhtStatus::EMPTY_DATA:                return "All-zero reading (check wiring)";
    default:                                   return "Unknown error";
  }
}

unsigned long lastReadMs = 0;

void setup() {
  Serial.begin(115200);
  // Wait briefly for USB Serial without blocking standalone battery operation
  while (!Serial && millis() < 3000) {
    delay(10);
  }

  analogReadResolution(ADC_RESOLUTION_BITS); // Enable 12-bit ADC (0-4095); keep A0 in analog mode
  pinMode(DHT11_PIN, INPUT_PULLUP);
  delay(1000); // Allow DHT11 to stabilize after power-on

  Serial.println("OpenCR 1.0 DHT11 & LDR Reader Initialized");
}

void loop() {
  unsigned long now = millis();
  if (now - lastReadMs < READ_INTERVAL_MS) {
    return;
  }
  lastReadMs = now;

  Dht11Reading dht = readDht11(DHT11_PIN);
  if (dht.status == DhtStatus::OK) {
    Serial.print("Humidity: ");
    Serial.print(dht.humidityPct, 1);
    Serial.print(" %  |  Temperature: ");
    Serial.print(dht.temperatureC, 1);
    Serial.print(" C");
  } else {
    Serial.print("DHT11 Error: ");
    Serial.print(statusToString(dht.status));
  }

  LdrReading ldr = readLdr(LDR_PIN);
  if (ldr.valid) {
    Serial.print("  |  LDR Raw: ");
    Serial.print(ldr.raw);
    Serial.print(" (");
    Serial.print(ldr.voltage, 2);
    Serial.print(" V, ");
    Serial.print(ldr.lightPct, 1);
    Serial.println(" %)");
  } else {
    Serial.println("  |  LDR Error: Invalid analog pin");
  }
}
