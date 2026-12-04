# OpenCR 1.0 — DHT11 Sensor Reader

Arduino sketch for reading temperature and relative humidity from a **DHT11** sensor on a **ROBOTIS OpenCR 1.0** board without external library dependencies.

## Files

- [`dht11_opencr/dht11_opencr.ino`](dht11_opencr/dht11_opencr.ino) — Self-contained bit-bang DHT11 driver and serial monitor example.

## Wiring

| DHT11 Pin | OpenCR 1.0 Pin | Notes |
| --- | --- | --- |
| `VCC` | `3.3V` | OpenCR GPIO operates at 3.3V logic; 3.3V VCC matches logic levels cleanly (most DHT11 modules support 3.0V–5.5V) |
| `GND` | `GND` | Common ground |
| `DATA` | Digital Pin `4` | Configurable via `DHT11_PIN`; add a `4.7kΩ`–`10kΩ` pull-up resistor between `DATA` and `VCC` if your module does not include one |

## Usage

1. Open `dht11_opencr/dht11_opencr.ino` in the Arduino IDE with the **OpenCR** board package installed (**Tools → Board → OpenCR Board → OpenCR**).
2. Select the OpenCR serial port and upload the sketch.
3. Open the Serial Monitor at **115200 baud** to view readings every 2 seconds.
