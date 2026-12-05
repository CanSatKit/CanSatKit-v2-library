# CanSat Kit v2 library

[![Compile examples](https://github.com/CanSatKit/CanSatKit-v2-library/actions/workflows/compile.yml/badge.svg)](https://github.com/CanSatKit/CanSatKit-v2-library/actions/workflows/compile.yml)

Arduino library for the **CanSat Kit v2** board (RP2350, SX1278 LoRa radio, microSD).

For the previous SAMD21-based CanSat Kit board use [CanSatKitLibrary](https://github.com/CanSatKit/CanSatKitLibrary).

## Setup

1. Install the [arduino-pico](https://github.com/earlephilhower/arduino-pico) core. In Arduino IDE open *File > Preferences* and add to *Additional boards manager URLs*:
   ```
   https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json
   ```
   then install **Raspberry Pi Pico/RP2040/RP2350** in *Tools > Board > Boards Manager*.
2. Select the board: *Tools > Board > Raspberry Pi Pico/RP2040/RP2350 > Generic RP2350*, and set *Tools > Flash Size* to **16MB (no FS)**.
3. Install this library: *Sketch > Include Library > Add .ZIP Library*, or clone this repository into your Arduino `libraries` folder.
4. Open *File > Examples > CanSat Kit v2 library > HelloCanSat* and upload.

## Quick start

```cpp
#include <CanSatKit.h>
using namespace CanSatKit;

Radio radio(433.0, Bandwidth_125000_Hz, SpreadingFactor_9, CodingRate_4_8);

void setup() {
  Serial.begin(115200);
  radio.begin();
}

void loop() {
  radio.transmit("Hello CanSat!");
  delay(1000);
}
```

## Documentation

- [Board pinout](docs/board.md)
- [Radio](docs/radio.md)
- [BMP280 pressure sensor](docs/BMP280.md)
- [Examples](examples/)

## Tests

`tests/` contains a two-board radio test based on ArduinoUnit, see [tests/README.md](tests/README.md).
