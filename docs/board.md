# CanSat Kit v2 board

Rev. 2.0 board built around the **RP2350A** microcontroller (dual core, 16 MB flash).
Program it with the [arduino-pico](https://github.com/earlephilhower/arduino-pico) core, board **Generic RP2350**, flash size **16MB (no FS)**.

## On-board peripherals

| Peripheral | Part | Connection | In the library |
|---|---|---|---|
| LoRa radio | Ai-Thinker Ra-01 (SX1278, 433 MHz), SMA antenna connector | SPI0, chip select GPIO17, DIO0 GPIO20 | `Radio` class, pins handled internally |
| microSD card | push-pull socket, SPI mode | SPI0, chip select GPIO21 | `Pins::SD::ChipSelect`, use with the `SD` library |
| User LED | green | GPIO25 | `Pins::LED` |
| USB | USB-C, USB 2.0 | | `Serial` |
| Power LEDs | red, one per rail | 3.3 V and 5 V | |

The radio and the microSD card share the SPI0 bus (MISO GPIO16, SCK GPIO18, MOSI GPIO19). The library masks the radio interrupt during every SPI transaction, so the `SD` library and the radio can be used at the same time - from the first core (`setup()`/`loop()`) only.

A microSD card powers up in SD mode, in which it ignores its chip select and answers on MOSI whenever bus traffic happens to look like an SD command - this corrupts what is written to the radio. `radio.begin()` (and `SD.begin()`) switch the card to SPI mode, where it ignores the bus while deselected. If you connect another SPI device to SPI0 while a card is inserted, call one of them before talking to that device.

There are no sensors on the board. The BMP280 pressure sensor from the kit connects to the I2C header pins.

## Pins available on the expansion headers

| Function | GPIO | Library constant | Notes |
|---|---|---|---|
| I2C SDA | 4 | `Pins::I2C::SDA` | 4.7k pull-up on board, default `Wire` |
| I2C SCL | 5 | `Pins::I2C::SCL` | 4.7k pull-up on board, default `Wire` |
| ADC0 | 26 | `Pins::ADC0` | `analogRead`, 3.3 V max |
| ADC1 | 27 | `Pins::ADC1` | |
| ADC2 | 28 | `Pins::ADC2` | |
| ADC3 | 29 | `Pins::ADC3` | |
| UART0 TX / RX | 0 / 1 | | default `Serial1` |
| Free GPIO | 2, 3, 6 to 15, 22 to 24 | | GPIO22 goes to radio DIO1 through R44, which is not fitted; if you fit R44, GPIO22 is no longer free |
| SPI0 MISO / SCK / MOSI | 16 / 18 / 19 | | shared with radio and SD card |
| LED | 25 | `Pins::LED` | |

GPIO17, GPIO20 and GPIO21 are used by the radio and the SD card and are not on the headers.

## Header J10 (2x10)

| Pin | Net | Pin | Net |
|---|---|---|---|
| 1 | 3.3V | 2 | 3.3V |
| 3 | VRAW | 4 | VRAW |
| 5 | GPIO29 / ADC3 | 6 | GPIO28 / ADC2 |
| 7 | GPIO27 / ADC1 | 8 | GPIO26 / ADC0 |
| 9 | GPIO1 | 10 | GPIO0 |
| 11 | GPIO3 | 12 | GPIO2 |
| 13 | GPIO5 / SCL | 14 | GPIO4 / SDA |
| 15 | GPIO7 | 16 | GPIO6 |
| 17 | GPIO9 | 18 | GPIO8 |
| 19 | GND | 20 | GND |

## Header J11 (2x11)

| Pin | Net | Pin | Net |
|---|---|---|---|
| 1 | 5V | 2 | 5V |
| 3 | SWCLK | 4 | SWDIO |
| 5 | RUN | 6 | BOOT |
| 7 | GND | 8 | GPIO25 / LED |
| 9 | GPIO24 | 10 | GPIO23 |
| 11 | GPIO22 | 12 | GPIO19 / MOSI |
| 13 | GPIO18 / SCK | 14 | GPIO16 / MISO |
| 15 | GPIO15 | 16 | GPIO14 |
| 17 | GPIO13 | 18 | GPIO12 |
| 19 | GPIO11 | 20 | GPIO10 |
| 21 | GND | 22 | GND |

`RUN` low resets the board. `BOOT` held low while powering on enters the USB bootloader (the board appears as a USB drive).

## Power

- USB-C, or a battery on the `BAT` terminal through the `RBL` (remove before launch) terminal.
- Battery input: 2.7 V to 14 V, protected against reverse polarity and over-current by an eFuse.
- Two buck-boost converters supply 3.3 V and 5 V. `VRAW` on the header is the unregulated input.
- Battery voltage is not measured on board. Use a resistor divider to an ADC pin if you need it.
