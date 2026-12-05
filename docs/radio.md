# Radio

`CanSatKit::Radio` drives the SX1278 LoRa module of the CanSat Kit v2 board.
Received frames are stored in a buffer by an interrupt, so nothing is lost while your sketch is busy (for example in `delay()` or writing to the SD card). Transmitted frames are queued and sent one after another in the background.

Both buffers hold 10 frames of the maximum size (the receive buffer holds at most 255 frames, however short). A frame carries up to 254 bytes of text, or 255 bytes of binary data.

## Setup

```cpp
#include <CanSatKit.h>
using namespace CanSatKit;

Radio radio(433.0,                // frequency in MHz
            Bandwidth_125000_Hz,
            SpreadingFactor_9,
            CodingRate_4_8);

void setup() {
  Serial.begin(115200);
  if (!radio.begin()) {
    Serial.println("Radio failed!");
  }
}
```

The same frequency, bandwidth, spreading factor and coding rate must be set on the transmitter and the receiver.
Check the CanSat and local regulations for allowed frequencies and bandwidths.

Bitrate = bandwidth / 2^spreadingFactor * codingRate. Lower bitrate means longer range.

The transmit power is +20 dBm (PA_BOOST). Low data rate optimisation is switched on for every spreading factor. A third-party LoRa receiver must enable it too.

| Parameter | Constants |
|---|---|
| Bandwidth | `Bandwidth_7800_Hz`, `Bandwidth_10400_Hz`, `Bandwidth_15600_Hz`, `Bandwidth_20800_Hz`, `Bandwidth_31250_Hz`, `Bandwidth_41700_Hz`, `Bandwidth_62500_Hz`, `Bandwidth_125000_Hz`, `Bandwidth_250000_Hz`, `Bandwidth_500000_Hz` |
| Spreading factor | `SpreadingFactor_7` to `SpreadingFactor_12` |
| Coding rate | `CodingRate_4_5`, `CodingRate_4_6`, `CodingRate_4_7`, `CodingRate_4_8` |

## Methods

| Method | Description |
|---|---|
| `bool begin()` | Configures the module and starts receiving. Returns `false` if the module does not answer or the frequency is outside 137-525 MHz. May be called again (e.g. after changing settings); it empties both buffers. |
| `bool transmit(const char* str)` | Queues a text frame. Returns `false` if the queue is full, the text is longer than 254 characters or `begin()` has not succeeded. |
| `bool transmit(String str)` | Same, for `String`. |
| `bool transmit(Frame frame)` | Same, for a `Frame`. |
| `bool transmit(const uint8_t* data, uint8_t length)` | Queues a binary frame, 1 to 255 bytes. |
| `void flush()` | Waits until every queued frame has been sent. |
| `bool tx_fifo_empty()` | `true` when the transmit queue is empty. |
| `uint8_t available()` | Number of received frames waiting in the buffer. |
| `void receive(char* data)` | Waits for a frame and copies it as a null-terminated string (also for binary frames, which carry no terminator). `data` must hold 256 bytes. |
| `void receive(uint8_t* data, uint8_t& length)` | Waits for a frame and copies it as binary data, `length` receives the size. |
| `uint32_t lost_frames()` | Number of received frames lost since `begin()` (receive buffer full, or the radio interrupt held off too long - see below). Lost frames are never delivered; every frame `receive()` returns is complete. |
| `int get_rssi_last()` | Signal strength of the last received frame, in dBm. |
| `int get_rssi_now()` | Current signal strength, in dBm. |
| `void disable_debug()` | Stops the `[radio] ...` messages on `Serial`. |

`receive()` blocks until a frame arrives. Check `available()` first if the sketch has other work to do.

Use the radio (and the SD card, which shares its SPI bus) from `setup()`/`loop()` only, not from the second core (`setup1()`/`loop1()`): the radio interrupt is only held off on the core that runs it.

### Receiving while writing to the SD card

The radio and the SD card share the SPI bus, so the radio interrupt waits while the `SD` library talks to the card. After a write the card needs time to store the data, and the `SD` library waits for it without letting go of the bus: the radio interrupt then waits up to about 60 ms (measured with a 128 MB card; the SD specification allows up to 250 ms). A frame that completes during such a pause is read right after it. If a second frame completes too, both are delivered when they fit the radio's 256-byte buffer together; otherwise, and for three or more frames, the older ones are dropped and counted by `lost_frames()`. A frame is never delivered damaged.

This only matters for short frames at fast settings. With the default settings (125 kHz, SF9) even a 2-byte frame takes 116 ms in the air, so at most one frame completes during a pause and none is lost. At 500 kHz / SF7 a 10-byte frame takes about 15 ms: sent back to back to a receiver that writes every frame to the card, up to about 12% of them were lost. With fast settings, keep frames further apart than the card's longest pause (about 60 ms on the tested card) or write to the card less often (e.g. collect frames and write them every few seconds).

## Frame

`CanSatKit::Frame` builds a frame the same way you print to `Serial`:

```cpp
Frame frame;
frame.print("T=");
frame.print(temperature, 2);
frame.print(";P=");
frame.print(pressure, 2);
radio.transmit(frame);
Serial.println(frame);   // a Frame can be printed as a string
frame.clear();
```

`frame.size` is the current length. Printing past 254 characters is ignored.

## Debug messages

The library prints diagnostics on `Serial` prefixed with `[radio]`:

| Message | Meaning |
|---|---|
| `Not responding!` | `begin()` could not talk to the module. |
| `Frequency out of range (137-525 MHz)!` | `begin()` was given a frequency the SX1278 cannot use. |
| `not started - call begin() first!` | `transmit()` before a successful `begin()`. |
| `CRC fail!` | A frame arrived damaged and was dropped. Usually mismatched settings or a weak signal. |
| `frame without CRC dropped!` | A frame sent without a CRC (another LoRa library) was dropped. |
| `RX buffer full!` | Ten frames are waiting and a new one was dropped. Call `receive()` more often. |
| `frames lost: interrupt held off too long (SD card busy?)` | Frames arrived while the SPI bus was busy for too long and were dropped (see above). |
| `missed frame recovered` | A frame that completed while the SPI bus was busy was read late, intact. Information only. |
| `TX buffer full!` | `transmit()` was called with the queue full. Send less or slower. |
| `empty frame!` | `transmit()` was called with zero bytes. |
| `frame too long!` | `transmit()` was called with a text longer than 254 characters. |

Call `radio.disable_debug()` after `begin()` to silence them.
