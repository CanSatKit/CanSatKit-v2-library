#include <CanSatKit.h>

using namespace CanSatKit;

Radio radio(433.0,
            Bandwidth_125000_Hz,
            SpreadingFactor_9,
            CodingRate_4_8);

void setup() {
  Serial.begin(115200);

  // radio.begin() returns true if communication with radio module
  // onboard is correct
  bool ok = radio.begin();

  if (ok) {
      // print that radio is ok
      Serial.println("Radio OK!");
      // stop printing radio debug to Serial since everything is OK
      radio.disable_debug();
  } else {
      // print that radio configuration failed...
      Serial.println("Radio failed!");
  }
} 

void loop() {

  // CanSatKitRadio.transmit returns true if there is enough space in
  // radio transmission buffer
  bool ok = radio.transmit("Hello World!");

  if (!ok) {
      // if CanSatKitRadio.transmit returned false -- print that buffer is full
      // to prevent from buffer overflow - increase delay or send less data...
      Serial.println("Transmit buffer full!");
  }

  // adjust delay to prevent from radio transmission buffer overflow
  delay(10);
}