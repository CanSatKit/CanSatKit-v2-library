// Save measurements on the microSD card while sending them by radio.
// The card and the radio share one SPI bus - the library takes care of it,
// you can use both at the same time.
#include <CanSatKit.h>
#include <SD.h>

using namespace CanSatKit;

Radio radio(433.0,
            Bandwidth_125000_Hz,
            SpreadingFactor_9,
            CodingRate_4_8);

Frame frame;
int counter = 0;

void setup() {
  Serial.begin(115200);
  pinMode(Pins::LED, OUTPUT);

  // start the card - the chip select pin of the CanSat Kit board is Pins::SD::ChipSelect
  if (!SD.begin(Pins::SD::ChipSelect)) {
    Serial.println("SD card failed or not present!");
    // blink fast forever to signal the problem
    while (true) {
      digitalWrite(Pins::LED, !digitalRead(Pins::LED));
      delay(100);
    }
  }
  Serial.println("SD card OK");

  radio.begin();
}

void loop() {
  // prepare one line of data - here just a counter and the uptime in ms
  frame.print(counter);
  frame.print(';');
  frame.print(millis());
  counter++;

  // append the line to a file on the card
  // FILE_WRITE opens the file for appending, close() makes sure the data is saved
  File file = SD.open("log.csv", FILE_WRITE);
  if (file) {
    file.println(frame);
    file.close();
    digitalWrite(Pins::LED, HIGH);
  } else {
    Serial.println("Cannot open log.csv!");
    digitalWrite(Pins::LED, LOW);
  }

  // send the same line by radio and show it on the serial monitor
  radio.transmit(frame);
  Serial.println(frame);

  frame.clear();
  delay(1000);
}
