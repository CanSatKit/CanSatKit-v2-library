#include <CanSatKit.h>
#include <cmath>

using namespace CanSatKit;

// analog input where the LM35 temperature sensor is connected (ADC0 = GPIO26)
const int lm35_pin = Pins::ADC0;

// a function that calculates temperature (in *C) from analogRead raw reading
// see datasheet of LM35 and analogRead Arduino function documentation
float lm35_raw_to_temperature(int raw) {
  float voltage = raw * 3.3 / (std::pow(2, 12));
  float temperature = 100.0 * voltage;
  return temperature;
}

void setup() {
  Serial.begin(115200);

  // set the best resolution of measurement available for analogRead
  // it's 12 bits for the RP2350
  analogReadResolution(12);
}

void loop() {
  // read raw analog value from lm35_pin analog input
  int raw = analogRead(lm35_pin);

  // use lm35_raw_to_temperature function to calculate temperature
  float temperature = lm35_raw_to_temperature(raw);

  // print temperature on Serial
  Serial.print("Temperature = ");
  Serial.print(temperature);
  Serial.println(" deg C");

  delay(50);
}
