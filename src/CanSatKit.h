#ifndef CANSATKITLIBRARY_CANSATKIT_H_
#define CANSATKITLIBRARY_CANSATKIT_H_

#include "CanSatKitRadio.h"
#include "CanSatKitBMP280.h"

namespace CanSatKit {

/**
 * @brief GPIO numbers of the CanSat Kit v2 board (RP2350).
 * Radio pins are handled internally by the Radio class and are not exposed here.
 */
namespace Pins {

namespace SD {
/// microSD card chip select. Use with `SD.begin(Pins::SD::ChipSelect)`.
constexpr int ChipSelect = 21;
};  // namespace SD

namespace I2C {
/// I2C0 data line, 4.7k pull-up on board, available on the expansion header.
constexpr int SDA = 4;
/// I2C0 clock line, 4.7k pull-up on board, available on the expansion header.
constexpr int SCL = 5;
};  // namespace I2C

/// Green user LED.
constexpr int LED = 25;

/// Analog inputs, available on the expansion header.
constexpr int ADC0 = 26;
constexpr int ADC1 = 27;
constexpr int ADC2 = 28;
constexpr int ADC3 = 29;

};  // namespace Pins
};  // namespace CanSatKit

#endif  // CANSATKITLIBRARY_CANSATKIT_H_
