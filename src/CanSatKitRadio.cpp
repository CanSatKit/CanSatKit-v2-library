#include <Arduino.h>
#include <math.h>
#include <SPI.h>
#include <string.h>
#include <hardware/gpio.h>

#include "CanSatKit.h"
#include "CanSatKitRadio.h"
#include "fifo.h"

using std::uint8_t;
using std::uint16_t;
using std::uint32_t;
using namespace CanSatKit;


// FIFO for 10 frames
static FIFO<uint8_t, 2571> fifo_tx, fifo_rx;

// CanSat Kit v2 board wiring: SX1278 on SPI0 (MISO 16, SCK 18, MOSI 19)
static constexpr int pin_cs = 17;
static constexpr int pin_dio0 = 20;
static float frequency_in_mhz;
static Radio::Bandwidth bandwidth;
static Radio::SpreadingFactor spreadingFactor;
static Radio::CodingRate codingRate;

static bool debug_enabled = true;


// ---------------------------------------------------------------------------
// Radio interrupt guard
//
// The DIO0 interrupt must be held off while the library talks to the SX1278,
// otherwise the ISR can re-enter the driver in the middle of a register access.
//
// The v1 (SAMD) library got this for free from SPI.usingInterrupt(): on SAMD the
// mask is a constant, so masking/unmasking nests harmlessly.  On the RP2040/RP2350
// core SPIHelper::maskInterrupts() *saves the current enable bits* into the same
// map slot every time it runs, so a nested beginTransaction() saves 0 (the outer
// call already cleared the bits) and the matching endTransaction() then restores
// 0 - the DIO0 interrupt stays disabled forever.  Radio::transmit() used to open
// an outer transaction purely as a lock, which triggered exactly that.
//
// So the library now owns the DIO0 enable bit itself, with a depth counter, and
// never nests SPI transactions.  The unlock is authoritative: whatever the SPI
// helper did to the enable bits in between, the outermost unlock turns the
// interrupt back on.
// ---------------------------------------------------------------------------
static constexpr uint32_t radio_irq_events = GPIO_IRQ_LEVEL_HIGH;
static volatile int radio_irq_depth = 0;
static volatile bool radio_irq_ready = false;

static void radio_irq_lock() {
  if (!radio_irq_ready) {
    return;
  }
  noInterrupts();
  if (radio_irq_depth++ == 0) {
    gpio_set_irq_enabled(pin_dio0, radio_irq_events, false);
  }
  interrupts();
}

static void radio_irq_unlock() {
  if (!radio_irq_ready) {
    return;
  }
  noInterrupts();
  if (radio_irq_depth > 0 && --radio_irq_depth == 0) {
    gpio_set_irq_enabled(pin_dio0, radio_irq_events, true);
  }
  interrupts();
}

struct RadioIrqLock {
  RadioIrqLock() { radio_irq_lock(); }
  ~RadioIrqLock() { radio_irq_unlock(); }
};


// ---------------------------------------------------------------------------
// Deferred debug log
//
// Serial is USB CDC on this board.  SerialUSB::write() takes a mutex and simply
// drops the data when it is already held, so printing from the DIO0 ISR loses
// messages at random and adds USB latency inside an interrupt handler.  The ISR
// therefore only queues a pointer to a string literal; the queue is printed from
// normal code the next time the sketch calls into the library.
// ---------------------------------------------------------------------------
static constexpr uint8_t log_capacity = 16;
static const char* volatile log_queue[log_capacity];
static volatile uint8_t log_head = 0, log_tail = 0;

static void radio_log(const char* msg) {
  if (!debug_enabled) {
    return;
  }
  // Called from both the ISR and normal code, so the head update has to be atomic.
  noInterrupts();
  uint8_t next = (log_head + 1) % log_capacity;
  if (next != log_tail) {  // queue full - drop, never block
    log_queue[log_head] = msg;
    log_head = next;
  }
  interrupts();
}

// Only ever called from normal code, never from the ISR.
static void radio_log_flush() {
  if (!debug_enabled) {
    log_tail = log_head;
    return;
  }
  while (log_tail != log_head) {
    const char* msg = log_queue[log_tail];
    log_tail = (log_tail + 1) % log_capacity;
    Serial.println(msg);
  }
}


static constexpr uint8_t SPI_READ = 0b00000000;
static constexpr uint8_t SPI_WRITE = 0b10000000;

static uint8_t read_register(uint8_t reg) {
  RadioIrqLock lock;
  SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE0));
  digitalWrite(pin_cs, LOW);
  SPI.transfer(reg | SPI_READ);
  auto inByte = SPI.transfer(0x00);
  digitalWrite(pin_cs, HIGH);
  SPI.endTransaction();
  return inByte;
}

static void write_register(uint8_t reg, uint8_t data) {
  RadioIrqLock lock;
  SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE0));
  digitalWrite(pin_cs, LOW);
  SPI.transfer(reg | SPI_WRITE);
  SPI.transfer(data);
  digitalWrite(pin_cs, HIGH);
  SPI.endTransaction();
}

// Writes bits msb..lsb of a register and keeps all the other bits.
static void write_register(uint8_t reg, uint8_t value, uint8_t msb, uint8_t lsb) {
  const uint8_t keep = static_cast<uint8_t>((0b11111111 << (msb + 1)) | (0b11111111 >> (8 - lsb)));
  uint8_t currentValue = read_register(reg);
  write_register(reg, (currentValue & keep) | (value & ~keep));
}

static void read_register_burst(uint8_t reg, uint8_t* data, uint8_t length) {
  RadioIrqLock lock;
  SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE0));
  digitalWrite(pin_cs, LOW);
  SPI.transfer(reg | SPI_READ);
  while(length--) {
    *data = SPI.transfer(0x00);
    data++;
  }
  digitalWrite(pin_cs, HIGH);
  SPI.endTransaction();
}

static void write_register_burst(uint8_t reg, uint8_t* data, uint8_t length) {
  RadioIrqLock lock;
  SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE0));
  digitalWrite(pin_cs, LOW);
  SPI.transfer(reg | SPI_WRITE);
  while(length--) {
    SPI.transfer(*data);
    data++;
  }
  digitalWrite(pin_cs, HIGH);
  SPI.endTransaction();
}


//SX1278 register map
#define SX1278_REG_FIFO                               0x00
#define SX1278_REG_OP_MODE                            0x01
#define SX1278_REG_FRF_MSB                            0x06
#define SX1278_REG_FRF_MID                            0x07
#define SX1278_REG_FRF_LSB                            0x08
#define SX1278_REG_PA_CONFIG                          0x09
#define SX1278_REG_PA_RAMP                            0x0A
#define SX1278_REG_OCP                                0x0B
#define SX1278_REG_LNA                                0x0C
#define SX1278_REG_FIFO_ADDR_PTR                      0x0D
#define SX1278_REG_FIFO_TX_BASE_ADDR                  0x0E
#define SX1278_REG_FIFO_RX_BASE_ADDR                  0x0F
#define SX1278_REG_FIFO_RX_CURRENT_ADDR               0x10
#define SX1278_REG_IRQ_FLAGS_MASK                     0x11
#define SX1278_REG_IRQ_FLAGS                          0x12
#define SX1278_REG_RX_NB_BYTES                        0x13
#define SX1278_REG_RX_HEADER_CNT_VALUE_MSB            0x14
#define SX1278_REG_RX_HEADER_CNT_VALUE_LSB            0x15
#define SX1278_REG_RX_PACKET_CNT_VALUE_MSB            0x16
#define SX1278_REG_RX_PACKET_CNT_VALUE_LSB            0x17
#define SX1278_REG_MODEM_STAT                         0x18
#define SX1278_REG_PKT_SNR_VALUE                      0x19
#define SX1278_REG_PKT_RSSI_VALUE                     0x1A
#define SX1278_REG_RSSI_VALUE                         0x1B
#define SX1278_REG_HOP_CHANNEL                        0x1C
#define SX1278_REG_MODEM_CONFIG_1                     0x1D
#define SX1278_REG_MODEM_CONFIG_2                     0x1E
#define SX1278_REG_SYMB_TIMEOUT_LSB                   0x1F
#define SX1278_REG_PREAMBLE_MSB                       0x20
#define SX1278_REG_PREAMBLE_LSB                       0x21
#define SX1278_REG_PAYLOAD_LENGTH                     0x22
#define SX1278_REG_MAX_PAYLOAD_LENGTH                 0x23
#define SX1278_REG_HOP_PERIOD                         0x24
#define SX1278_REG_FIFO_RX_BYTE_ADDR                  0x25
#define SX1278_REG_MODEM_CONFIG_3                     0x26
#define SX1278_REG_FEI_MSB                            0x28
#define SX1278_REG_FEI_MID                            0x29
#define SX1278_REG_FEI_LSB                            0x2A
#define SX1278_REG_RSSI_WIDEBAND                      0x2C
#define SX1278_REG_DETECT_OPTIMIZE                    0x31
#define SX1278_REG_INVERT_IQ                          0x33
#define SX1278_REG_DETECTION_THRESHOLD                0x37
#define SX1278_REG_SYNC_WORD                          0x39
#define SX1278_REG_DIO_MAPPING_1                      0x40
#define SX1278_REG_DIO_MAPPING_2                      0x41
#define SX1278_REG_VERSION                            0x42
#define SX1278_REG_TCXO                               0x4B
#define SX1278_REG_PA_DAC                             0x4D
#define SX1278_REG_FORMER_TEMP                        0x5D
#define SX1278_REG_AGC_REF                            0x61
#define SX1278_REG_AGC_THRESH_1                       0x62
#define SX1278_REG_AGC_THRESH_2                       0x63
#define SX1278_REG_AGC_THRESH_3                       0x64
#define SX1278_REG_PLL                                0x70

//SX1278 LoRa modem settings
//SX1278_REG_OP_MODE                                                  MSB   LSB   DESCRIPTION
#define SX1278_FSK_OOK                                0b00000000  //  7     7     FSK/OOK mode
#define SX1278_LORA                                   0b10000000  //  7     7     LoRa mode
#define SX1278_ACCESS_SHARED_REG_OFF                  0b00000000  //  6     6     access LoRa registers (0x0D:0x3F) in LoRa mode
#define SX1278_ACCESS_SHARED_REG_ON                   0b01000000  //  6     6     access FSK registers (0x0D:0x3F) in LoRa mode
#define SX1278_HIGH_FREQ                              0b00000000  //  3     3     access HF test registers
#define SX1278_LOW_FREQ                               0b00001000  //  3     3     access LF test registers
#define SX1278_SLEEP                                  0b00000000  //  2     0     sleep
#define SX1278_STANDBY                                0b00000001  //  2     0     standby
#define SX1278_FSTX                                   0b00000010  //  2     0     frequency synthesis TX
#define SX1278_TX                                     0b00000011  //  2     0     transmit
#define SX1278_FSRX                                   0b00000100  //  2     0     frequency synthesis RX
#define SX1278_RXCONTINUOUS                           0b00000101  //  2     0     receive continuous
#define SX1278_RXSINGLE                               0b00000110  //  2     0     receive single
#define SX1278_CAD                                    0b00000111  //  2     0     channel activity detection

//SX1278_REG_PA_CONFIG
#define SX1278_PA_SELECT_RFO                          0b00000000  //  7     7     RFO pin output, power limited to +14 dBm
#define SX1278_PA_SELECT_BOOST                        0b10000000  //  7     7     PA_BOOST pin output, power limited to +20 dBm
#define SX1278_MAX_POWER                              0b01110000  //  6     4     max power: P_max = 10.8 + 0.6*MAX_POWER [dBm]; P_max(MAX_POWER = 0b111) = 15 dBm
#define SX1278_OUTPUT_POWER                           0b00001111  //  3     0     output power: P_out = 17 - (15 - OUTPUT_POWER) [dBm] for PA_SELECT_BOOST

//SX1278_REG_OCP
#define SX1278_OCP_OFF                                0b00000000  //  5     5     PA overload current protection disabled
#define SX1278_OCP_ON                                 0b00100000  //  5     5     PA overload current protection enabled
#define SX1278_OCP_TRIM                               0b00001011  //  4     0     OCP current: I_max(OCP_TRIM = 0b1011) = 100 mA

//SX1278_REG_LNA
#define SX1278_LNA_GAIN_0                             0b00000000  //  7     5     LNA gain setting:   not used
#define SX1278_LNA_GAIN_1                             0b00100000  //  7     5                         max gain
#define SX1278_LNA_GAIN_2                             0b01000000  //  7     5                         .
#define SX1278_LNA_GAIN_3                             0b01100000  //  7     5                         .
#define SX1278_LNA_GAIN_4                             0b10000000  //  7     5                         .
#define SX1278_LNA_GAIN_5                             0b10100000  //  7     5                         .
#define SX1278_LNA_GAIN_6                             0b11000000  //  7     5                         min gain
#define SX1278_LNA_GAIN_7                             0b11100000  //  7     5                         not used
#define SX1278_LNA_BOOST_LF_OFF                       0b00000000  //  4     3     default LNA current
#define SX1278_LNA_BOOST_HF_OFF                       0b00000000  //  1     0     default LNA current
#define SX1278_LNA_BOOST_HF_ON                        0b00000011  //  1     0     150% LNA current

//SX1278_REG_MODEM_CONFIG_1
#define SX1278_BW_7_80_KHZ                            0b00000000  //  7     4     bandwidth:  7.80 kHz
#define SX1278_BW_10_40_KHZ                           0b00010000  //  7     4                 10.40 kHz
#define SX1278_BW_15_60_KHZ                           0b00100000  //  7     4                 15.60 kHz
#define SX1278_BW_20_80_KHZ                           0b00110000  //  7     4                 20.80 kHz
#define SX1278_BW_31_25_KHZ                           0b01000000  //  7     4                 31.25 kHz
#define SX1278_BW_41_70_KHZ                           0b01010000  //  7     4                 41.70 kHz
#define SX1278_BW_62_50_KHZ                           0b01100000  //  7     4                 62.50 kHz
#define SX1278_BW_125_00_KHZ                          0b01110000  //  7     4                 125.00 kHz
#define SX1278_BW_250_00_KHZ                          0b10000000  //  7     4                 250.00 kHz
#define SX1278_BW_500_00_KHZ                          0b10010000  //  7     4                 500.00 kHz
#define SX1278_CR_4_5                                 0b00000010  //  3     1     error coding rate:  4/5
#define SX1278_CR_4_6                                 0b00000100  //  3     1                         4/6
#define SX1278_CR_4_7                                 0b00000110  //  3     1                         4/7
#define SX1278_CR_4_8                                 0b00001000  //  3     1                         4/8
#define SX1278_HEADER_EXPL_MODE                       0b00000000  //  0     0     explicit header mode
#define SX1278_HEADER_IMPL_MODE                       0b00000001  //  0     0     implicit header mode

//SX1278_REG_MODEM_CONFIG_2
#define SX1278_SF_6                                   0b01100000  //  7     4     spreading factor:   64 chips/bit
#define SX1278_SF_7                                   0b01110000  //  7     4                         128 chips/bit
#define SX1278_SF_8                                   0b10000000  //  7     4                         256 chips/bit
#define SX1278_SF_9                                   0b10010000  //  7     4                         512 chips/bit
#define SX1278_SF_10                                  0b10100000  //  7     4                         1024 chips/bit
#define SX1278_SF_11                                  0b10110000  //  7     4                         2048 chips/bit
#define SX1278_SF_12                                  0b11000000  //  7     4                         4096 chips/bit
#define SX1278_TX_MODE_SINGLE                         0b00000000  //  3     3     single TX
#define SX1278_TX_MODE_CONT                           0b00001000  //  3     3     continuous TX
#define SX1278_RX_CRC_MODE_OFF                        0b00000000  //  2     2     CRC disabled
#define SX1278_RX_CRC_MODE_ON                         0b00000100  //  2     2     CRC enabled
#define SX1278_RX_TIMEOUT_MSB                         0b00000000  //  1     0

//SX1278_REG_SYMB_TIMEOUT_LSB
#define SX1278_RX_TIMEOUT_LSB                         0b01100100  //  7     0     10 bit RX operation timeout

//SX1278_REG_PREAMBLE_MSB + REG_PREAMBLE_LSB
#define SX1278_PREAMBLE_LENGTH_MSB                    0b00000000  //  7     0     2 byte preamble length setting: l_P = PREAMBLE_LENGTH + 4.25
#define SX1278_PREAMBLE_LENGTH_LSB                    0b00001000  //  7     0         where l_p = preamble length

//SX1278_REG_MODEM_CONFIG_3
#define SX1278_LOW_DATA_RATE_OPT_OFF                  0b00000000  //  3     3     low data rate optimization disabled
#define SX1278_LOW_DATA_RATE_OPT_ON                   0b00001000  //  3     3     low data rate optimization enabled
#define SX1278_AGC_AUTO_OFF                           0b00000000  //  2     2     LNA gain set by REG_LNA
#define SX1278_AGC_AUTO_ON                            0b00000100  //  2     2     LNA gain set by internal AGC loop

//SX1278_REG_DETECT_OPTIMIZE
#define SX1278_DETECT_OPTIMIZE_SF_6                   0b00000101  //  2     0     SF6 detection optimization
#define SX1278_DETECT_OPTIMIZE_SF_7_12                0b00000011  //  2     0     SF7 to SF12 detection optimization
#define SX1278_DETECT_OPTIMIZE_RESERVED               0b11000000  //  7     3     power-on default (AutomaticIFOn = 1)

//SX1278_REG_DETECTION_THRESHOLD
#define SX1278_DETECTION_THRESHOLD_SF_6               0b00001100  //  7     0     SF6 detection threshold
#define SX1278_DETECTION_THRESHOLD_SF_7_12            0b00001010  //  7     0     SF7 to SF12 detection threshold

//SX1278_REG_PA_DAC
#define SX1278_PA_BOOST_OFF                           0b00000100  //  2     0     PA_BOOST disabled
#define SX1278_PA_BOOST_ON                            0b00000111  //  2     0     +20 dBm on PA_BOOST when OUTPUT_POWER = 0b1111
#define SX1278_PA_DAC_RESERVED                        0b10000000  //  7     3     power-on default

//SX1278_REG_HOP_PERIOD
#define SX1278_HOP_PERIOD_OFF                         0b00000000  //  7     0     number of periods between frequency hops; 0 = disabled
#define SX1278_HOP_PERIOD_MAX                         0b11111111  //  7     0

//SX1278_REG_DIO_MAPPING_1
#define SX1278_DIO0_RX_DONE                        0b00000000  //  7     6
#define SX1278_DIO0_TX_DONE                        0b01000000  //  7     6
#define SX1278_DIO0_CAD_DONE                       0b10000000  //  7     6
#define SX1278_DIO1_RX_TIMEOUT                        0b00000000  //  5     4
#define SX1278_DIO1_FHSS_CHANGE_CHANNEL               0b00010000  //  5     4
#define SX1278_DIO1_CAD_DETECTED                      0b00100000  //  5     4

//SX1278_REG_IRQ_FLAGS
#define SX1278_CLEAR_IRQ_FLAG_RX_TIMEOUT              0b10000000  //  7     7     timeout
#define SX1278_CLEAR_IRQ_FLAG_RX_DONE                 0b01000000  //  6     6     packet reception complete
#define SX1278_CLEAR_IRQ_FLAG_PAYLOAD_CRC_ERROR       0b00100000  //  5     5     payload CRC error
#define SX1278_CLEAR_IRQ_FLAG_VALID_HEADER            0b00010000  //  4     4     valid header received
#define SX1278_CLEAR_IRQ_FLAG_TX_DONE                 0b00001000  //  3     3     payload transmission complete
#define SX1278_CLEAR_IRQ_FLAG_CAD_DONE                0b00000100  //  2     2     CAD complete
#define SX1278_CLEAR_IRQ_FLAG_FHSS_CHANGE_CHANNEL     0b00000010  //  1     1     FHSS change channel
#define SX1278_CLEAR_IRQ_FLAG_CAD_DETECTED            0b00000001  //  0     0     valid LoRa signal detected during CAD operation

//SX1278_REG_IRQ_FLAGS_MASK
#define SX1278_MASK_IRQ_FLAG_RX_TIMEOUT               0b01111111  //  7     7     timeout
#define SX1278_MASK_IRQ_FLAG_RX_DONE                  0b10111111  //  6     6     packet reception complete
#define SX1278_MASK_IRQ_FLAG_PAYLOAD_CRC_ERROR        0b11011111  //  5     5     payload CRC error
#define SX1278_MASK_IRQ_FLAG_VALID_HEADER             0b11101111  //  4     4     valid header received
#define SX1278_MASK_IRQ_FLAG_TX_DONE                  0b11110111  //  3     3     payload transmission complete
#define SX1278_MASK_IRQ_FLAG_CAD_DONE                 0b11111011  //  2     2     CAD complete
#define SX1278_MASK_IRQ_FLAG_FHSS_CHANGE_CHANNEL      0b11111101  //  1     1     FHSS change channel
#define SX1278_MASK_IRQ_FLAG_CAD_DETECTED             0b11111110  //  0     0     valid LoRa signal detected during CAD operation

//SX1278_REG_MODEM_STAT
#define SX1278_MODEM_STAT_HEADER_VALID                0b00001000  //  3     3     a header was received, the frame is still coming

//SX1278_REG_HOP_CHANNEL
#define SX1278_CRC_ON_PAYLOAD                         0b01000000  //  6     6     received frame header says the payload has a CRC

//SX1278_REG_SYNC_WORD
#define SX1278_SYNC_WORD_DEFAULT                      0x12        //  7     0     power-on default

//SX1278_REG_INVERT_IQ + SX1278_REG_INVERT_IQ_2
#define SX1278_REG_INVERT_IQ_2                        0x3B
#define SX1278_INVERT_IQ_OFF                          0x27        //  7     0     power-on default
#define SX1278_INVERT_IQ_2_OFF                        0x1D        //  7     0     power-on default

//SX1278_REG_FIFO_TX_BASE_ADDR
#define SX1278_FIFO_TX_BASE_ADDR_MAX                  0b00000000  //  7     0     allocate the entire FIFO buffer for TX only

//SX1278_REG_FIFO_RX_BASE_ADDR
#define SX1278_FIFO_RX_BASE_ADDR_MAX                  0b00000000  //  7     0     allocate the entire FIFO buffer for RX only


// ---------------------------------------------------------------------------
// microSD card on the shared bus
//
// A microSD card powers up in SD mode. In that mode it ignores its chip select,
// reads MOSI as its CMD line and answers on the same line. Radio traffic that
// happens to contain a valid SD command (data dependent) gets an answer, which
// overwrites MOSI: the radio stores and transmits wrong bytes under a valid CRC.
// In SPI mode a deselected card ignores the bus. SD.begin() switches the card
// too, but a sketch may start the radio first or not use the card at all.
// ---------------------------------------------------------------------------
static uint8_t sd_command(uint8_t cmd, uint32_t arg, uint8_t crc) {
  SPI.transfer(0x40 | cmd);
  for (int shift = 24; shift >= 0; shift -= 8) {
    SPI.transfer((arg >> shift) & 0xFF);
  }
  SPI.transfer(crc);
  uint8_t r1 = 0xFF;
  for (int i = 0; i < 10 && r1 == 0xFF; ++i) {
    r1 = SPI.transfer(0xFF);
  }
  return r1;
}

// a card may stay busy after a write for up to 250 ms (SDHC) / 500 ms (SDXC)
static constexpr uint32_t sd_busy_timeout_ms = 600;

static void park_sd_card() {
  pinMode(Pins::SD::ChipSelect, OUTPUT);
  digitalWrite(Pins::SD::ChipSelect, HIGH);
  SPI.beginTransaction(SPISettings(400000, MSBFIRST, SPI_MODE0));

  // CMD13 (SEND_STATUS) is answered on MISO only by a card in SPI mode - such a
  // card (e.g. already started by SD.begin()) is left alone. In SD mode the
  // command is ignored: wrong CRC, and not allowed in the idle state.
  // A card in SPI mode that is still writing (the SD library does not always wait
  // for the end of a write) holds MISO low and ignores commands, so it would be
  // taken for a card in SD mode and get CMD0 in the middle of its work - after
  // that it needs a power cycle. Wait for it first. MISO has a pull-up, so with
  // no card or a card in SD mode the wait ends at once.
  digitalWrite(Pins::SD::ChipSelect, LOW);
  uint32_t t0 = millis();
  while (SPI.transfer(0xFF) != 0xFF && millis() - t0 < sd_busy_timeout_ms) {
  }
  uint8_t r1 = sd_command(13, 0, 0xFF);
  SPI.transfer(0xFF);
  digitalWrite(Pins::SD::ChipSelect, HIGH);
  SPI.transfer(0xFF);

  if (r1 == 0xFF) {
    // no card, or a card in SD mode: >= 74 clocks, then CMD0 with CS low -> SPI mode
    for (int i = 0; i < 10; ++i) {
      SPI.transfer(0xFF);
    }
    digitalWrite(Pins::SD::ChipSelect, LOW);
    sd_command(0, 0, 0x95);
    digitalWrite(Pins::SD::ChipSelect, HIGH);
    SPI.transfer(0xFF);
  }
  SPI.endTransaction();
}


// SX1278 band (Ra-01 module: 410-525 MHz is the matched range)
static constexpr float min_frequency_in_mhz = 137.0f;
static constexpr float max_frequency_in_mhz = 525.0f;

static void set_op_mode(uint8_t op_mode) {
  write_register(SX1278_REG_OP_MODE, op_mode, 2, 0);
}

static void clear_irq_flags() {
  write_register(SX1278_REG_IRQ_FLAGS, 0b11111111);
}


enum class Mode {
  Idle,  // begin() not called yet, or it failed
  Transmit,
  Receive,
};

static volatile Mode mode = Mode::Idle;
static uint8_t frame_buffer[256];
// Capped at 255 frames, so it always fits the uint8_t returned by available().
static volatile uint8_t frames_in_rx_fifo = 0;
// RX FIFO bookkeeping, see receive_frames()
static uint8_t rx_read_end = 0;          // FIFO address right after the last frame accounted for
static uint16_t rx_headers_seen = 0;     // RegRxHeaderCnt value accounted for
static volatile uint32_t rx_frames_lost = 0;
static uint8_t missed_buffer[256];

static void radio_interrupt();
static void set_mode(Mode mode_);
static void reset_rx_bookkeeping();

Radio::Radio(float frequency_in_mhz_, Bandwidth bandwidth_, SpreadingFactor spreadingFactor_, CodingRate codingRate_) {
  frequency_in_mhz = frequency_in_mhz_;
  bandwidth = bandwidth_;
  spreadingFactor = spreadingFactor_;
  codingRate = codingRate_;
}

bool Radio::begin() {
  // begin() may be called again (e.g. with new settings) - stop the running
  // radio first, so the ISR never sees a half-configured module.
  if (radio_irq_ready) {
    detachInterrupt(digitalPinToInterrupt(pin_dio0));
    SPI.notUsingInterrupt(digitalPinToInterrupt(pin_dio0));
    radio_irq_ready = false;
    radio_irq_depth = 0;
  }
  mode = Mode::Idle;
  fifo_tx.flush();
  fifo_rx.flush();
  frames_in_rx_fifo = 0;
  rx_frames_lost = 0;

  pinMode(pin_dio0, INPUT);
  pinMode(pin_cs, OUTPUT);
  digitalWrite(pin_cs, HIGH);

  // Never SPI.end() below: the SD card shares SPI0 with the radio.
  SPI.begin();
  park_sd_card();

  if (frequency_in_mhz < min_frequency_in_mhz || frequency_in_mhz > max_frequency_in_mhz) {
    if (debug_enabled) {
      Serial.println("[radio] Frequency out of range (137-525 MHz)!");
    }
    return false;
  }

  uint8_t version = read_register(SX1278_REG_VERSION);
  if(version != 0x12) {
    if (debug_enabled) {
      Serial.println("[radio] Not responding!");
      delay(5000);
    }
    return false;
  }

  // The module has no reset line and keeps its registers across MCU resets,
  // so everything below is written explicitly instead of relying on defaults.

  // LongRangeMode can only be changed in sleep mode
  set_op_mode(SX1278_SLEEP);
  write_register(SX1278_REG_OP_MODE, SX1278_LORA | SX1278_HIGH_FREQ | SX1278_SLEEP);

  // set carrier frequency
  constexpr float step_in_mhz = 32/pow(2, 19);
  auto multiplier_int = static_cast<uint32_t>(frequency_in_mhz/step_in_mhz + 0.5f);

  write_register(SX1278_REG_FRF_MSB, (multiplier_int >> 16) & 0xFF);
  write_register(SX1278_REG_FRF_MID, (multiplier_int >> 8) & 0xFF);
  write_register(SX1278_REG_FRF_LSB, multiplier_int & 0xFF);


  // output power configuration
  write_register(SX1278_REG_PA_CONFIG, SX1278_PA_SELECT_BOOST | SX1278_MAX_POWER | SX1278_OUTPUT_POWER);
  write_register(SX1278_REG_OCP, SX1278_OCP_ON | SX1278_OCP_TRIM, 5, 0);
  write_register(SX1278_REG_LNA, SX1278_LNA_GAIN_1 | SX1278_LNA_BOOST_HF_ON);
  // full writes: the old library cleared the reserved bits and the module keeps them
  write_register(SX1278_REG_PA_DAC, SX1278_PA_DAC_RESERVED | SX1278_PA_BOOST_ON);

  // turn off frequency hopping
  write_register(SX1278_REG_HOP_PERIOD, SX1278_HOP_PERIOD_OFF);

  // basic setting (bw, cr, sf, header mode and CRC)
  write_register(SX1278_REG_MODEM_CONFIG_2, static_cast<uint8_t>(spreadingFactor) | SX1278_TX_MODE_SINGLE | SX1278_RX_CRC_MODE_ON, 7, 2);
  write_register(SX1278_REG_MODEM_CONFIG_1, static_cast<uint8_t>(bandwidth) | static_cast<uint8_t>(codingRate) | SX1278_HEADER_EXPL_MODE);

  // Low data rate optimisation is on for every spreading factor - the v1 library
  // does the same, and both ends of a link must agree on it.
  write_register(SX1278_REG_MODEM_CONFIG_3, SX1278_LOW_DATA_RATE_OPT_ON | SX1278_AGC_AUTO_ON, 3, 2);

  write_register(SX1278_REG_DETECT_OPTIMIZE, SX1278_DETECT_OPTIMIZE_RESERVED | SX1278_DETECT_OPTIMIZE_SF_7_12);
  write_register(SX1278_REG_DETECTION_THRESHOLD, SX1278_DETECTION_THRESHOLD_SF_7_12);

  // frame format (power-on defaults)
  write_register(SX1278_REG_SYNC_WORD, SX1278_SYNC_WORD_DEFAULT);
  write_register(SX1278_REG_PREAMBLE_MSB, SX1278_PREAMBLE_LENGTH_MSB);
  write_register(SX1278_REG_PREAMBLE_LSB, SX1278_PREAMBLE_LENGTH_LSB);
  write_register(SX1278_REG_INVERT_IQ, SX1278_INVERT_IQ_OFF);
  write_register(SX1278_REG_INVERT_IQ_2, SX1278_INVERT_IQ_2_OFF);
  write_register(SX1278_REG_MAX_PAYLOAD_LENGTH, 0xFF);
  write_register(SX1278_REG_IRQ_FLAGS_MASK, 0x00);

  // set mode to STANDBY
  set_op_mode(SX1278_STANDBY);

  clear_irq_flags();

  // SPI.usingInterrupt() keeps the DIO0 ISR out of *other* libraries' SPI
  // transactions (the SD card shares SPI0 with the radio).  The radio's own
  // accesses are protected by RadioIrqLock, which is what actually guarantees
  // the interrupt comes back on.
  SPI.usingInterrupt(digitalPinToInterrupt(pin_dio0));
  attachInterrupt(digitalPinToInterrupt(pin_dio0), radio_interrupt, HIGH);
  radio_irq_ready = true;

  set_mode(Mode::Receive);

  radio_log_flush();
  return true;
}

void Radio::disable_debug() {
  debug_enabled = false;
  log_tail = log_head;
}

static void set_mode(Mode mode_) {
  // Hold the DIO0 interrupt off for the whole mode change, so the ISR can never
  // observe a half-configured radio.
  RadioIrqLock lock;

  mode = mode_;
  clear_irq_flags();
  set_op_mode(SX1278_STANDBY);

  if (mode == Mode::Transmit) {
    radio_log("[radio] change mode to TX");
    write_register(SX1278_REG_DIO_MAPPING_1, SX1278_DIO0_TX_DONE, 7, 6);

  } else if (mode == Mode::Receive) {
    radio_log("[radio] change mode to RX");
    write_register(SX1278_REG_DIO_MAPPING_1, SX1278_DIO0_RX_DONE, 7, 4);

    write_register(SX1278_REG_FIFO_RX_BASE_ADDR, SX1278_FIFO_RX_BASE_ADDR_MAX);
    write_register(SX1278_REG_FIFO_ADDR_PTR, SX1278_FIFO_RX_BASE_ADDR_MAX);
    reset_rx_bookkeeping();

    set_op_mode(SX1278_RXCONTINUOUS);
  }
}



// ---------------------------------------------------------------------------
// Reading received frames
//
// In continuous RX the module writes each frame into its 256-byte FIFO right
// after the previous one, wrapping around, and RxNbBytes/FifoRxCurrentAddr
// describe the last *completed* frame. The interrupt can be held off for a long
// time - the SD card shares the SPI bus, and after a write the SD library waits
// for the busy card (tens of ms) inside its SPI transaction, during which the
// interrupt is masked. Meanwhile:
//  - further frames complete: their RxDone flags merge into one, and only the
//    last completed frame is described by the registers;
//  - the next frame keeps being written and, once it wraps around the FIFO,
//    overwrites the oldest unread data, still carrying a valid CRC.
// The modem counts every valid header (RegRxHeaderCnt), so the handler knows how
// many frames completed since it last ran. It reads the last frame and checks
// afterwards that the frame being received now has not overwritten it; it also
// recovers a single missed frame when that one is still intact. Everything else
// is dropped, never delivered corrupted, and counted in Radio::lost_frames().
// ---------------------------------------------------------------------------
static uint16_t read_header_count() {
  return (read_register(SX1278_REG_RX_HEADER_CNT_VALUE_MSB) << 8) | read_register(SX1278_REG_RX_HEADER_CNT_VALUE_LSB);
}

// called by set_mode() when the module enters RX: it writes from the RX base address again
static void reset_rx_bookkeeping() {
  rx_read_end = SX1278_FIFO_RX_BASE_ADDR_MAX;
  rx_headers_seen = read_header_count();
}

static void store_frame(const uint8_t* data, uint8_t length) {
  if (frames_in_rx_fifo < 255 && fifo_rx.free_space() >= length + 1u) {
    fifo_rx.append(length);
    for (uint16_t i = 0; i < length; ++i) {
      fifo_rx.append(data[i]);
    }
    frames_in_rx_fifo++;
  } else {
    rx_frames_lost++;
    radio_log("[radio] RX buffer full!");
  }
}

static void receive_frames(uint8_t irq_flags) {
  // Consistent snapshot of the counters; a new header can arrive in between.
  uint8_t current = 0, length = 0, status = 0;
  uint16_t headers = 0;
  for (int tries = 0; tries < 3; ++tries) {
    headers = read_header_count();
    current = read_register(SX1278_REG_FIFO_RX_CURRENT_ADDR);
    length = read_register(SX1278_REG_RX_NB_BYTES);
    status = read_register(SX1278_REG_MODEM_STAT);
    if (read_header_count() == headers && read_register(SX1278_REG_FIFO_RX_CURRENT_ADDR) == current) {
      break;
    }
  }
  // Frames that completed after the handler read the flags are in the snapshot
  // too: take their flags as well (a CRC error must not be missed) and clear
  // them, so their RxDone does not run the handler again for nothing.
  const uint8_t late_flags = read_register(SX1278_REG_IRQ_FLAGS);
  if (late_flags) {
    write_register(SX1278_REG_IRQ_FLAGS, late_flags);
    irq_flags |= late_flags;
  }

  // a frame whose header has arrived is being received right now
  const bool receiving = status & SX1278_MODEM_STAT_HEADER_VALID;
  uint16_t completed = static_cast<uint16_t>(headers - rx_headers_seen) - (receiving ? 1 : 0);
  if (completed == 0) {
    return;  // already read by the previous run of the handler
  }
  if (completed > 255) {
    completed = 1;  // bookkeeping out of step - trust this RxDone only
  }
  rx_headers_seen = headers - (receiving ? 1 : 0);
  const uint8_t missed_start = rx_read_end;
  const uint8_t missed_length = current - missed_start;  // valid only if exactly one frame was missed
  rx_read_end = current + length;

  if (irq_flags & SX1278_CLEAR_IRQ_FLAG_PAYLOAD_CRC_ERROR) {
    // with merged frames it is unknown which one failed: drop them all
    if (completed > 1) {
      rx_frames_lost += completed - 1;
      radio_log("[radio] frames lost: interrupt held off too long (SD card busy?)");
    }
    radio_log("[radio] CRC fail!");
    return;
  }
  if (!receiving && !(read_register(SX1278_REG_HOP_CHANNEL) & SX1278_CRC_ON_PAYLOAD)) {
    // (while a new frame is being received, HopChannel already describes that one)
    rx_frames_lost += completed - 1;
    radio_log("[radio] frame without CRC dropped!");
    return;
  }

  const bool try_missed = completed == 2 && missed_length > 0;
  if (try_missed) {
    write_register(SX1278_REG_FIFO_ADDR_PTR, missed_start);
    read_register_burst(SX1278_REG_FIFO, missed_buffer, missed_length);
  }
  write_register(SX1278_REG_FIFO_ADDR_PTR, current);
  read_register_burst(SX1278_REG_FIFO, frame_buffer, length);

  // Bytes of the frame being received now, written after the last completed one.
  // The FIFO wraps after 256 bytes, so anything beyond that overwrote older data.
  const uint16_t written = static_cast<uint8_t>(read_register(SX1278_REG_FIFO_RX_BYTE_ADDR) - rx_read_end);
  const bool current_ok = written + length <= 256;
  const bool missed_ok = try_missed && written + length + missed_length <= 256;

  uint32_t lost = completed - 1 - (missed_ok ? 1 : 0) + (current_ok ? 0 : 1);
  if (lost > 0) {
    rx_frames_lost += lost;
    radio_log("[radio] frames lost: interrupt held off too long (SD card busy?)");
  }
  if (missed_ok) {
    radio_log("[radio] missed frame recovered");
    store_frame(missed_buffer, missed_length);
  }
  if (current_ok) {
    store_frame(frame_buffer, length);
  }
}

static void radio_interrupt() {
  // Hold the guard for the whole handler so the DIO0 enable bit is touched
  // exactly once on entry and once on exit, instead of flapping on every
  // register access while DIO0 is still asserted.
  RadioIrqLock lock;

  // Latch the flags *before* clearing them - the old code cleared first and then
  // tested the CRC bit, so a corrupted frame could never be detected.
  const uint8_t irq_flags = read_register(SX1278_REG_IRQ_FLAGS);
  clear_irq_flags();

  if (mode == Mode::Transmit) {
    if (fifo_tx.size() > 0) {
      auto length = fifo_tx.get();

      write_register(SX1278_REG_PAYLOAD_LENGTH, length);
      write_register(SX1278_REG_FIFO_TX_BASE_ADDR, SX1278_FIFO_TX_BASE_ADDR_MAX);
      write_register(SX1278_REG_FIFO_ADDR_PTR, SX1278_FIFO_TX_BASE_ADDR_MAX);

      for(uint16_t i = 0; i < length; ++i) {
        frame_buffer[i] = fifo_tx.get();
      }

      write_register_burst(SX1278_REG_FIFO, frame_buffer, length);
      set_op_mode(SX1278_TX);
    } else {
      radio_log("[radio] cleared TX queue");
      set_mode(Mode::Receive);
    }
  } else if (mode == Mode::Receive) {
    if (irq_flags & SX1278_CLEAR_IRQ_FLAG_RX_DONE) {
      receive_frames(irq_flags);
    }
  }
}


// TX mode

bool Radio::transmit(Frame frame) {
  return transmit(frame.operator const char*());
}

bool Radio::transmit(const char* str) {
  auto length = strlen(str);
  if (length >= 255) {
    radio_log("[radio] frame too long!");
    radio_log_flush();
    return false;
  }
  // transmit frame with the null-termination character included
  return transmit(reinterpret_cast<const uint8_t*>(str), length + 1);
}

bool Radio::transmit(String str) {
  return transmit(str.c_str());
}

bool Radio::transmit(const uint8_t* data, uint8_t length) {
  radio_log_flush();

  if (mode == Mode::Idle) {
    radio_log("[radio] not started - call begin() first!");
    radio_log_flush();
    return false;
  }

  if (length == 0) {
    radio_log("[radio] empty frame!");
    radio_log_flush();
    return false;
  }

  bool queued = false;
  {
    // Hold off DIO0 for the whole operation.  This both keeps the ISR out of the
    // SPI accesses below and makes the "is a transmission already running?"
    // decision atomic - previously the ISR could drain the last frame and switch
    // back to RX between the test and the append, leaving the new frame stuck in
    // the FIFO with nothing left to kick it out.
    RadioIrqLock lock;

    if (fifo_tx.free_space() >= length + 1u) {
      fifo_tx.append(length);
      for (int i = 0; i < length; ++i) {
        fifo_tx.append(data[i]);
      }
      queued = true;

      if (mode != Mode::Transmit) {
        set_mode(Mode::Transmit);
        radio_log("[radio] start TX");
        // Kick off the first frame by hand; every following frame is started by
        // the TxDone interrupt.
        radio_interrupt();
      }
    }
  }

  if (!queued) {
    radio_log("[radio] TX buffer full!");
  }
  radio_log_flush();
  return queued;
}

void Radio::flush() {
  while (mode == Mode::Transmit) {
    radio_log_flush();
  }
  radio_log_flush();
}

bool Radio::tx_fifo_empty() {
  radio_log_flush();
  return fifo_tx.size() == 0;
}


// RX mode

std::uint8_t Radio::available() {
  radio_log_flush();
  return frames_in_rx_fifo;
}

void Radio::receive(char* data) {
  uint8_t length;
  receive(reinterpret_cast<uint8_t*>(data), length);
  // Frames sent with transmit(const char*) already end with '\0' - leave the
  // buffer after it untouched. Binary frames and frames from other
  // transmitters do not, so terminate them.
  if (length == 0 || data[length - 1] != '\0') {
    data[length] = '\0';
  }
}

void Radio::receive(uint8_t* data, uint8_t& length) {
  // The ISR appends whole frames, so once the counter is non-zero the complete
  // frame is already in the buffer.
  while (frames_in_rx_fifo == 0) {
    radio_log_flush();
  }

  {
    // fifo_rx and the frame counter are also modified by the ISR
    RadioIrqLock lock;

    length = fifo_rx.get();
    for(int i = 0; i < length; ++i) {
      data[i] = fifo_rx.get();
    }
    frames_in_rx_fifo--;
  }

  radio_log_flush();
}

std::uint32_t Radio::lost_frames() {
  radio_log_flush();
  return rx_frames_lost;
}

int Radio::get_rssi_last() {
  int rssi = -164 + read_register(SX1278_REG_PKT_RSSI_VALUE);
  // Below the noise (SNR < 0) the RSSI register measures mostly noise; the frame
  // itself is weaker by the SNR (SX1276/77/78 datasheet, packet strength).
  const int snr_x4 = static_cast<int8_t>(read_register(SX1278_REG_PKT_SNR_VALUE));
  if (snr_x4 < 0) {
    rssi += snr_x4 / 4;
  }
  return rssi;
}

int Radio::get_rssi_now() {
  return -164 + read_register(SX1278_REG_RSSI_VALUE);
}
