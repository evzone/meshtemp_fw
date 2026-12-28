// Raspberry Pi Pico + Waveshare Core2021-HF (Semtech LR2021)

#define ARDUINO_ARCH_AVR // same as the stock rpipico variant

// OLED I2C: SDA = GP4, SCL = GP5 (core defaults)
// SerialModule (set in the app): txd = 8, rxd = 9

// Optional GPS on UART0
#define HAS_GPS 1
#define GPS_TX_PIN 0 // Pico TX -> GPS RX
#define GPS_RX_PIN 1 // Pico RX <- GPS TX

#define EXT_NOTIFY_OUT 22
#define BUTTON_PIN 17
#define LED_POWER PIN_LED

#define BATTERY_PIN 26
#define ADC_MULTIPLIER 3.0 // 200k / 100k divider
#define BATTERY_SENSE_RESOLUTION_BITS ADC_RESOLUTION

// Radio on SPI1
#undef LORA_SCK
#undef LORA_MISO
#undef LORA_MOSI
#undef LORA_CS
#define LORA_SCK 10
#define LORA_MISO 12
#define LORA_MOSI 11
#define LORA_CS 3
#define LORA_RESET 15
#define LORA_DIO1 20 // module DIO11 (IRQ)
#define LORA_DIO2 2  // BUSY

#define USE_LR2021
#define LR2021_SPI_NSS_PIN LORA_CS
#define LR2021_IRQ_PIN LORA_DIO1
#define LR2021_NRESET_PIN LORA_RESET
#define LR2021_BUSY_PIN LORA_DIO2
#define LR2021_IRQ_DIO_NUM 11
#define LR2021_MAX_POWER 22
#define LR2021_MAX_POWER_HF 12

// Core2021 uses a plain 32 MHz crystal, not a TCXO: leave LR2021_DIO3_TCXO_VOLTAGE undefined.
// No external RF switch: leave LR2021_DIO_AS_RF_SWITCH undefined.
