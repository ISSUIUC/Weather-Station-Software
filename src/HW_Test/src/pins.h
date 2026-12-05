#pragma once

// SPI sensor bus
#define SPI_MISO 5
#define SPI_MOSI 3
#define SPI_SCK 6

// LEDs
#define LED_BLUE   47
#define LED_GREEN  43 //TXDO transmit out (may need to update)
#define LED_ORANGE 44 //RXDO receive in (may need to update)
#define LED_RED    35

// I2C bus pins
#define I2C_SDA 26
#define I2C_SCL 21
#define SAM_RESET 18 //not sure where this goes -> was GPS pin before

//microSD card connector
#define SD_CMD 36
#define SD_CLK 33
#define SD_DAT0 48

//MCU debug pins
#define BOOT_SW 0

// Battery voltage
#define VBAT_SENSE 2

// LoRa radio
#define LR2021_CS 37
#define LR2021_BUSY 38
#define LR2021_nRST 39
#define LR2021_GPIO9 40
#define LR2021_GPIO8 41
#define LR2021_GPIO7 42

//UART pins
#define UART_TX 14
#define UART_RX 17

//K-Type Thermocouple ADC #1
#define MAX_1_FAULT 12
#define MAX_1_DATA_READY 8
#define MAX_CS_1 9

//K-Type Thermocouple ADC #2
#define MAX_2_FAULT 13
#define MAX_2_DATA_READY 7
#define MAX_CS_2 10

//K-Type Thermocouple ADC #3
#define MAX_3_FAULT 1
#define MAX_3_DATA_READY 4
#define MAX_CS_3 11

//RS485 Transceiver
#define RS485_RECEIVER_DRIVER_EN 15
#define RS485_RECEIVER_N_EN 16