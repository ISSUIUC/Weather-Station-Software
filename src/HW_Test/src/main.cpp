/* basic testing script for midas board bringup */

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <FS.h>
#include <MicroNMEA.h>
#include <SD_MMC.h>

#include "pins.h"
#include "emmc_functions.h"
#include "TCAL9538.h" //from the lib folder
#include "ads7138-q1.h" //from the lib folder

#include <MS5611.h>
#include <SparkFun_MMC5983MA_Arduino_Library.h>
#include <SparkFun_u-blox_GNSS_v3.h>
#include <MicroNMEA.h> //http://librarymanager/All#MicroNMEA
#include <LoRaWan-Arduino.h>

#include <lsm6dsv320x.h> //should we use _reg file instead?
// SPISettings MMCSPISETTINGS = SPISettings(2000000, MSBFIRST, SPI_MODE0);

//define all functions
#define WAIT_FOR_SERIAL
#define MCU_TEST
#define I2C_SCAN
// #define ENABLE_BAROMETER
// #define ENABLE_GPS
// #define ENABLE_LORA


#ifdef ENABLE_LORA
	hw_config hwConfig;
#endif

#ifdef ENABLE_BAROMETER
	MS5611 MS(MS5611_CS); //need to update since we use I2C now
#endif


#ifdef ENABLE_GPS
	SFE_UBLOX_GNSS myGNSS;
	char nmeaBuffer[100];
	MicroNMEA nmea(nmeaBuffer, sizeof(nmeaBuffer));
#endif



#ifdef ENABLE_LORA

#define RF_FREQUENCY 430000000  // Hz
#define TX_OUTPUT_POWER 22		// dBm
#define LORA_BANDWIDTH 0		// [0: 125 kHz, 1: 250 kHz, 2: 500 kHz, 3: Reserved]
#define LORA_SPREADING_FACTOR 8 // [SF7..SF12]
#define LORA_CODINGRATE 4		// [1: 4/5, 2: 4/6,  3: 4/7,  4: 4/8]
#define LORA_PREAMBLE_LENGTH 8  // Same for Tx and Rx
#define LORA_SYMBOL_TIMEOUT 0   // Symbols
#define LORA_FIX_LENGTH_PAYLOAD_ON false
#define LORA_IQ_INVERSION_ON false
#define RX_TIMEOUT_VALUE 3000
#define TX_TIMEOUT_VALUE 3000
#define LORA_BUFFER_SIZE 64 // Define the payload size here

void OnTxDone(void);
void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr);
void OnTxTimeout(void);
void OnRxTimeout(void);
void OnRxError(void);
void OnCadDone(bool cadResult);

static RadioEvents_t RadioEvents;
static uint16_t BufferSize = LORA_BUFFER_SIZE;
static uint8_t RcvBuffer[LORA_BUFFER_SIZE];
static uint8_t TxdBuffer[LORA_BUFFER_SIZE];
static bool isMaster = true;
const uint8_t PingMsg[] = "PING";
const uint8_t PongMsg[] = "PONG";

time_t timeToSend;
time_t cadTime;
uint8_t pingCnt = 0;
uint8_t pongCnt = 0;

// Lora callbacks
void OnTxDone(void)
{
	Serial.println("LoRa Callback - OnTxDone");
	Radio.Rx(RX_TIMEOUT_VALUE);
}

void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr)
{
	Serial.println("LoRa Callback - OnRxDone");
	delay(10);
}

void OnTxTimeout(void)
{
	Serial.println("LoRa Callback - OnTxTimeout");
	Radio.Rx(RX_TIMEOUT_VALUE);
}

void OnRxTimeout(void)
{
	Serial.println("LoRa Callback - OnRxTimeout");
	Radio.Rx(RX_TIMEOUT_VALUE);
}

void OnRxError(void)
{
	Serial.println("RX ERR!");
}

void OnCadDone(bool cadResult)
{
	Serial.println("fr i dont know what this does");
}
#endif

#ifdef MCU_TEST
	bool light_state = false;
#endif


void setup() {
	Serial.begin(9600);

    Serial.println("HELLO");


	#ifdef WAIT_FOR_SERIAL
		while(!Serial) {};
		Serial.println("Serial is ready");
	#endif


	delay(1000);

    SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI);
	Wire.begin(I2C_SDA, I2C_SCL);
	Serial.println("Initialized SPI");

	pinMode(LED_RED, OUTPUT);
	pinMode(LED_ORANGE, OUTPUT);
	pinMode(LED_GREEN, OUTPUT);
	pinMode(LED_BLUE, OUTPUT);

	const int CS_pins[] = {LR2021_CS, MAX_CS_1, MAX_CS_2, MAX_CS_3};
	for (int i = 0; i < sizeof(CS_pins)/sizeof(CS_pins[0]); i++) {
		pinMode(CS_pins[i], OUTPUT);
		digitalWrite(CS_pins[i], HIGH); // deselect all CS pins initially
	}

	pinMode(RS485_RECEIVER_DRIVER_EN, OUTPUT);
	pinMode(RS485_RECEIVER_N_EN, OUTPUT);

	digitalWrite(RS485_RECEIVER_DRIVER_EN, LOW); // Set RS485 driver enable LOW initially
	digitalWrite(RS485_RECEIVER_N_EN, LOW); // Set RS485 receiver enable

	#ifdef ENABLE_LORA //need to update this

		Serial.println("Initializing LoRa");

		hwConfig.CHIP_TYPE = LR2021_CHIP;
		hwConfig.PIN_LORA_RESET = E22_RESET; // LORA RESET
		hwConfig.PIN_LORA_NSS = E22_CS;	  // LORA SPI CS
		hwConfig.PIN_LORA_SCLK = SPI_SCK;	  // LORA SPI CLK
		hwConfig.PIN_LORA_MISO = SPI_MISO;	  // LORA SPI MISO
		hwConfig.PIN_LORA_DIO_1 = E22_DI01; // LORA DIO_1
		hwConfig.PIN_LORA_BUSY = E22_BUSY;	  // LORA SPI BUSY
		hwConfig.PIN_LORA_MOSI = SPI_MOSI;	  // LORA SPI MOSI
		hwConfig.RADIO_RXEN = E22_RXEN;		  // LORA ANTENNA RX ENABLE
		hwConfig.USE_DIO2_ANT_SWITCH = true;	  // Example uses an CircuitRocks Alora RFM1262 which uses DIO2 pins as antenna control
		hwConfig.USE_DIO3_TCXO = false;			  // Example uses an CircuitRocks Alora RFM1262 which uses DIO3 to control oscillator voltage

		Serial.println("LoRa config set");

		uint32_t err_code = lora_hardware_init(hwConfig);
		if (err_code != 0)
		{
			Serial.printf("lora_hardware_init failed - %d\n", err_code);
			while(1) {};
		}
		Serial.println("Lora hardware init successful");
		
		RadioEvents.TxDone = OnTxDone;
		RadioEvents.RxDone = OnRxDone;
		RadioEvents.TxTimeout = OnTxTimeout;
		RadioEvents.RxTimeout = OnRxTimeout;
		RadioEvents.RxError = OnRxError;
		RadioEvents.CadDone = OnCadDone;
		Serial.println("Lora callbacks set");

		// Initialize the Radio
		Radio.Init(&RadioEvents);

		// Set Radio channel
		Radio.SetChannel(RF_FREQUENCY);
		Serial.println("Lora radio channel init successful");

		// Set Radio TX configuration
		Radio.SetTxConfig(MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
						LORA_SPREADING_FACTOR, LORA_CODINGRATE,
						LORA_PREAMBLE_LENGTH, LORA_FIX_LENGTH_PAYLOAD_ON,
						true, 0, 0, LORA_IQ_INVERSION_ON, TX_TIMEOUT_VALUE);

		// Set Radio RX configuration
		Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR,
						LORA_CODINGRATE, 0, LORA_PREAMBLE_LENGTH,
						LORA_SYMBOL_TIMEOUT, LORA_FIX_LENGTH_PAYLOAD_ON,
						0, true, 0, 0, LORA_IQ_INVERSION_ON, true);

		Serial.println("Lora radio rx/tx config successful");

		Serial.println("Starting Radio.Rx");
		Radio.Rx(RX_TIMEOUT_VALUE);
		timeToSend = millis();

		Serial.println("LoRa Init Successful");
	#endif

	#ifdef ENABLE_BAROMETER
		MS.init();
		Serial.println("barometer init successfully");
	#endif


	#ifdef ENABLE_GPS
	if (myGNSS.begin() == false)
	{
		Serial.println(F("u-blox GNSS not detected at default I2C address. Please check wiring. Freezing."));
		while (1);
	}

	myGNSS.setI2COutput(COM_TYPE_UBX | COM_TYPE_NMEA); //Set the I2C port to output both NMEA and UBX messages
	myGNSS.saveConfigSelective(VAL_CFG_SUBSEC_IOPORT); //Save (only) the communications port settings to flash and BBR

	//This will pipe all NMEA sentences to the serial port so we can see them
	myGNSS.setNMEAOutputPort(Serial);
	#endif
}

void loop() {
	#ifdef MCU_TEST
		Serial.println("hello world");

		light_state = !light_state;

		digitalWrite(LED_RED, light_state ? HIGH : LOW);
		digitalWrite(LED_ORANGE, light_state ? HIGH : LOW);
		digitalWrite(LED_GREEN, light_state ? HIGH : LOW);
		digitalWrite(LED_BLUE, light_state ? HIGH : LOW);

	#endif

	#ifdef I2C_SCAN
		Serial.println("Beginning I2C Scan:");
		for (int i = 0; i<128; i++){
			Wire.beginTransmission(i);
			if (i == 0x69){
				Wire.requestFrom(0x69, 3);
			}
			if (!Wire.endTransmission()){
				Serial.print("Device found at: 0x");
				Serial.println(i, HEX);
			}
		}
		delay(1000);

	#endif


	#ifdef ENABLE_BAROMETER
		MS.read(12);
		float pressure = static_cast<float>(MS.getPressure() * 0.01 + 26.03);
		float temperature = static_cast<float>(MS.getTemperature() * 0.01);
		float altitude = static_cast<float>(-log(pressure * 0.000987) * (temperature + 273.15) * 29.254);
		Serial.print("Pressure: ");
		Serial.print(pressure);
		Serial.print(" Temp: ");
		Serial.print(temperature);
		Serial.print(" Altitude: ");
		Serial.println(altitude);
	#endif


	#ifdef ENABLE_GPS
		myGNSS.checkUblox();
	    // GNSS_StatusTypeDef status =  teseo.update();
		// GPGGA_Info_t gpgga_message = teseo.getGPGGAData();
		// GPRMC_Info_t gprmc_message = teseo.getGPRMCData();
		// GSV_Info_t gsv_message = teseo.getGSVData();
		
		// double lat = gpgga_message.xyz.lat;
		// double lon = gpgga_message.xyz.lon;
		// float alt = gpgga_message.xyz.alt;
		// float v = gprmc_message.speed;
		// uint16_t sat_count = gpgga_message.sats;
		// double new_lat = floor(lat / 100.) + std::fmod(lat, 100.) / 60.;
		// double new_lon = floor(lon / 100.) + std::fmod(lon, 100.) / 60.;
		// //float n_lat = gpgga_message.xyz.lat / 100.f * ((gpgga_message.xyz.ns == 'N') ? 1. : -1.);
		// //float n_lon = gpgga_message.xyz.lon / 100.f * ((gpgga_message.xyz.ns == 'E') ? 1. : -1.);
		// Serial.print("Time: ");
		// Serial.print(gpgga_message.utc.hh);
		// Serial.print(":");
		// Serial.print(gpgga_message.utc.mm);
		// Serial.print(":");
		// Serial.print(gpgga_message.utc.ss);
		// Serial.print(" Satellite Fixes: ");
		// Serial.print(sat_count);
		// Serial.print("/");
		// Serial.print(gsv_message.tot_sats);
		// Serial.print(" Fix: ");
		// Serial.printf("%f, %f (%f, %f)", new_lat, new_lon, lat, lon);
		// // Serial.print("/");
		// // Serial.print(n_lon);
		// Serial.print(" Altitude: ");
		// Serial.print(alt);
		// Serial.print(" Velocity: ");
		// Serial.print(v);
		// Serial.print(" Status: ");
		// Serial.println(status);
	#endif

	#ifdef ENABLE_LORA
		Serial.println("Sending LoRa message");

		memcpy(TxdBuffer, PingMsg, sizeof(PingMsg));
		BufferSize = sizeof(PingMsg);
		Radio.Send(TxdBuffer, BufferSize); // Sends the PING

		delay(1000);
	#endif

	// Serial.println("Hello world!");
	delay(1000);
}

