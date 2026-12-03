/**
 Adapted from RAK Example program and LEMSv3 (Fabien Margairaz)
 Thomas Wright
 Nov 30, 2026
 */
#include <Wire.h>
#include <ArduinoRS485.h> //Click here to get the library: http://librarymanager/All#ArduinoRS485
#include "RequestAQ.h"
#include "SD_Card.h"

#define OUTPUT_FREQ 10000 // ms
#define DEBUG 1 //0 for debug prints, 1 for nothing
unsigned long sample_time = 0;

void setup()
{
	// Initialize onboard LEDS
	pinMode(PIN_LED1,OUTPUT);
	pinMode(PIN_LED2,OUTPUT);
	// Initialize Serial for debug output
	time_t timeout = millis();
	Serial.begin(115200);
	while (!Serial)
	{
		if ((millis() - timeout) < 5000)
		{
			// Blink LEDs and delay
			digitalWrite(PIN_LED1, !digitalRead(PIN_LED1));
			digitalWrite(PIN_LED2, !digitalRead(PIN_LED2));
			delay(100);
		}
		else
		{
			break;
		}
	}
	// Make sure they're off
	digitalWrite(PIN_LED1, LOW);
	digitalWrite(PIN_LED2, LOW);

	RS485.begin(9600);
	initLogger();
}

void loop()
{
	if(millis() - sample_time > OUTPUT_FREQ){
		// Set clock again
		sample_time = millis();
		// Turn on green LED
		digitalWrite(PIN_LED1, HIGH);
		updateLogger();
		
		// Request from Sensor 0
		requestAQ(0);
		String response0 = readAQResponse();
		logAQ(response0);
		delay(300);

		// Request from Sensor 1
		// requestAQ(1);
		// String response1 = readAQResponse();

		if (DEBUG){
			Serial.println(response0);
			// Serial.println(response1);
		}

		/* IO2 LOW  3V3_S OFF */
		digitalWrite(PIN_LED1, LOW);
		} else delay(10);
}
