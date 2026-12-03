/* Measure OPCN3 and Ozone data, transmit over RS485
 Adapted from Seeed Studios Example Code + Alexei Perelet's OPC code
 Thomas Wright
 Nov 30, 2026
 */
#include <Arduino.h>
#include "AQ_Helper.h"
#include "RS485_Sense.h"
#include <Wire.h>
#include <OPCN3.h>
#include <array>

#define SERIAL_BAUD 115200
#define RS485_BAUD 9600
#define DEBUG 0 // Set to 1 for debug printing
#define NODE 0 // sensor number (can't do normal config since no card on this)

String command;
std::array<float,3> ozone = {-99.0f,-99.0f,-99.0f};
bool adcReady = false;
bool opcReady = false;
String opcSerial = "";

void setup() {
  // Start up serial and delay until ready
  Serial.begin(SERIAL_BAUD);
  unsigned long start = millis();
  while (!Serial && millis() - start < 5000) {
    delay(10);
  }

  // Initialize RS485
  initRS485(RS485_BAUD);
  // Initialize ADC
  adcReady = initADC();
  delay(250);

  // Start and wait for OPC
  start = millis();
  while(!opcReady && millis()-start<15000){
    opcReady = initOPC();
    delay(1000);
  }

  if(!opcReady){
    Serial.println("WARNING: OPC Initialization Timed Out");
  } else{
    // Read OPC Serial
    opcSerial = getOPCSerial();
  }

  // Debug printing
  if(DEBUG){
    Serial.println("RS485 receiver ready Node "+String(NODE));
  }
}

void loop() {
  // Scan the RS485 line
  command = readRS485();
  if (command == ("M"+String(NODE))) {
    // Initialize txBuffer
    char gasBuffer[64]="-99.0,-99.0,-99.0";
    String opcBuffer;
    char outStr[512];
    // Check ozone if init success
    if(adcReady){
      // Ready ADC
      ozone = getADC();
      formatPacket(ozone,gasBuffer,sizeof(gasBuffer));
    }
    if(opcReady){
      // Read PM bins
      opcBuffer = getOPC();
    }
    // Write back values
    snprintf(outStr, sizeof(outStr), "Node %d,%s,%s,%s", NODE, gasBuffer,opcSerial.c_str(),opcBuffer.c_str());
    writeRS485(outStr);
    // Show if we're recieving the message
    if(DEBUG){
      Serial.print("Message recieved: ");
      Serial.println(command);
      Serial.println(outStr);
    }
  } else if (command == ("I" + String(NODE))){
      opcReady = initOPC();
  }
}
