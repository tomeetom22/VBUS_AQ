#include <Arduino.h>
#include "AQ_Helper.h"
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <OPCN3.h>
#include <SPI.h>
#include <array>

const char HEADER[] = "Node,Diff_01V,Diff_23V,PT_V,OPC_serial,"
  "b0,b1,b2,b3,b4,b5,b6,b7,b8,b9,b10,b11,b12,b13,b14,b15,b16,b17,b18,b19,"
  "b20,b21,b22,b23,tof1,tof3,tof5,tof7,period_s,flow,temp_C,rh,"
  "rej_glitch,rej_tof,rej_ratio,rej_range,fan,laser,crc,PM1,PM2_5,PM10";

// Need to externally declare the ads
Adafruit_ADS1115 ads;
OPCN3 opc(D7); // Initialize on D7

String getHeader(){
  return HEADER;
}

bool initADC(){
  // Set I2C pins
  if(!Wire.setSDA(D0)||!Wire.setSCL(D1)){
    Serial.println("WARNING: Failed to initialize I2C pins.");
    return false;
  }
  // Start up Wire and ADC
  Wire.begin();
  // Configure ADC to wire
  if(!ads.begin(0x48, &Wire)){
    Serial.println("WARNING: Failed to initialize ADC.");
    return false;
  }
  // Set gain
  ads.setGain(GAIN_TWOTHIRDS); // Set to default
  return true;
}

bool initOPC(){
  SPI.begin();
  if(!opc.initialize()){
    Serial.print("WARNING: OPC Initialization Failed! Last SPI response: ");
    Serial.println(opc.lastResponse(), HEX);
    return false;
  }
  return true;
}

String getOPCSerial(){
  String opcSerial = opc.getSerialNumber();
  opcSerial.trim();
  return opcSerial;
}

String getOPC(){
  static unsigned int readFailed = 0;

  DACandPowerStatus status = opc.readDACandPowerStatus();

  if (!status.valid || !status.fanOn) {
    Serial.println("OPC status unavailable or fan off; reinitializing...");
    bool restarted = opc.initialize();
    Serial.println(restarted ? "OPC reinitialized" : "OPC restart failed");

    // Wait until the next request for a fresh histogram.
    return "OPC_ERROR";
  }
  
  HistogramData hist = opc.readHistogramData();

  if(hist.valid){
    readFailed = 0;
    return hist.toString();
  }

  // Handle failure
  Serial.print("WARNING: Invalid OPC hist. Consecutive failures:  ");
  Serial.print(++readFailed);
  Serial.print(". last SPI response: 0x");
  Serial.println(opc.lastResponse(),HEX);
  
  // Attempt a restart after 3 failures
  if(readFailed>=3){
    Serial.println("Attempting OPC restart...");
    bool restarted = opc.initialize();
    Serial.println(restarted ? "OPC reinitialized" : "OPC restart failed");
    readFailed = 0;
  }
  return "OPC_ERROR";
}

std::array<float,3> getADC(){
  std::array<float,3> afeReadings; // Init array
  afeReadings.fill(-99.0f); // Zero out array
  int16_t raw;

  // Read sensor 1 diff
  raw = ads.readADC_Differential_0_1();
  afeReadings[0] = ads.computeVolts(raw);
  // Read sensor 2 diff
  raw = ads.readADC_Differential_2_3();
  afeReadings[1] = ads.computeVolts(raw);
  // Read PT1000 voltage
  raw = ads.readADC_SingleEnded(3);
  afeReadings[2] = ads.computeVolts(raw);

  // Returns Sensor 1 diff, sensor 2 diff, PT1000 voltage
  return afeReadings;
}

void formatPacket(const std::array<float,3>& afeReadings, char* outBuffer, size_t bufferSize){
  snprintf(outBuffer, bufferSize, "%.5f,%.5f,%.5f",
            afeReadings[0],afeReadings[1],afeReadings[2]);
}