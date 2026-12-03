#ifndef AQ_HELPER_H
#define AQ_HELPER_H

#include <Adafruit_ADS1X15.h>
#include <array>

extern Adafruit_ADS1115 ads;

String getHeader();
bool initADC();
bool initOPC();
String getOPCSerial();
String getOPC();
std::array<float,3> getADC();
void formatPacket(const std::array<float,3>& afeReadings, char* outBuffer, size_t bufferSize);


#endif