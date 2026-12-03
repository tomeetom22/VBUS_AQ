#ifndef RS485_SENSE_H
#define RS485_SENSE_H

#include <Arduino.h>
#include <Wire.h>

void initRS485(int RS485_BAUD);
String readRS485(int timeout=750);
void writeRS485(String message);

#endif