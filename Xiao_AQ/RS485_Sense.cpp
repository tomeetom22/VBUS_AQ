#include "AQ_Helper.h"
#include <Arduino.h>
#include <Wire.h>
#include <SoftwareSerial.h>

// D5/D4 cannot be used as hardware UART RX/TX on the XIAO RP2040.
// The Arduino-Pico core implements this port using PIO.
static SoftwareSerial rs485(D5, D4); // RX, TX

void initRS485(int RS485_BAUD){
  // Start in recieve mode
  pinMode(D2, OUTPUT);
  digitalWrite(D2, LOW);
  rs485.begin(RS485_BAUD, SERIAL_8N1);
}

String readRS485(int timeout){
  String message;
  if (timeout <= 0) return message;
  // Measure start time
  unsigned long start_time = millis();
  // Turn on recieve mode
  pinMode(D2, OUTPUT);
  digitalWrite(D2, LOW);

  while(millis()-start_time < static_cast<unsigned long>(timeout)){

    // Read if bytes are available
    if(rs485.available()){
      const int received = rs485.read();
      if (received < 0) continue;
      if (received == '\n') {
        message.trim();
        return message;
      }
      message += static_cast<char>(received);
    } else {
      delay(1);
    }
  }
  // Return any partial text on timeout, or an empty String if nothing arrived.
  message.trim();
  return message;
}

void writeRS485(String message){
  // Set to send mode
  pinMode(D2,OUTPUT);
  digitalWrite(D2, HIGH);
  delay(1); // allow time to switch

  // Write message to line
  rs485.println(message);
  rs485.flush(); // Wait for transmission to finish before releasing the bus.

  // Turn back to RX mode
  digitalWrite(D2, LOW);
}
