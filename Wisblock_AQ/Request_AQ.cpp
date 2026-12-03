#include "RequestAQ.h"
#include <Wire.h>
#include <ArduinoRS485.h>

void powerCycle(){
  // Future code to trip the MOSFET
}

void requestAQ(int sensor){
  /* IO2 HIGH  3V3_S ON */
	pinMode(WB_IO2, OUTPUT);
	digitalWrite(WB_IO2, HIGH);
	delay(300);
	RS485.receive();
	RS485.beginTransmission();
	/* IO2 HIGH  3V3_S ON */
  
  // Construct our message
  char message[4];
  message[0]='M';
  message[1]=sensor + '0';  //conversion to char
  message[2]='\n';          //line break
  message[3]='\0';          // Terminator byte

	RS485.write(message);
	RS485.endTransmission();
	
}

String readAQResponse(int timeout){
  String response;
  bool complete = false;
  bool overflow = false;
  unsigned long start_time = millis();
  while (timeout > 0 && millis() - start_time < (unsigned long)timeout && !complete) {
    while (RS485.available() > 0) {
      int incoming = RS485.read();
      if (incoming == '\n') { complete = true; break; }
      if (incoming >= 0 && incoming != '\r') {
        if (response.length() < 511) response += (char)incoming;
        else overflow = true;
      }
    }
    if (!complete) delay(1);
  }
  RS485.noReceive();
  digitalWrite(WB_IO2, LOW);
  if (overflow) return "Response Too Long";
  if (!complete) return "Response Timed Out";
  return response;
}
