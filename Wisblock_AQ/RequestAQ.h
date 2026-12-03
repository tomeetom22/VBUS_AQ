#ifndef REQUESTAQ_H
#define REQUESTAQ_H

#include <Arduino.h>

void powerCycle();
void requestAQ(int sensor);
String readAQResponse(int timeout=3000);

#endif
