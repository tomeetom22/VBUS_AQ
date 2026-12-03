#ifndef SD_CARD_H
#define SD_CARD_H

#include <Arduino.h>

bool initLogger();
void updateLogger();
bool logAQ(const String &message);

#endif
