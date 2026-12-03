#include "SD_Card.h"
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <SparkFun_u-blox_GNSS_Arduino_Library.h>

static SFE_UBLOX_GNSS gps;
static File datafile;
static bool sdReady = false;
static bool gpsReady = false;
static bool timeValid = false;
static unsigned long clockMillis = 0;
static uint32_t clockSeconds = 0; // Seconds since 2000-01-01 UTC.
static uint32_t gpsStale = 0;
static char dataName[] = "AQ01XX.CSV";
static const char gpsName[] = "AQ01XX_G.CSV";
static const char HEADER[] = "timestamp,GPS_STALE,Node,Diff_01V,Diff_23V,PT_V,OPC_serial,"
  "b0,b1,b2,b3,b4,b5,b6,b7,b8,b9,b10,b11,b12,b13,b14,b15,b16,b17,b18,b19,"
  "b20,b21,b22,b23,tof1,tof3,tof5,tof7,period_s,flow,temp_C,rh,"
  "rej_glitch,rej_tof,rej_ratio,rej_range,fan,laser,crc,PM1,PM2_5,PM10";

static bool leapYear(unsigned year) {
  return year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
}

static unsigned daysInMonth(unsigned year, unsigned month) {
  static const uint8_t days[] = {31,28,31,30,31,30,31,31,30,31,30,31};
  return days[month - 1] + (month == 2 && leapYear(year));
}

static uint32_t toSeconds(unsigned year, unsigned month, unsigned day,
                          unsigned hour, unsigned minute, unsigned second) {
  uint32_t days = 0;
  for (unsigned y = 2000; y < year; ++y) days += leapYear(y) ? 366 : 365;
  for (unsigned m = 1; m < month; ++m) days += daysInMonth(year, m);
  return (days + day - 1) * 86400UL + hour * 3600UL + minute * 60UL + second;
}

static void advanceClock() {
  unsigned long now = millis();
  uint32_t seconds = (now - clockMillis) / 1000UL;
  clockSeconds += seconds;
  clockMillis += seconds * 1000UL;
}

static void getTimestamp(char *out, size_t size) {
  advanceClock();
  uint32_t days = clockSeconds / 86400UL;
  uint32_t remaining = clockSeconds % 86400UL;
  unsigned year = 2000, month = 1;
  while (days >= (leapYear(year) ? 366U : 365U)) {
    days -= leapYear(year) ? 366U : 365U;
    ++year;
  }
  while (days >= daysInMonth(year, month)) days -= daysInMonth(year, month++);
  snprintf(out, size, "%04u-%02u-%02lu %02lu:%02lu:%02lu", year, month,
           (unsigned long)days + 1, (unsigned long)(remaining / 3600),
           (unsigned long)((remaining / 60) % 60), (unsigned long)(remaining % 60));
}

static void logGPS(const char *timestamp) {
  bool newFile = !SD.exists(gpsName);
  File file = SD.open(gpsName, FILE_WRITE);
  if (!file) { Serial.println("WARNING: Cannot open GPS file"); return; }
  if (newFile) file.println("timestamp,FixType,Lat_deg,Long_deg,Alt_m");
  file.print(timestamp); file.print(','); file.print(gps.getFixType()); file.print(',');
  file.print(gps.getLatitude() / 10000000.0, 7); file.print(',');
  file.print(gps.getLongitude() / 10000000.0, 7); file.print(',');
  file.println(gps.getAltitude() / 1000.0, 3);
  file.close();
}

bool initLogger() {
  clockMillis = millis();
  Wire.begin();
  SPI.begin();
  pinMode(SS, OUTPUT);
  digitalWrite(SS, HIGH);
  sdReady = SD.begin(SS);
  if (!sdReady) Serial.println("WARNING: SD initialization failed");

  gpsReady = gps.begin();
  if (gpsReady) gps.setI2COutput(COM_TYPE_UBX);
  else Serial.println("WARNING: GPS not detected; using elapsed time");
  updateLogger();

  if (!sdReady) return false;
  bool available = false;
  for (unsigned i = 0; i < 100; ++i) {
    dataName[6] = '0' + i / 10;
    dataName[7] = '0' + i % 10;
    if (!SD.exists(dataName)) { available = true; break; }
  }
  if (!available) { Serial.println("WARNING: No unused data filename"); sdReady = false; return false; }
  datafile = SD.open(dataName, FILE_WRITE);
  if (!datafile) { Serial.println("WARNING: Cannot create data file"); sdReady = false; return false; }
  datafile.println(HEADER);
  datafile.flush();
  Serial.print("Logging to "); Serial.println(dataName);
  return true;
}

void updateLogger() {
  static unsigned long lastGPSLog = 0;
  static bool gpsLogged = false;
  advanceClock();
  if (!gpsReady || !gps.getPVT(300) || !gps.getDateValid() || !gps.getTimeValid()) {
    if (gpsStale != UINT32_MAX) ++gpsStale;
    return;
  }
  unsigned year = gps.getYear(), month = gps.getMonth(), day = gps.getDay();
  unsigned hour = gps.getHour(), minute = gps.getMinute(), second = gps.getSecond();
  if (year < 2000 || year > 2135 || month < 1 || month > 12 || day < 1 ||
      day > daysInMonth(year, month) || hour > 23 || minute > 59 || second > 59) {
    if (gpsStale != UINT32_MAX) ++gpsStale;
    return;
  }
  clockSeconds = toSeconds(year, month, day, hour, minute, second);
  clockMillis = millis();
  timeValid = true;
  gpsStale = 0;
  if (sdReady && gps.getFixType() >= 2 && (!gpsLogged || millis() - lastGPSLog >= 86400000UL)) {
    char timestamp[20];
    getTimestamp(timestamp, sizeof(timestamp));
    logGPS(timestamp);
    gpsLogged = true;
    lastGPSLog = millis();
  }
}

bool logAQ(const String &message) {
  if (!sdReady || !datafile) return false;
  char timestamp[20];
  getTimestamp(timestamp, sizeof(timestamp));
  datafile.print(timestamp); datafile.print(',');
  // -1 identifies the synthetic clock before the first valid GPS time.
  if (!timeValid) datafile.print(-1); else datafile.print(gpsStale);
  datafile.print(',');
  bool ok = datafile.println(message) > 0;
  datafile.flush();
  if (!ok) Serial.println("WARNING: Failed to write data");
  return ok;
}
