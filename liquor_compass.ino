#include <TinyGPS++.h>
#include <SoftwareSerial.h>
#include <LiquidCrystal.h>
#include <Servo.h>
#include <math.h>
#include <Adafruit_QMC5883P.h>

static const int RXPin = 6, TXPin = 7;
static const uint32_t GPSBaud = 9600;

TinyGPSPlus gps;
Adafruit_QMC5883P qmc;
SoftwareSerial gpsSer(RXPin, TXPin);
LiquidCrystal LCD(12, 11, 5, 4, 3, 2);
Servo servo1;
int servoPin = 9;

const int TZ_OFFSET = -8;

#define ECHO_RAW_NMEA 0

const int NUM_STORES = 11;
const float SLO_CORRECTION = 12.2f; // slo. east

// =====================================================
// Magnetometer calibration (user-provided values)
// Offsets: raw counts
// Scales: unitless multipliers
// =====================================================
const float MAG_OFF_X   = -229.0f;
const float MAG_OFF_Y   =  47.0f;
const float MAG_OFF_Z   =  633.0f;

const float MAG_SCALE_X = 1.011509f;
const float MAG_SCALE_Y = 1.007713f;
const float MAG_SCALE_Z = 0.981324f;
// =====================================================

// =====================================================
// Continuous-rotation servo settings
// SERVO_NEUTRAL: µs where the servo stops. Tune in ~5µs steps
//   until it truly holds still (typically 1450–1550).
// SERVO_DEAD_BAND: heading error (degrees) within which we stop.
// SERVO_SPEED: µs deviation from neutral when spinning; tune for
//   desired rotation speed (100 = slow, 300 = fast).
// =====================================================
const int   SERVO_NEUTRAL   = 1480;   // µs — confirmed stop point from calibration scan
const float SERVO_DEAD_BAND = 10.0f;  // degrees — stop when within this
const int   SERVO_SPEED     = 20;    // µs — spin speed offset from neutral
// =====================================================

struct Store {
  float lat;
  float lon;
  char name[25];
};

Store stores[NUM_STORES] = {{35.293155, -120.662193, "Campus Bottle"},
                            {35.278134, -120.666185, "Sandy's Deli-Liquor"},
                            {35.278644, -120.658833, "Beverage House Liquor"},
                            {35.314855, -120.831691, "Los Osos Liquors"},
                            {35.253098, -120.669880, "SLO Beverage 'n More"},
                            {35.260964, -120.650579, "Crossroads Liquor & Deli"},
                            {35.252521, -120.687928, "BevMo!"},
                            {35.294180, -120.672278, "Cork 'N Bottle"},
                            {35.155806, -120.667963, "Shell Beach Liquors"},
                            {35.139954, -120.640768, "Pismo Beach Liquor"},
                            {35.366005, -120.850212, "Morro Bay Spirits"}};

struct LocalDateTime {
  uint8_t hour;
  uint8_t minute;
  uint8_t second;
  uint8_t month;
  uint8_t day;
  uint16_t year;
};

bool isLeapYear(uint16_t year) {
  return (year % 4 == 0 && year % 100 != 0) || (year % 400 == 0);
}

uint8_t daysInMonth(uint8_t month, uint16_t year) {
  const uint8_t days[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  if (month == 2 && isLeapYear(year)) return 29;
  return days[month - 1];
}

LocalDateTime getLocalDateTime(int tzOffsetHours) {
  LocalDateTime local;

  int totalHours = (int)gps.time.hour() + tzOffsetHours;
  int dayOffset = 0;

  if (totalHours < 0) {
    dayOffset = -1;
    totalHours += 24;
  } else if (totalHours >= 24) {
    dayOffset = 1;
    totalHours -= 24;
  }

  local.hour = totalHours;
  local.minute = gps.time.minute();
  local.second = gps.time.second();

  int day = gps.date.day() + dayOffset;
  int month = gps.date.month();
  int year = gps.date.year();

  if (day < 1) {
    month--;
    if (month < 1) {
      month = 12;
      year--;
    }
    day = daysInMonth(month, year);
  } else if (day > daysInMonth(month, year)) {
    day = 1;
    month++;
    if (month > 12) {
      month = 1;
      year++;
    }
  }

  local.day = day;
  local.month = month;
  local.year = year;

  return local;
}

void lcdPrintLine(uint8_t row, const char* text) {
  LCD.setCursor(0, row);
  LCD.print("                ");
  LCD.setCursor(0, row);
  LCD.print(text);
}

float convertToRadians(float num){
  return (num * PI / 180.0);
}

float initalBearing(float lat1, float lon1, float lat2, float lon2){
  float deltaLambda = convertToRadians(lon2) - convertToRadians(lon1);
  float radlon1 = convertToRadians(lon1);
  float radlon2 = convertToRadians(lon2);
  float radlat1 = convertToRadians(lat1);
  float radlat2 = convertToRadians(lat2);
  float radBearing = atan2(sin(deltaLambda) * cos(radlat2),
                           cos(radlat1) * sin(radlat2) - sin(radlat1) * cos(radlat2) * cos(deltaLambda));
  float degreeBearing = radBearing * (180/PI);
  return fmod(degreeBearing + 360.0f, 360.0f);
}

float wrapTo180(float a) {        // result (-180, 180]
  a = fmod(a + 180.0f, 360.0f);   // wrap to [0,360)
  if (a < 0) a += 360.0f;
  return a - 180.0f;              // shift back
}

float haversineDistance(float lat1, float lon1, float lat2, float lon2) {
  const float R = 6371000.0;

  float phi1 = lat1 * PI / 180.0;
  float phi2 = lat2 * PI / 180.0;
  float deltaPhi = (lat2 - lat1) * PI / 180.0;
  float deltaLambda = (lon2 - lon1) * PI / 180.0;

  float a = sin(deltaPhi / 2.0) * sin(deltaPhi / 2.0) +
            cos(phi1) * cos(phi2) *
            sin(deltaLambda / 2.0) * sin(deltaLambda / 2.0);

  float c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));

  return R * c;
}

int findCloseStore(float lat, float lon) {
  int closest = 0;
  float closeDist = haversineDistance(lat, lon, stores[0].lat, stores[0].lon);

  for (int i = 1; i < NUM_STORES; i++) {
    float dist = haversineDistance(lat, lon, stores[i].lat, stores[i].lon);
    if (dist < closeDist) {
      closeDist = dist;
      closest = i;
    }
  }
  return closest;
}

void setup() {
  Serial.begin(115200);
  gpsSer.begin(GPSBaud);
  LCD.begin(16, 2);

  qmc.begin();

  lcdPrintLine(0, "GPS + LCD Test");
  lcdPrintLine(1, "Waiting for fix");

  servo1.attach(servoPin);
  servo1.writeMicroseconds(SERVO_NEUTRAL);  // stop at startup

  qmc.setMode(QMC5883P_MODE_CONTINUOUS);
  qmc.setODR(QMC5883P_ODR_50HZ);
  qmc.setOSR(QMC5883P_OSR_4);
  qmc.setDSR(QMC5883P_DSR_2);
  qmc.setRange(QMC5883P_RANGE_8G);
  qmc.setSetResetMode(QMC5883P_SETRESET_ON);
}

void loop() {
  while (gpsSer.available()) {
    char c = gpsSer.read();
    gps.encode(c);
#if ECHO_RAW_NMEA
    Serial.write(c);
#endif
  }

  static unsigned long last = 0;
  static bool page = false;
  if (millis() - last >= 1000) {
    last = millis();
    page = !page;

    // ==== Compute once and reuse ====
    bool hasFix = gps.location.isValid();
    int closest = -1;
    double fixLat = 0.0, fixLon = 0.0;
    if (hasFix) {
      fixLat = round(gps.location.lat() * 1000000.0) / 1000000.0;
      fixLon = round(gps.location.lng() * 1000000.0) / 1000000.0;
      closest = findCloseStore(fixLat, fixLon);
    }

    // ---- Serial prints (unchanged style) ----
    Serial.print(F("Time(UTC): "));
    if (gps.time.isValid()) {
      if (gps.time.hour()   < 10) Serial.print('0'); Serial.print(gps.time.hour());   Serial.print(':');
      if (gps.time.minute() < 10) Serial.print('0'); Serial.print(gps.time.minute()); Serial.print(':');
      if (gps.time.second() < 10) Serial.print('0'); Serial.print(gps.time.second());
    } else {
      Serial.print(F("---"));
    }

    Serial.print(F(" | Date: "));
    if (gps.date.isValid()) {
      if (gps.date.month() < 10) Serial.print('0'); Serial.print(gps.date.month()); Serial.print('/');
      if (gps.date.day()   < 10) Serial.print('0'); Serial.print(gps.date.day());   Serial.print('/');
      Serial.print(gps.date.year());
    } else {
      Serial.print(F("---"));
    }

    Serial.print(F(" | Lat/Lng: "));
    if (hasFix) {
      Serial.print(gps.location.lat(), 6);
      Serial.print(F(", "));
      Serial.print(gps.location.lng(), 6);
      Serial.print('\n');

      Serial.print(F("Initial Bearing: "));
      Serial.print(initalBearing(gps.location.lat(), gps.location.lng(),
                                 stores[closest].lat, stores[closest].lon));
      Serial.print('\n');
      Serial.print(stores[closest].name);
      Serial.print('\n');
    } else {
      Serial.print(F("---"));
    }
    Serial.println();

    // ---- Magnetometer heading (true) ----
    int16_t qx, qy, qz;
    qmc.getRawMagnetic(&qx, &qy, &qz);

    // Apply calibration (offset + scale)
    float xc = ((float)qx - MAG_OFF_X) * MAG_SCALE_X;
    float yc = ((float)qy - MAG_OFF_Y) * MAG_SCALE_Y;
    float zc = ((float)qz - MAG_OFF_Z) * MAG_SCALE_Z;

    float headingMag = atan2(yc, xc) * 180.0 / PI;
    if (headingMag < 0) headingMag += 360.0;
    float heading_true = headingMag + SLO_CORRECTION;
    if (heading_true >= 360.0) heading_true -= 360.0;

    Serial.print(F(" | True Heading: "));
    Serial.print(heading_true, 1);

    // ---- Continuous-rotation servo control ----
    if (hasFix && closest >= 0) {
      float bearingTrue = initalBearing(gps.location.lat(), gps.location.lng(),
                                        stores[closest].lat, stores[closest].lon);
      float rel = wrapTo180(bearingTrue - heading_true); // signed error: negative=left, positive=right

      if (fabs(rel) <= SERVO_DEAD_BAND) { // within 10° — stop
        servo1.writeMicroseconds(SERVO_NEUTRAL);
        servo1.detach();
      } else {
        if (!servo1.attached()) {
          servo1.attach(servoPin);
        }
        if (rel > 0) {
          servo1.writeMicroseconds(SERVO_NEUTRAL + SERVO_SPEED); // right
        } else {
          servo1.writeMicroseconds(SERVO_NEUTRAL - SERVO_SPEED); // left
        }
}
    } else {
      servo1.writeMicroseconds(SERVO_NEUTRAL);            // no fix — stop
    }

    Serial.println();

    // ---- LCD ----
    if (!hasFix && !gps.time.isValid() && !gps.date.isValid()) {
      lcdPrintLine(0, "No GPS data yet");
      lcdPrintLine(1, "Check wiring/baud");
    } else if (!hasFix) {
      char l1[17], l2[17];
      if (gps.time.isValid() && gps.date.isValid()) {
        LocalDateTime local = getLocalDateTime(TZ_OFFSET);
        snprintf(l1, sizeof(l1), "PST %02d:%02d:%02d", local.hour, local.minute, local.second);
        snprintf(l2, sizeof(l2), "%02d/%02d/%04d", local.month, local.day, local.year);
      } else {
        snprintf(l1, sizeof(l1), "PST --:--:--");
        snprintf(l2, sizeof(l2), "Date --/--/----");
      }
      lcdPrintLine(0, l1);
      lcdPrintLine(1, l2);
    } else {
      if (!page) {
        char l1[17], l2[17];
        if (gps.time.isValid() && gps.date.isValid()) {
          LocalDateTime local = getLocalDateTime(TZ_OFFSET);
          snprintf(l1, sizeof(l1), "PST %02d:%02d:%02d", local.hour, local.minute, local.second);
          snprintf(l2, sizeof(l2), "%02d/%02d/%04d", local.month, local.day, local.year);
        } else {
          snprintf(l1, sizeof(l1), "PST --:--:--");
          snprintf(l2, sizeof(l2), "Date --/--/----");
        }
        lcdPrintLine(0, l1);
        lcdPrintLine(1, l2);
      } else {
        char l1[17], l2[17];
        snprintf(l1, sizeof(l1), "Closest Store:");
        snprintf(l2, sizeof(l2), "%s", stores[closest].name);
        lcdPrintLine(0, l1);
        lcdPrintLine(1, l2);
      }
    }
  }
}
