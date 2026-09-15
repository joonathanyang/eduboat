#ifndef GPS_H 
#define GPS_H

#include <Arduino.h>
#include <SoftwareSerial.h>
#include <TinyGPSPlus.h>

//can also measure velocity
class GPS
{
private:
  SoftwareSerial gpsSerial;
  TinyGPSPlus gps;

  double longitude;
  double latitude;

public:
  GPS(const int RXpin, const int TXpin);
  void updateGps();
  double getLatitude() const;
  double getLongitude() const;
};

#endif
