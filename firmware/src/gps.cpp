#include "../include/gps.h"

//ex serial 1 corresponds to rx = 0, tx =1 
GPS::GPS(HardwareSerial& port)
  :gpsSerial(port) {}

void GPS::beginGps(uint32_t baud)
{
  gpsSerial.begin(baud);
}

void GPS::updateGps()
{
  while(gpsSerial.available() > 0)
  {
    gps.encode(gpsSerial.read());
  }
  
  if (gps.location.isUpdated())
  {
    latitude = gps.location.lat();
    longitude = gps.location.lng();
  }
}

double GPS::getLatitude() const
{
  return latitude;
}

double GPS::getLongitude() const
{
  return longitude;
}
