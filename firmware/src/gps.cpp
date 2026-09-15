#include "../include/gps.h"

//pins in constructor more modulare
GPS::GPS(const int RXpin, const int TXpin)
  :gpsSerial(RXpin, TXpin)
  {
    //begin, better here than in setup
    gpsSerial.begin(9600);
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
