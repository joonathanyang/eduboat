#ifndef GPS_H 
#define GPS_H

#include <ArduinoEigenDense.h>
#include <TinyGPSPlus.h>

//can also measure velocity
class GPS
{
private:
  HardwareSerial& gpsSerial;
  TinyGPSPlus gps;

  double longitude;
  double latitude;

public:
  GPS(HardwareSerial& port);
  void beginGps(uint32_t);
  void updateGps();
  double getLatitude() const;
  double getLongitude() const;
};

#endif
