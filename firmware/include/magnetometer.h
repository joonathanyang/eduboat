#ifndef COMPASS_H
#define COMPASS_H

#include <Arduino.h>
#include <Wire.h>
#include <Eigen/Dese>

class Magnetometer
{
private:
  Eigen::Vector3d read();
  void calibrateCompass(Eigen::Vector3d raw_mag);
  void writeRegister(uint8_t reg, uint8_t value);

  Eigen::Vector3d magnetometer_values;

public:
  void init();
  void updateCompass();
  void collectAndPrint(); 

  double getXMag() const;
  double getYMag() const;
  double getZMag() const;
}

#endif
