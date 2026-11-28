#ifndef COMPASS_H
#define COMPASS_H

#include <ArduinoEigenDense.h>
#include <Wire.h>

class Magnetometer
{
private:
  Eigen::Vector3d readMag();
  void writeRegister(uint8_t reg, uint8_t value);

  Eigen::Vector3d raw_mag;
  const Eigen::Matrix3d A_inv; //hardcode from calibration
  const Eigen::Vector3d b;

public:
  void init();
  void collectAndPrint(); 

  double getXMag() const;
  double getYMag() const;
  double getZMag() const;

  Eigen::Matrix3d getA_inv() const;
  Eigen::Vector3d getb() const;
};

#endif
