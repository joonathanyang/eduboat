#ifndef COMPASS_H
#define COMPASS_H

#include <ArduinoEigenDense.h>
#include <Wire.h>
#include "sensors.h"

class Magnetometer: public Sensors
{
private:
  void writeRegister(uint8_t reg, uint8_t value) override;
  
  Eigen::Vector3d raw_mag;
  const Eigen::Matrix3d A_inv; //hardcode from calibration
  const Eigen::Vector3d b;

public:
    Eigen::Vector3d readSensor() override;
    void initSensor() override;

    Eigen::Matrix3d get_Ainv() const;
    Eigen::Vector3d getb() const;
    
    // for debugg
    void collectAndPrint();
    double getXMag() const;
    double getYMag() const;
    double getZMag() const;
};

#endif