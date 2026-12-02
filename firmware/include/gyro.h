#ifndef GYRO_H
#define GYRO_H

#include "sensors.h"


//forward declaration
namespace attitude 
{
  class Config; 
}

class Gyro: public Sensors
{
private:
    void writeRegister(uint8_t reg, uint8_t value) override;

    Eigen::Vector3d raw_gyro;

public:
    Eigen::Vector3d readSensor() override;
    void initSensor() override;

    void initGyroCal(attitude::Config&) override;
    void printCov(const attitude::Config&) override;
};

#endif