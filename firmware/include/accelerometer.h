#ifndef ACCELEROMETER_H
#define ACCELEROMETER_H

#include "sensors.h"
#include "config.h"

namespace attitude 
{
  class Config; 
}

class Accelerometer: public Sensors
{

private:
    void writeRegister(uint8_t reg, uint8_t value) override;

    Eigen::Vector3d raw_acc;
public:
    Eigen::Vector3d readSensor() override;
    void initSensor() override;
    
    //use it to determine R_a offline
    void printCov(const attitude::Config&) override;
};

#endif