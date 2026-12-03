#ifndef SENSORS_H
#define SENSORS_H

#include <ArduinoEigenDense.h>
#include <Wire.h>
#include "config.h"

namespace attitude 
{
  class Config; 
}

class Sensors
{
private:
    virtual void writeRegister(uint8_t, uint8_t) = 0;

public:
    virtual ~ Sensors(){};
    virtual Eigen::Vector3d readSensor() = 0;
    virtual void initSensor() = 0;

    virtual void printCov(const attitude::Config&) = 0;

    //non pure-virutal
    virtual void initGyroCal(attitude::Config&){};
};

#endif