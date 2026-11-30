#ifndef SENSORS_H
#define SENSORS_H

#include <ArduinoEigenDense.h>
#include <Wire.h>

class Sensors
{
private:
    virtual void writeRegister(uint8_t, uint8_t) = 0;
    virtual Eigen::Vector3d calibrateSensor() = 0;

public:
    virtual ~ Sensors(){};
    virtual Eigen::Vector3d readSensor() = 0;
    virtual void initSensor() = 0;
};

#endif