#ifndef GYRO_H
#define GYRO_H

#include "sensors.h"

class Gyro: public Sensors
{
private:
    void writeRegister(uint8_t reg, uint8_t value) override;

    Eigen::Vector3d raw_gyro;

public:
    Eigen::Vector3d readSensor() override;
    void initSensor() override;
    void initGyroCal();
}

#endif