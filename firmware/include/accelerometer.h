#ifndef ACCELEROMETER_H
#define ACCELEROMETER_h

#include "sensors.h"

class Accelerometer: public Sensors
{

private:
    void writeRegister(uint8_t reg, uint8_t value) override;
    
    Eigen::Vector3d raw_acc;

public:
    Eigen::Vector3d readSensor() override;
    void initSensor() override;
};




#endif