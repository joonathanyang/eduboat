#include "../include/accelerometer.h"

#define ACC_ADDR 0x68

void Accelerometer::writeRegister(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(ACC_ADDR); 
    Wire.write(reg);                    
    Wire.write(value);                  
    Wire.endTransmission();
}

Eigen::Vector3d Accelerometer::readSensor()
{
    Wire.beginTransmission(0x68); 
    Wire.write(0x3B);
    Wire.endTransmission(); 
    Wire.requestFrom(0x68,6);
    int16_t AccXLSB = Wire.read() << 8 | Wire.read();
    int16_t AccYLSB = Wire.read() << 8 | Wire.read();
    int16_t AccZLSB = Wire.read() << 8 | Wire.read();

    raw_acc.x() = AccXLSB / 4096;  
    raw_acc.y() = AccYLSB / 4096;  
    raw_acc.z() = AccZLSB / 4096;  

    return raw_acc;
}

void Accelerometer::initSensor()
{
    writeRegister(0x1C, 0x10); //8g, not in 9.81m/s
}