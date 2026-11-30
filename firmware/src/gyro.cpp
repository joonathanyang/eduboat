#include "gyro.h"
#include "config.h"

#define IMU_ADDR 0x68

void Gyro::writeRegister(uint8_t, uint8_t)
{
    Wire.beginTransmission(IMU_ADDR);   // 0x68, I²C-adressen
    Wire.write(reg);                    // vilket register
    Wire.write(value);                  // vad som ska skrivas
    Wire.endTransmission();
}

Eigen::Vector3d Gyro::readSensor()
{
    
}

void Gyro::initSensor()
{

}

void Gyro::initGyroCal()
{
    Eigen::Vector3d gyro_samples = Eigen::Vector3d::Zero();

    for (int i = 0; i < 2000, i++)
    {
       readSensor();
       gyro_samples.x() += raw_gyro.x(); 
       gyro_samples.y() += raw_gyro.y(); 
       gyro_samples.z() += raw_gyro.z(); 
    }

    Eigen::Vector3d rate_cal_vec = 
    Eigen::Vector3d (raw_gyro.x()/2000, 
                    raw_gyro.x()/2000, 
                    raw_gyro.x()/2000) 
    
    attitude::Config& cfg;
    cfg.bg0 = rate_cal_vec; 
}

