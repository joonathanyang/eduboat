#include "../include/gyro.h"
#include "../include/config.h"

#define IMU_ADDR 0x68 //Ic2 adress
#define DEG_2_RAD M_PI / 180.0
//private

void Gyro::writeRegister(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(IMU_ADDR); 
    Wire.write(reg);                    
    Wire.write(value);                  
    Wire.endTransmission();
}

//public
Eigen::Vector3d Gyro::readSensor()
{
    Wire.beginTransmission(0x68); //Access gyro register
    Wire.write(0x43);
    Wire.endTransmission();
    Wire.requestFrom(0x68,6);
    int16_t GyroX=Wire.read()<<8 | Wire.read();
    int16_t GyroY=Wire.read()<<8 | Wire.read();
    int16_t GyroZ=Wire.read()<<8 | Wire.read();

    raw_gyro.x() = (GyroX / 65.5f) * DEG_2_RAD;
    raw_gyro.y() = (GyroY / 65.5f) * DEG_2_RAD;
    raw_gyro.z() = (GyroZ / 65.5f) * DEG_2_RAD;
    
    return raw_gyro;
}

void Gyro::initSensor()
{
    writeRegister(0x6B, 0x00); //write gyro and acc register
    writeRegister(0x1A, 0x03); //set lowpass filter 10hz (0x05) , eller  44hz (0x03) som joop 
    writeRegister(0x1B, 0x8);  //set scale range 500deg/s
}

void Gyro::initGyroCal(attitude::Config& cfg)
{
    Eigen::Vector3d gyro_samples = Eigen::Vector3d::Zero();

    for (int i = 0; i < 2000; i++)
    {
       readSensor();
       gyro_samples.x() += raw_gyro.x(); 
       gyro_samples.y() += raw_gyro.y(); 
       gyro_samples.z() += raw_gyro.z(); 
    }

    Eigen::Vector3d rate_cal_vec = 
    Eigen::Vector3d (gyro_samples.x()/2000, 
                     gyro_samples.y()/2000, 
                     gyro_samples.z()/2000);
    
    cfg.bg0 = rate_cal_vec; 
}

void Gyro::printCov(const attitude::Config& cfg)
{
    const int N = 2000;

    Eigen::Vector3d var = Eigen::Vector3d::Zero();
    for (int i = 0; i < N; i++) 
    {
        Eigen::Vector3d d = readSensor() - cfg.bg0;
        var += d.cwiseProduct(d); 
    }
    var /= N;

    Serial.println("Q_grr (varians):");
    Serial.print(var(0), 8); Serial.print(", ");
    Serial.print(var(1), 8); Serial.print(", ");
    Serial.println(var(2), 8);
}