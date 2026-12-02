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

    raw_acc.x() = AccXLSB / 4096.0;  
    raw_acc.y() = AccYLSB / 4096.0;  
    raw_acc.z() = AccZLSB / 4096.0;  

    return raw_acc;
}

void Accelerometer::initSensor()
{
    //rest initalized in gyro
    writeRegister(0x1C, 0x10); //8g, not in 9.81m/s
}

void Accelerometer::printCov(const attitude::Config& cfg)
{
    const int N = 2000;
    Eigen::Vector3d x[N];
    for (int i = 0; i < N; i++)
    {
       x[i] = cfg.T * (readSensor() - cfg.ba0);
       delay(2);
    }
    
    Eigen::Vector3d mu = Eigen::Vector3d::Zero();
    for (int i = 0; i < N; i ++)
    {
       mu += x[i]; 
    }
    mu/= N;
    
    Eigen::Vector3d var = Eigen::Vector3d::Zero();
    for (int i = 0; i < N; i++) 
    {
        Eigen::Vector3d d = x[i] - mu;
        var += d.cwiseProduct(d); 
    }
    var /= N;

    Serial.println("R_acc (varians):");
    Serial.print(var(0), 8); Serial.print(", ");
    Serial.print(var(1), 8); Serial.print(", ");
    Serial.println(var(2), 8);
}
