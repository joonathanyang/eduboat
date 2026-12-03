#include "../include/magnetometer.h" // byt till rätt fil name

#define ADDRESS 0x1E                                     
#define LSB_TO_UT (100.0/1090.0)

/*OUTPUT DATA RATE (ODR)
	10Hz        	0x00
	50Hz        	0x04
	100Hz       	0x08
	200Hz       	0x0C

FULL SCALE (RNG)
	2G          	0x00
	8G          	0x10
*/


// ================================================================
// Public Methods
// ================================================================

void Magnetometer::initSensor() 
{
  Wire.begin();
  writeRegister(0x00, 0x70); // 8 avrg 
  writeRegister(0x01, 0x20); // gain 2
  writeRegister(0x02, 0x01); // single meas
}

// ================================================================
// Private Methods
// ================================================================

void Magnetometer::writeRegister(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(ADDRESS);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
}

Eigen::Vector3d Magnetometer::readSensor() 
{
    Wire.beginTransmission(ADDRESS);
    Wire.write(0x03);

    if (Wire.endTransmission() != 0)
        Serial.print("failed reading");

    if (Wire.requestFrom((uint8_t)ADDRESS, (uint8_t)6) != 6)
        Serial.print("failed reading");

    int16_t x_ = Wire.read() << 8 | Wire.read();
    int16_t z_ = Wire.read() << 8 | Wire.read();
    int16_t y_ = Wire.read() << 8 | Wire.read();
    
    //single meas, to match imu 250hz with multiple
    writeRegister(0x02, 0x01);  

    Eigen::Vector3d raw_mag = Eigen::Vector3d (x_, y_, z_);
    raw_mag = raw_mag * LSB_TO_UT;

    return raw_mag;
}

//only cov for ekf is needed, mean is not an cal offset
void Magnetometer::printCov(const attitude::Config& cfg)
{
    const int N = 2000;
    Eigen::Vector3d x[N];
    for (int i = 0; i < N; i++)
    {
        x[i] = cfg.A_inv * (readSensor() - cfg.b_soft);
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

    Serial.println("R_m (varians):");
    Serial.print(var(0), 8); Serial.print(", ");
    Serial.print(var(1), 8); Serial.print(", ");
    Serial.println(var(2), 8);
}

// ================================================================
// DEBUG / CALIBRATION ONLY - not used in running 
// ================================================================

