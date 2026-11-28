#include "../include/magnetometer.h" // byt till rätt fil name

#define ADDRESS 0x0D                                     
#define LSB_TO_UT 100.0f/3000.0f
#define SAMPLE_PERIOD_MS 20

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

void Magnetometer::init()
{
  Wire.begin();
  writeRegister(0x0B, 0x01);
  writeRegister(0x09, 0x15);
}

void Magnetometer::updateCompass()
{
  Eigen::Vector3d raw_mag = read();
  calibrateCompass(raw_mag);
}

double Magnetometer::getXMag() const
{
    return magetometer_values(0);
}

double Magnetometer::getYMag() const
{
    return magetometer_values(1);
}

double Magnetometer::getZMag() const
{
    return magetometer_values(2);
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

Eigen::Vector3d Magnetometer::read()
{
    Wire.beginTransmission(ADDRESS);
    Wire.write(0x00);

    if (Wire.endTransmission() != 0)
        Serial.print("failed reading");

    if (Wire.requestFrom(ADDRESS, (uint8_t)6) != 6)
        Serial.print("failed reading");

    int16_t x_ = (int16_t)(Wire.read() | (Wire.read() << 8));
    int16_t y_ = (int16_t)(Wire.read() | (Wire.read() << 8));
    int16_t z_ = (int16_t)(Wire.read() | (Wire.read() << 8));

    Eigen::Vector3d raw_mag = Eigen::Vector3d (x_, y_, z_);
    
    return raw_mag * LSB_TO_UT;
}

void Magnetometer::calibrateCompass(Eigen::Vector3d raw_mag)
{
  magetometer_values = A * (raw_mag - b);  
}

// ================================================================
// DEBUG / CALIBRATION ONLY - not used in running 
// ================================================================
void Magnetometer::collectAndPrint()
{
  Serial.println("x,y,z");
  for (int i = 0; i < 2000; i++)
  {
    Eigen::Vector3d raw_mag = read();
    Serial.print(raw_mag(0));
    Serial.print(",");
    Serial.print(raw_mag(1));
    Serial.print(",");
    Serial.println(raw_mag(2));
    delay(SAMPLE_PERIOD_MS);
  }
}

