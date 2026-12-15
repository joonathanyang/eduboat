#include "../include/gyro.h"
#include "../include/accelerometer.h"
#include "../include/magnetometer.h"
#include "../include/ekf.h"
#include "../include/calibrationAcc.h"
#include "../include/config.h"

attitude::Config cfg;

Magnetometer magOBJ;
Accelerometer accOBJ;
Gyro gyroOBJ;

//need to initlize bg0 with correct values
Ekf* ekfOBJ = nullptr;

Sensors* sensors[] = {&gyroOBJ, &accOBJ, &magOBJ};

unsigned long loop_timer;        
void setup()
{
    Serial.begin(115200);
    Wire.begin();

    for (Sensors* sensor: sensors)
    {
        sensor->initSensor();
    }
    delay(500);

    sensors[0]->initGyroCal(cfg);
    ekfOBJ = new Ekf(cfg);
    loop_timer = micros();
}

void loop()
{
    const Eigen::Vector3d gyro_meas = sensors[0]->readSensor();
    const Eigen::Vector3d acc_meas = sensors[1]->readSensor();

    //50hz update for mag
    static uint8_t mag_count = 0;
    static Eigen::Vector3d mag_meas = Eigen::Vector3d::Zero();
    bool new_mag = false;
    if (++mag_count >= 5) {
        mag_count = 0;
        mag_meas = sensors[2]->readSensor();
        new_mag = true;
    }

    ekfOBJ->fusion(gyro_meas, acc_meas, mag_meas, new_mag);
    Eigen::Vector3d euler_angles = ekfOBJ->calculateOrientation();

    //prints orientation
    Serial.print("roll, pitch, yaw: ");
    Serial.print(euler_angles.x(), 4); Serial.print(", ");
    Serial.print(euler_angles.y(), 4); Serial.print(", ");
    Serial.println(euler_angles.z(), 4);
    
    while(micros() - loop_timer < 4000);
    loop_timer = micros();
}
