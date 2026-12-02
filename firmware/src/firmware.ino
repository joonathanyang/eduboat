//main loop, do the asynconic update here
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

//allows us to initilize bg0 with correkt values
Ekf* ekfOBJ = nullptr;

Sensors* sensors[] = {&gyroOBJ, &accOBJ};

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
}

void loop()
{
    const Eigen::Vector3d gyro_meas = sensors[1]->readSensor();
    const Eigen::Vector3d acc_meas = sensors[1]->readSensor();

    ekfOBJ->fusion(gyro_meas, acc_meas);
    Eigen::Vector3d euler_angles = ekfOBJ->calculateOrientation();

    Serial.print("roll, pitch, yaw: ");
    Serial.print(euler_angles.x(), 4); Serial.print(", ");
    Serial.print(euler_angles.y(), 4); Serial.print(", ");
    Serial.println(euler_angles.z(), 4); 
}

//calibrationacc borde vara i acc classen men komentar
//fixa så att loopen är 250hz fixerad
//borde öka R_a med skalär